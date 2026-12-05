//
// Created by guanlin on 25-8-28.
//

#include "bipedal_wheel_controller/controller.h"
#include <urdf/model.h>

#include <angles/angles.h>
#include <geometry_msgs/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <pluginlib/class_list_macros.hpp>
#include <unsupported/Eigen/MatrixFunctions>

namespace rm_chassis_controllers
{
bool BipedalController::init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& root_nh,
                             ros::NodeHandle& controller_nh)
{
  // Stay seated until manual supplies an explicit chassis mode.
  cmd_struct_.cmd_chassis_.mode = rm_msgs::ChassisCmd::FALLEN;
  cmd_rt_buffer_.initRT(cmd_struct_);
  ChassisBase::init(robot_hw, root_nh, controller_nh);

  imu_handle_ = robot_hw->get<hardware_interface::ImuSensorInterface>()->getHandle("base_imu");
  const std::pair<const char*, hardware_interface::JointHandle*> table[] = {
    { "left_hip_joint", &left_hip_joint_handle_ },     { "left_knee_joint", &left_knee_joint_handle_ },
    { "right_hip_joint", &right_hip_joint_handle_ },   { "right_knee_joint", &right_knee_joint_handle_ },
    { "left_wheel_joint", &left_wheel_joint_handle_ }, { "right_wheel_joint", &right_wheel_joint_handle_ }
  };
  auto* joint_interface = robot_hw->get<hardware_interface::EffortJointInterface>();
  for (const auto& t : table)
  {
    *t.second = joint_interface->getHandle(t.first);
    joint_handles_.push_back(t.second);
  }

  if (!setupParams(controller_nh))
  {
    ROS_ERROR("[balance] Failed to setup parameters");
    return false;
  }

  mode_manager_ = std::make_shared<ModeManager>(this, controller_nh);

  auto leg_cmd_callback = [this](const rm_msgs::LegCmd::ConstPtr& msg) {
    LegSetpoint command;
    command.length = msg->leg_length;
    command.jump = msg->jump;
    command.received = ros::Time::now();
    leg_setpoint_buffer_.writeFromNonRT(command);
  };
  auto recovery_leg_spd_turnback_cb = [this](const std_msgs::Bool::ConstPtr& msg) {
    setRecoveryLegSpdTurnback(msg->data);
  };
  leg_cmd_sub_ = controller_nh.subscribe<rm_msgs::LegCmd>("/leg_cmd", 5, leg_cmd_callback);
  recovery_leg_spd_turnback_sub_ =
      controller_nh.subscribe<std_msgs::Bool>("/recovery_leg_spd_turnback", 1, recovery_leg_spd_turnback_cb);
  unstick_pub_ = controller_nh.advertise<std_msgs::Bool>("unstick", 1);
  upstair_status_pub_ = controller_nh.advertise<rm_msgs::LeggedUpstairStatus>("upstair_status", 1);

  legged_chassis_mode_pub_.reset(
      new realtime_tools::RealtimePublisher<rm_msgs::LeggedChassisMode>(controller_nh, "legged_chassis_mode", 1));
  legged_chassis_status_pub_.reset(
      new realtime_tools::RealtimePublisher<rm_msgs::LeggedChassisStatus>(controller_nh, "legged_chassis_status", 1));
  legged_chassis_status_pub_->msg_.linear_acc_base.resize(3);
  lqr_status_pub_.reset(new realtime_tools::RealtimePublisher<rm_msgs::LeggedLQRStatus>(controller_nh, "lqr_status", 1));
  auto& status = lqr_status_pub_->msg_;
  status.left_leg_error.resize(6);
  status.right_leg_error.resize(6);
  status.left_leg_ref.resize(6);
  status.right_leg_ref.resize(6);
  status.left_leg_u.resize(2);
  status.right_leg_u.resize(2);
  status.F_leg.resize(2);
  status.unstick.resize(2);
  down_5cm_stair_srv_ =
      controller_nh.advertiseService("/down_5cm_stair", &BipedalController::down5cmStairSrvCallback, this);

  configureLqrInterface(controller_nh);
  return true;
}

bool BipedalController::down5cmStairSrvCallback(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res)
{
  (void)req;
  triggerDown5cmStairAction();
  res.message = "Original down-5cm-stair posture thresholds armed";
  res.success = true;
  return true;
}

void BipedalController::moveJoint(const ros::Time& time, const ros::Duration& period)
{
  // Preserve yaw-command continuity when ChassisBase reseeds the ramp on a mode change.
  const double yaw_target = vel_cmd_.z;
  ramp_w_->clear(last_yaw_command_);
  ramp_w_->input(yaw_target);
  vel_cmd_.z = ramp_w_->output();
  last_yaw_command_ = vel_cmd_.z;

  const auto& gain = *gain_update_buffer_.readFromRT();
  lqr_config_.coeffs = gain.coeffs;
  lqr_config_.q = gain.q;
  lqr_config_.r = gain.r;
  ++status_cycle_seq_;
  const bool status_due = time.toSec() - last_status_time_ >= .01 || time.toSec() < last_status_time_;
  if (status_due)
    last_status_time_ = time.toSec();
  const auto leg_setpoint = *leg_setpoint_buffer_.readFromRT();
  if (leg_setpoint.received != last_leg_setpoint_)
  {
    legCmd_ = leg_setpoint.length;
    jumpCmd_ = leg_setpoint.jump;
    last_leg_setpoint_ = leg_setpoint.received;
  }
  chassis_state_.dt = period.toSec();
  updateEstimation(time);
  updateChassisState();
  mode_manager_->route();
  publishMode();  // Report the mode selected for this cycle, before execute() can request the next one.
  if (balance_mode_ != NORMAL)
  {
    normal_feedback_.active = false;
    normal_feedback_.reference_valid = false;
    integrateVelocity();  // Mechanical modes use the current kinematic speed.
  }
  const Joint6 commands = mode_manager_->getModeImpl()->execute(time, period);
  if (state_ == rm_msgs::ChassisCmd::FALLEN)
  {
    setJointCommands(joint_handles_, Joint6::Zero());
    if (status_due)
      publishCompatibilityStatus(time);
    return;
  }
  setJointCommands(joint_handles_, commands);
  if (status_due)
    publishCompatibilityStatus(time);
  pubState();
}

void BipedalController::updateEstimation(const ros::Time& time)
{
  Joint6 position, velocity;
  for (int i = 0; i < 6; ++i)
  {
    position[i] = joint_handles_[i]->getPosition();
    velocity[i] = joint_handles_[i]->getVelocity();
  }
  const Eigen::Quaterniond measured(imu_handle_.getOrientation()[3], imu_handle_.getOrientation()[0],
                                    imu_handle_.getOrientation()[1], imu_handle_.getOrientation()[2]);
  Eigen::Vector3d gyro, specific_force;
  for (int i = 0; i < 3; ++i)
  {
    gyro[i] = imu_handle_.getAngularVelocity()[i];
    specific_force[i] = imu_handle_.getLinearAcceleration()[i];
  }
  try
  {
    const auto imu_to_base = robot_state_handle_.lookupTransform("base_link", imu_handle_.getFrameId(), time);
    const auto& mounting = imu_to_base.transform.rotation;
    const tf2::Quaternion world_imu(measured.x(), measured.y(), measured.z(), measured.w());
    const tf2::Quaternion base_imu(mounting.x, mounting.y, mounting.z, mounting.w);
    const tf2::Quaternion measured_world_base_q = world_imu * base_imu.inverse();
    const tf2::Matrix3x3 base_imu_basis(base_imu);
    const tf2::Vector3 angular = base_imu_basis * tf2::Vector3(gyro.x(), gyro.y(), gyro.z());
    const tf2::Vector3 acceleration =
        base_imu_basis * tf2::Vector3(specific_force.x(), specific_force.y(), specific_force.z());
    const auto& translation = imu_to_base.transform.translation;
    // Both estimators use this model position, while TF still defines the IMU axes and y/z installation coordinates.
    imu_position_base_ << centripetal_radius_x_, translation.y, translation.z;

    AttitudeEstimator::Input attitude_input;
    attitude_input.measured_world_base = Eigen::Quaterniond(measured_world_base_q.w(), measured_world_base_q.x(),
                                                            measured_world_base_q.y(), measured_world_base_q.z());
    attitude_input.angular_velocity_base << angular.x(), angular.y(), angular.z();
    attitude_input.specific_force_base << acceleration.x(), acceleration.y(), acceleration.z();
    attitude_input.imu_position_base = imu_position_base_;
    attitude_input.gravity = lqr_config_.model.g;
    attitude_input.dt = chassis_state_.dt;
    const Eigen::Quaterniond estimated = attitude_estimator_.update(attitude_input);

    geometry_msgs::Quaternion orientation;
    orientation.x = estimated.x();
    orientation.y = estimated.y();
    orientation.z = estimated.z();
    orientation.w = estimated.w();
    auto& state = chassis_state_;
    quatToRPY(orientation, state.roll, state.pitch, state.yaw);
    rotation_world_base_ = estimated.toRotationMatrix();
    const Eigen::Vector3d gravity_body = rotation_world_base_.row(2).transpose();
    state.recovery_pitch = std::atan2(-gravity_body.x(), gravity_body.z());
    state.recovery_roll = std::atan2(gravity_body.y(), std::hypot(gravity_body.x(), gravity_body.z()));
    state.upright_z = rotation_world_base_(2, 2);
    state.angular_vel.x = angular.x();
    state.angular_vel.y = angular.y();
    state.angular_vel.z = angular.z();
    state.linear_acc.x = acceleration.x();
    state.linear_acc.y = acceleration.y();
    state.linear_acc.z = acceleration.z();
    overturn_ = (std::abs(state.pitch) > .65 || std::abs(state.roll) > .8) && state.upright_z < 0.;
  }
  catch (tf2::TransformException& ex)
  {
    ROS_WARN_ONCE("%s", ex.what());
    setJointCommands(joint_handles_, Joint6::Zero());
    return;
  }
  updateVirtualLegs(position, velocity);
}

void BipedalController::updateVirtualLegs(const Joint6& position, const Joint6& velocity)
{
  for (int side = 0; side < 2; ++side)
  {
    const double hip = position[2 * side] + M_PI, knee = position[2 * side + 1];
    auto& vmc = *leg_state_[side].vmc;
    vmc.calcJacobian(hip, knee);
    vmc.legPos(hip, knee);
    vmc.legSpd(velocity[2 * side], velocity[2 * side + 1]);
  }
}

void BipedalController::updateChassisState()
{
  auto& chassis = chassis_state_;
  const double pitch_rate =
      chassis.angular_vel.y * std::cos(chassis.roll) - chassis.angular_vel.z * std::sin(chassis.roll);
  Eigen::Vector2d carrier_rates;
  for (int side = 0; side < 2; ++side)
    readVirtualLeg(side, pitch_rate, carrier_rates[side]);
  observe(pitch_rate, carrier_rates);
  for (int side = 0; side < 2; ++side)
  {
    leg_state_[side].posture.theta = chassis.x[THETA_L + 2 * side];
    leg_state_[side].posture.rate = chassis.x[DTHETA_L + 2 * side];
  }
  updateBaseObservation();
}

void BipedalController::updateBaseObservation()
{
  const auto base = observeBaseTask(chassis_state_, rotation_world_base_, hip_midpoint_base_, wheel_radius_);
  chassis_state_.base_velocity_world = base.velocity_world;
  chassis_state_.base_height = base.height;
  chassis_state_.base_height_rate = base.height_rate;
  chassis_state_.x_vel = base.forward_velocity;
}

void BipedalController::publishMode()
{
  if (legged_chassis_mode_pub_->trylock())
  {
    legged_chassis_mode_pub_->msg_.mode = balance_mode_;
    legged_chassis_mode_pub_->msg_.mode_name = mode_manager_->getModeImpl()->name();
    legged_chassis_mode_pub_->unlockAndPublish();
  }
}

void BipedalController::publishCompatibilityStatus(const ros::Time& time)
{
  const auto& x = chassis_state_.x;
  if (legged_chassis_status_pub_->trylock())
  {
    auto& m = legged_chassis_status_pub_->msg_;
    m.header.stamp = time;
    m.cycle_seq = status_cycle_seq_;
    m.roll = chassis_state_.roll;
    m.pitch = -x[BODY_PITCH];
    m.d_pitch = -x[BODY_RATE];
    m.yaw = x[YAW];
    m.d_yaw = x[YAW_RATE];
    m.x = x[S];
    m.x_dot = x[V];
    m.left_leg_length = chassis_state_.length[0];
    m.right_leg_length = chassis_state_.length[1];
    m.left_leg_theta = x[THETA_L];
    m.left_leg_theta_dot = x[DTHETA_L];
    m.right_leg_theta = x[THETA_R];
    m.right_leg_theta_dot = x[DTHETA_R];
    m.linear_acc_base[0] = chassis_state_.linear_acc.x;
    m.linear_acc_base[1] = chassis_state_.linear_acc.y;
    m.linear_acc_base[2] = chassis_state_.linear_acc.z;
    legged_chassis_status_pub_->unlockAndPublish();
  }
  if (lqr_status_pub_->trylock())
  {
    // Read-only original six-field display projection; not six-state feedback or K6.
    // [theta, dtheta, s, v, negative ROS pitch, negative ROS pitch rate].
    auto& m = lqr_status_pub_->msg_;
    const auto& f = normal_feedback_;
    m.header.stamp = time;
    m.cycle_seq = status_cycle_seq_;
    m.normal_active = f.active;
    m.reference_valid = f.reference_valid;
    m.yaw_ref = f.reference_valid ? f.reference[YAW] : x[YAW];
    m.yaw_rate_ref = f.reference_valid ? f.reference[YAW_RATE] : x[YAW_RATE];
    for (int side = 0; side < 2; ++side)
    {
      const int index[] = { THETA_L + 2 * side, DTHETA_L + 2 * side, S, V, BODY_PITCH, BODY_RATE };
      auto& reference = side == 0 ? m.left_leg_ref : m.right_leg_ref;
      auto& error = side == 0 ? m.left_leg_error : m.right_leg_error;
      auto& input = side == 0 ? m.left_leg_u : m.right_leg_u;
      for (int i = 0; i < 6; ++i)
      {
        const double sign = i < 4 ? 1. : -1.;
        reference[i] = sign * (f.reference_valid ? f.reference[index[i]] : x[index[i]]);
        error[i] = sign * x[index[i]] - reference[i];
      }
      input[0] = f.active ? f.output[side] : 0.;
      input[1] = f.active ? f.output[2 + side] : 0.;
      m.F_leg[side] = f.active ? f.axial_force[side] : 0.;
      // The original three interfaces do not provide per-wheel contact truth.
      m.unstick[side] = false;
    }
    lqr_status_pub_->unlockAndPublish();
  }
}

void BipedalController::pubState()
{
  std_msgs::Bool msg;
  msg.data = mode_manager_->getModeImpl()->getUnstick();
  unstick_pub_.publish(msg);
}

void BipedalController::starting(const ros::Time& time)
{
  normal_feedback_ = NormalFeedback{};
  attitude_estimator_.reset();
  velocity_kf_.reset();
  for (auto& leg : leg_state_)
    leg.vmc->resetSpeedFilter();
  balance_mode_ = SIT_DOWN;
  state_ = rm_msgs::ChassisCmd::FALLEN;
  complete_stand_ = overturn_ = false;
  setStateChange(false);
  mode_manager_->reset();
  mode_manager_->switchMode(SIT_DOWN);
  vel_cmd_ = geometry_msgs::Vector3{};
  ramp_x_->clear(0.);
  ramp_y_->clear(0.);
  ramp_w_->clear(0.);
  last_yaw_command_ = 0.;
  ROS_INFO("[lqr10] Started");
}

void BipedalController::stopping(const ros::Time& time)
{
  attitude_estimator_.reset();
  velocity_kf_.reset();
  normal_feedback_ = NormalFeedback{};
  balance_mode_ = BalanceMode::SIT_DOWN;
  setStateChange(false);
  setJointCommands(joint_handles_, Joint6::Zero());

  ROS_INFO("[balance] Controller Stop");
}

bool BipedalController::setupParams(ros::NodeHandle& controller_nh)
{
  controller_nh.param("recovery_leg_speed", action_params_.recovery_leg_speed, action_params_.recovery_leg_speed);
  const std::pair<const char*, double*> action_parameters[] = {
    { "jumpOverTime", &action_params_.jumpOverTime_ },
    { "down5cmStairPitchThreshold", &action_params_.down5cmStairPitchThreshold },
    { "down5cmStairThetaThreshold", &action_params_.down5cmStairThetaThreshold },
    { "jump_up_force", &action_params_.jump_up_force },
    { "off_ground_force", &action_params_.off_ground_force }
  };
  for (const auto& p : action_parameters)
    if (!controller_nh.getParam(p.first, *p.second))
    {
      ROS_ERROR("Param %s not given (namespace: %s)", p.first, controller_nh.getNamespace().c_str());
      return false;
    }
  model_params_ = std::make_shared<ModelParams>();
  leg_threshold_params_ = std::make_shared<LegStateThresholdParams>();
  chassis_geometry_params_ = std::make_shared<ChassisGeometryParams>();

  if (!setupModelParams(controller_nh) || !setupThresholdParams(controller_nh) ||
      !setupChassisGeometryParams(controller_nh))
    return false;
  setupVelocityEstimator(controller_nh);
  if (!setupLQR(controller_nh))
    return false;
  return setupAttitudeEstimator(controller_nh);
}

bool BipedalController::setupModelParams(ros::NodeHandle& controller_nh)
{
  const std::pair<const char*, double*> tbl[] = { { "M", &model_params_->M },
                                                  { "gravity_force", &model_params_->f_gravity } };

  for (const auto& e : tbl)
    if (!controller_nh.getParam(e.first, *e.second))
    {
      ROS_ERROR("Param %s not given (namespace: %s)", e.first, controller_nh.getNamespace().c_str());
      return false;
    }

  double l1, l2;
  if (!controller_nh.getParam("l1", l1) || !controller_nh.getParam("l2", l2))
  {
    ROS_ERROR("Param %s or %s not given (namespace: %s)", "l1", "l2", controller_nh.getNamespace().c_str());
    return false;
  }
  leg_state_[LEFT].vmc = std::make_shared<VMC>(l1, l2);
  leg_state_[RIGHT].vmc = std::make_shared<VMC>(l1, l2);

  if (!controller_nh.getParam("default_leg_length", default_leg_length_))
  {
    ROS_ERROR("Param %s not given (namespace: %s)", "default_leg_length", controller_nh.getNamespace().c_str());
    return false;
  }

  return true;
}

bool BipedalController::setupChassisGeometryParams(ros::NodeHandle& controller_nh)
{
  if (!controller_nh.getParam("wheel_track", chassis_geometry_params_->wheel_track))
  {
    ROS_ERROR("Param wheel_track not given (namespace: %s)", controller_nh.getNamespace().c_str());
    return false;
  }
  return true;
}

bool BipedalController::setupThresholdParams(ros::NodeHandle& controller_nh)
{
  const std::pair<const char*, double*> tbl[] = {
    { "under_lower_threshold", &leg_threshold_params_->under_lower },
    { "under_upper_threshold", &leg_threshold_params_->under_upper },
    { "front_lower_threshold", &leg_threshold_params_->front_lower },
    { "front_upper_threshold", &leg_threshold_params_->front_upper },
    { "behind_lower_threshold", &leg_threshold_params_->behind_lower },
    { "behind_upper_threshold", &leg_threshold_params_->behind_upper },
    { "upstair_exit_theta_threshold", &leg_threshold_params_->upstair_exit_theta_threshold },
    { "upstair_exit_length_threshold", &leg_threshold_params_->upstair_exit_length_threshold },
    { "upstair_des_theta", &leg_threshold_params_->upstair_des_theta },
    { "upstair_des_length", &leg_threshold_params_->upstair_des_length },
    { "arrive_time_threshold", &leg_threshold_params_->arrive_time_threshold }
  };
  for (const auto& e : tbl)
    if (!controller_nh.getParam(e.first, *e.second))
    {
      ROS_ERROR("Param %s not given (namespace: %s)", e.first, controller_nh.getNamespace().c_str());
      return false;
    }
  return true;
}

geometry_msgs::Twist BipedalController::odometry()
{
  geometry_msgs::Twist twist;
  if (mode_manager_->getModeImpl() != nullptr)
  {
    const Eigen::Vector3d base_velocity = rotation_world_base_.transpose() * chassis_state_.base_velocity_world;
    twist.linear.x = base_velocity.x();
    twist.linear.y = base_velocity.y();
    twist.linear.z = base_velocity.z();
    twist.angular.x = chassis_state_.angular_vel.x;
    twist.angular.y = chassis_state_.angular_vel.y;
    twist.angular.z = chassis_state_.angular_vel.z;
  }
  else
  {
    twist.linear.x = 0;
    twist.angular.z = 0;
  }
  return twist;
}

void BipedalController::pubLegLenStatus(const bool& upstair_flag)
{
  rm_msgs::LeggedUpstairStatus msg;
  msg.upstair_flag = upstair_flag;
  upstair_status_pub_.publish(msg);
}

double BipedalController::springForce(double L0)
{
  return ((2094.45f * L0 - 3091.28f) * L0 + 1408.375f) * L0 - 80.91f;
}

void BipedalController::readVirtualLeg(int side, double pitch_rate, double& carrier_rate)
{
  auto& state = chassis_state_;
  auto& vmc = *leg_state_[side].vmc;
  const double hip = joint_handles_[2 * side]->getPosition();
  const double hip_rate = joint_handles_[2 * side]->getVelocity();
  const double knee_rate = joint_handles_[2 * side + 1]->getVelocity();
  const auto& pos = vmc.getPos();
  const Eigen::Vector2d velocity = vmc.jacobian() * Eigen::Vector2d(hip_rate, knee_rate);
  state.length[side] = pos.L0;
  state.dlength[side] = velocity[0];
  state.x[THETA_L + 2 * side] = pos.theta + state.pitch;
  state.x[DTHETA_L + 2 * side] = velocity[1] + pitch_rate;
  const double s = std::sin(pos.theta), c = std::cos(pos.theta), phi = hip + M_PI;
  const Eigen::Vector2d point(-pos.L0 * s, pos.L0 * c);
  const Eigen::Vector2d point_rate(-velocity[0] * s - pos.L0 * c * velocity[1],
                                   velocity[0] * c - pos.L0 * s * velocity[1]);
  const Eigen::Vector2d b(vmc.getL1() * std::cos(phi), vmc.getL1() * std::sin(phi));
  const Eigen::Vector2d b_rate(-b[1] * hip_rate, b[0] * hip_rate);
  const Eigen::Vector2d calf = point - b, calf_rate = point_rate - b_rate;
  carrier_rate = (calf[0] * calf_rate[1] - calf[1] * calf_rate[0]) / calf.squaredNorm();
}

void BipedalController::observe(double pitch_rate, const Eigen::Vector2d& carrier_rates)
{
  auto& out = chassis_state_;
  const Eigen::Vector2d wheel_rates(joint_handles_[4]->getVelocity(), joint_handles_[5]->getVelocity());
  const double wheel_radius = lqr_config_.wheel_radius;
  const Eigen::Vector3d rpy(out.roll, out.pitch, out.yaw);
  const Eigen::Vector3d omega_base(out.angular_vel.x, out.angular_vel.y, out.angular_vel.z);
  const double lateral_rate = omega_base[1] * std::sin(rpy[0]) + omega_base[2] * std::cos(rpy[0]);
  const double yaw_rate = lateral_rate / std::cos(rpy[1]);
  out.roll_rate = omega_base[0] + std::tan(rpy[1]) * lateral_rate;
  double v = 0.;
  for (int side = 0; side < 2; ++side)
    v += wheel_radius * (wheel_rates[side] + carrier_rates[side] + pitch_rate) / 2.;
  out.x[V] = v;
  out.x[YAW] += std::remainder(rpy[2] - out.x[YAW], 2 * M_PI);
  out.x[YAW_RATE] = yaw_rate;
  out.x[BODY_PITCH] = rpy[1];
  out.x[BODY_RATE] = pitch_rate;
  out.roll = rpy[0];
}

void BipedalController::updateGroundVelocity()
{
  auto& chassis = chassis_state_;
  const auto geometry = observeBaseTask(chassis, rotation_world_base_, hip_midpoint_base_, wheel_radius_);
  VelocityKalmanFilter::Input input;
  input.rotation_world_base = rotation_world_base_;
  input.yaw = chassis.yaw;
  input.yaw_rate = chassis.x[YAW_RATE];
  input.specific_force_base << chassis.linear_acc.x, chassis.linear_acc.y, chassis.linear_acc.z;
  input.angular_velocity_base << chassis.angular_vel.x, chassis.angular_vel.y, chassis.angular_vel.z;
  input.imu_position_base = imu_position_base_;
  input.wheel_midpoint_base = geometry.wheel_midpoint_base;
  input.wheel_midpoint_rate_base = geometry.wheel_midpoint_rate_base;
  input.kinematic_velocity = chassis.x[V];
  input.wheel_lateral_velocity =
      Eigen::Vector3d(-std::sin(chassis.yaw), std::cos(chassis.yaw), 0.).dot(geometry.wheel_velocity_world);
  input.dt = chassis.dt;
  const auto output = velocity_kf_.update(input);
  // Reconstruct the wheel coordinate with the same instantaneous point velocity
  // used by the leg states and base-task feedback.
  const double base_velocity_offset = geometry.forward_velocity - input.kinematic_velocity;
  chassis.x[V] = output.base_velocity - base_velocity_offset;
  updateBaseObservation();
  chassis.x_vel = output.base_velocity;
}

void BipedalController::integrateVelocity()
{
  chassis_state_.x[S] += chassis_state_.x[V] * chassis_state_.dt;
  chassis_state_.base_position_world += chassis_state_.base_velocity_world.head<2>() * chassis_state_.dt;
}

namespace
{
template <int Rows>
bool getVectorParam(const ros::NodeHandle& nh, const std::string& name, Eigen::Matrix<double, Rows, 1>& out)
{
  std::vector<double> values;
  if (!nh.getParam(name, values))
  {
    ROS_ERROR("Param %s not given or not numeric (namespace: %s)", name.c_str(), nh.getNamespace().c_str());
    return false;
  }
  if (values.size() != Rows)
  {
    ROS_ERROR("Param %s must contain %d values (namespace: %s)", name.c_str(), Rows, nh.getNamespace().c_str());
    return false;
  }
  for (int i = 0; i < Rows; ++i)
    out[i] = values[i];
  return true;
}
}  // namespace

bool BipedalController::setupAttitudeEstimator(ros::NodeHandle& controller_nh)
{
  AttitudeEstimator::Params params{};
  if (!controller_nh.getParam("attitude_estimator/enabled", params.enabled))
  {
    ROS_ERROR("Param attitude_estimator/enabled not given or not boolean (namespace: %s)",
              controller_nh.getNamespace().c_str());
    return false;
  }
  const std::pair<const char*, double*> parameters[] = {
    { "attitude_estimator/accel_gain_rate", &params.accel_gain_rate },
    { "attitude_estimator/accel_error_low", &params.accel_error_low },
    { "attitude_estimator/accel_error_high", &params.accel_error_high },
    { "attitude_estimator/accel_gate_filter_tau", &params.accel_gate_filter_tau },
    { "attitude_estimator/yaw_accel_gate_low", &params.yaw_accel_gate_low },
    { "attitude_estimator/yaw_accel_gate_high", &params.yaw_accel_gate_high },
    { "attitude_estimator/yaw_accel_filter_tau", &params.yaw_accel_filter_tau },
    { "attitude_estimator/spin_rate_low", &params.spin_rate_low },
    { "attitude_estimator/spin_rate_high", &params.spin_rate_high },
    { "attitude_estimator/spin_gain_scale", &params.spin_gain_scale },
    { "centripetal_radius_x", &centripetal_radius_x_ }
  };
  for (const auto& parameter : parameters)
    if (!controller_nh.getParam(parameter.first, *parameter.second))
    {
      ROS_ERROR("Param %s not given or not numeric (namespace: %s)", parameter.first,
                controller_nh.getNamespace().c_str());
      return false;
    }
  attitude_estimator_.configure(params);
  return true;
}

void BipedalController::setupVelocityEstimator(ros::NodeHandle& controller_nh)
{
  VelocityKalmanFilter::Params params;
  const std::pair<const char*, double*> parameters[] = {
    { "velocity_estimator/velocity_process_density", &params.velocity_process_density },
    { "velocity_estimator/jerk_density", &params.jerk_density },
    { "velocity_estimator/velocity_stddev", &params.velocity_stddev },
    { "velocity_estimator/acceleration_stddev", &params.acceleration_stddev },
    { "velocity_estimator/velocity_filter_tau", &params.velocity_filter_tau },
    { "velocity_estimator/acceleration_filter_tau", &params.acceleration_filter_tau },
    { "velocity_estimator/velocity_residual_threshold", &params.velocity_residual_threshold },
    { "velocity_estimator/velocity_noise_multiplier", &params.velocity_noise_multiplier }
  };
  for (const auto& parameter : parameters)
    controller_nh.getParam(parameter.first, *parameter.second);
  velocity_kf_.configure(params);
  // Read only installation origins at init; runtime wheel geometry comes from the existing VMC.
  urdf::Model robot;
  robot.initParam("robot_description");
  hip_midpoint_base_.setZero();
  for (const char* name : { "left_hip_joint", "right_hip_joint" })
  {
    const auto joint = robot.getJoint(name);
    const auto& position = joint->parent_to_joint_origin_transform.position;
    hip_midpoint_base_ += .5 * Eigen::Vector3d(position.x, position.y, position.z);
  }
}

bool BipedalController::loadLqrParams(ros::NodeHandle& controller_nh, Config& config)
{
  auto& model = config.model;
  PhysicalLeg common_leg;
  const std::pair<const char*, double*> parameters[] = { { "lqr_model/gravity", &model.g },
                                                         { "lqr_model/yaw_inertia", &model.Izz },
                                                         { "lqr_model/body/mass", &model.mb },
                                                         { "lqr_model/body/pitch_inertia", &model.Ib },
                                                         { "lqr_model/body/com_distance", &model.lc },
                                                         { "lqr_model/body/com_angle", &model.phi_c },
                                                         { "lqr_model/wheel/mass", &model.mw },
                                                         { "lqr_model/wheel/spin_inertia", &model.Iw },
                                                         { "lqr_model/leg/mass", &common_leg.mass } };
  for (const auto& entry : parameters)
    if (!controller_nh.getParam(entry.first, *entry.second))
    {
      ROS_ERROR("Param %s not given (namespace: %s)", entry.first, controller_nh.getNamespace().c_str());
      return false;
    }

  const std::pair<const char*, Curve6*> curves[] = { { "lqr_model/leg/angle_offset_coefficients", &common_leg.offset },
                                                     { "lqr_model/leg/lb_coefficients", &common_leg.lb },
                                                     { "lqr_model/leg/lw_coefficients", &common_leg.lw },
                                                     { "lqr_model/leg/inertia_coefficients", &common_leg.inertia } };
  for (const auto& entry : curves)
    if (!getVectorParam(controller_nh, entry.first, *entry.second))
      return false;

  Eigen::Vector2d length_domain;
  if (!getVectorParam(controller_nh, "q", config.q) || !getVectorParam(controller_nh, "r", config.r) ||
      !getVectorParam(controller_nh, "lqr10/length_domain", length_domain))
    return false;
  config.domain.row(0) = length_domain.transpose();
  config.domain.row(1) = length_domain.transpose();
  model.Rw = wheel_radius_;
  model.Rl = 0.5 * chassis_geometry_params_->wheel_track;
  model.geometry_domain = length_domain;
  model.legs[0] = common_leg;
  model.legs[1] = common_leg;
  config.uff = staticFeedforward(model);
  config.wheel_radius = wheel_radius_;
  config.hip_midpoint_base = hip_midpoint_base_;
  return true;
}

bool BipedalController::setupLQR(ros::NodeHandle& controller_nh)
{
  Config config;
  if (!loadLqrParams(controller_nh, config))
    return false;
  if (!config.q.allFinite() || !config.r.allFinite())
    return false;
  if ((config.q.array() < 0.).any() || (config.r.array() <= 0.).any())
  {
    ROS_ERROR("Failed to compute K of LQR: Q must be positive semidefinite and R positive definite.");
    return false;
  }

  design_config_ = config;
  DesignReport report;
  const auto generated = polyfit(config.q, config.r, report);
  config.coeffs = generated.coeffs;
  lqr_config_ = config;
  gain_update_buffer_.initRT(generated);
  ROS_INFO("[lqr10] generated from controller source: %u CARE, %u validation points, fit=%g trim=%g pole=%g",
           report.nodes, report.validation_points, report.fit_error, report.equilibrium_error, report.max_real);
  return true;
}

GainUpdate BipedalController::polyfit(const State10& q, const Input4& r, DesignReport& report) const
{
  return designBaseTaskTable(design_config_, q, State10::Zero(), r, design_config_.hip_midpoint_base, report);
}
void BipedalController::configureLqrInterface(ros::NodeHandle& nh)
{
  LQRWeightConfig weights;
  weights.Q_s = lqr_config_.q[0];
  weights.Q_v = lqr_config_.q[1];
  weights.Q_yaw = lqr_config_.q[2];
  weights.Q_yaw_rate = lqr_config_.q[3];
  weights.Q_theta_L = lqr_config_.q[4];
  weights.Q_dtheta_L = lqr_config_.q[5];
  weights.Q_theta_R = lqr_config_.q[6];
  weights.Q_dtheta_R = lqr_config_.q[7];
  weights.Q_phi = lqr_config_.q[8];
  weights.Q_phi_dot = lqr_config_.q[9];
  weights.R_T_L = lqr_config_.r[0];
  weights.R_T_R = lqr_config_.r[1];
  weights.R_Tp_L = lqr_config_.r[2];
  weights.R_Tp_R = lqr_config_.r[3];
  lqr_server_ = std::make_unique<dynamic_reconfigure::Server<LQRWeightConfig>>(nh);
  lqr_server_->updateConfig(weights);
  lqr_server_->setCallback(boost::bind(&BipedalController::reconfigCB, this, _1, _2));
}
void BipedalController::reconfigCB(LQRWeightConfig& request, uint32_t /*level*/)
{
  if (first_reconfigure_)
  {
    first_reconfigure_ = false;
    return;
  }
  State10 q;
  Input4 r;
  q << request.Q_s, request.Q_v, request.Q_yaw, request.Q_yaw_rate, request.Q_theta_L, request.Q_dtheta_L,
      request.Q_theta_R, request.Q_dtheta_R, request.Q_phi, request.Q_phi_dot;
  r << request.R_T_L, request.R_T_R, request.R_Tp_L, request.R_Tp_R;
  DesignReport report;
  gain_update_buffer_.writeFromNonRT(polyfit(q, r, report));
  ROS_INFO("[lqr10] Q/R generated: CARE=%g pole=%g", report.care_residual, report.max_real);
}

}  // namespace rm_chassis_controllers
PLUGINLIB_EXPORT_CLASS(rm_chassis_controllers::BipedalController, controller_interface::ControllerBase)
