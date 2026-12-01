#include "bipedal_wheel_controller/controller_mode/normal.h"
#include "bipedal_wheel_controller/controller.h"

#include <cmath>

namespace rm_chassis_controllers
{
namespace
{
int postureMode(const ChassisState& state, double requested_length)
{
  if (std::abs(state.x[THETA_L]) > 1. || std::abs(state.x[THETA_R]) > 1. || std::abs(state.x[BODY_PITCH]) > .6 ||
      std::abs(state.roll) > .8)
    return SIT_DOWN;
  if (requested_length < .22 && (std::abs(state.x[BODY_PITCH]) > .4 || std::abs(state.roll) > .4))
    return PROTECT;
  return NORMAL;
}
}  // namespace

Normal::Normal(BipedalController* controller, const std::vector<control_toolbox::Pid*>& legs,
               control_toolbox::Pid* roll, const std::vector<control_toolbox::Pid*>& thetas)
  : ModeBase(controller), thetas_(thetas), legs_(legs), roll_(roll)
{
}
Joint6 Normal::execute(const ros::Time& time, const ros::Duration& period)
{
  auto& feedback = controller->normal_feedback_;
  const auto& chassis = controller->chassis_state_;
  auto& left = controller->getLegState(LEFT);
  auto& right = controller->getLegState(RIGHT);
  const auto& lp = left.vmc->getPos();
  const auto& rp = right.vmc->getPos();
  if (!controller->getStateChange())
  {
    jump_phase_ = IDLE;
    jump_dwell_ = 0.;
    roll_->reset();
    for (auto* pid : legs_)
      pid->reset();
    feedback.active = false;
    feedback.reference_valid = false;
    controller->setStateChange(true);
    ROS_INFO("[balance] Enter NORMAL with base-task ten-state feedback");
  }
  const auto& action = controller->action_params_;
  if (controller->getOverturn())
  {
    requestMode(RECOVER);
    return Joint6::Zero();
  }
  if (controller->down_5cm_stair_flag_.load(std::memory_order_acquire) &&
      (std::abs(chassis.x[BODY_PITCH]) > action.down5cmStairPitchThreshold ||
       std::abs(chassis.x[THETA_L]) > action.down5cmStairThetaThreshold ||
       std::abs(chassis.x[THETA_R]) > action.down5cmStairThetaThreshold))
  {
    controller->down_5cm_stair_flag_.store(false, std::memory_order_release);
    requestMode(SIT_DOWN);
    return Joint6::Zero();
  }
  if (jump_phase_ == IDLE && controller->jumpCmd_ && time.toSec() - last_jump_time_ > action.jumpOverTime_)
  {
    jump_phase_ = LEG_RETRACTION;
    jump_dwell_ = 0.;
    feedback.active = false;
    feedback.reference_valid = false;
    ROS_INFO("[balance] Jump start: original axial stages with mechanical swing PID");
  }
  if (jump_phase_ != IDLE)
  {
    return executeJump(time, period);
  }
  const auto command = controller->getVelCmd();
  // Original automatic stair trigger, evaluated before ground-LQR feedback.
  if (controller->getCompleteStand() && std::abs((chassis.x[THETA_L] + chassis.x[THETA_R]) / 2.) > .50 &&
      std::abs(command.x) > .1 && std::abs(chassis.x[V]) > .1 && (lp.L0 + rp.L0) / 2. > .30 &&
      controller->legCmd_ > .30)
  {
    controller->pubLegLenStatus(false);
    requestMode(UPSTAIRS);
    return Joint6::Zero();
  }
  // Standing uses the magnitude of the mean leg angle.
  if (!controller->getCompleteStand() && std::abs(chassis.x[BODY_PITCH]) < .2 &&
      std::abs(chassis.x[THETA_L] + chassis.x[THETA_R]) / 2. < .2)
  {
    controller->setCompleteStand(true);
    ROS_INFO("[balance] Original Normal standing condition reached");
  }
  const bool complete_stand = controller->getCompleteStand();
  const double requested_length = complete_stand ? controller->legCmd_ : controller->default_leg_length_;
  const int requested_mode = postureMode(chassis, requested_length);
  if (requested_mode != NORMAL)
  {
    requestMode(requested_mode);
    return Joint6::Zero();
  }
  controller->updateGroundVelocity();
  controller->integrateVelocity();
  const double velocity_reference = complete_stand ? command.x : 0.;
  return computeGroundTorques(velocity_reference, command.z, requested_length);
}

void Normal::updateTaskReference(double velocity_reference, double yaw_rate, double requested_length)
{
  const auto& config = controller->lqr_config_;
  const auto& chassis = controller->chassis_state_;
  auto& feedback = controller->normal_feedback_;
  if (!feedback.reference_valid)
  {
    feedback.reference.setZero();
    feedback.reference[YAW] = chassis.x[YAW];
    feedback.base_position_reference = chassis.base_position_world;
    feedback.reference_valid = true;
  }
  const State10 equilibrium = evaluateEquilibrium(config, Eigen::Vector2d::Constant(requested_length));
  for (int i : { THETA_L, THETA_R, BODY_PITCH })
  {
    feedback.reference[i] = equilibrium[i];
    feedback.reference[i + 1] = 0.;
  }
  feedback.reference[YAW_RATE] = yaw_rate;
  feedback.reference[YAW] += yaw_rate * chassis.dt;
  // ChassisBase has already expressed the command in the measured base frame.
  feedback.reference[V] = velocity_reference;

  // Hold the base position at low speed with a near-zero forward command.
  constexpr double position_hold_speed = .5;     // m/s, wheel-midpoint V.
  constexpr double position_hold_command = .01;  // m/s, processed forward command.
  const bool hold_position = controller->getBaseState() != rm_msgs::ChassisCmd::RAW &&
                             std::abs(chassis.x[V]) <= position_hold_speed &&
                             std::abs(controller->getVelCmd().x) <= position_hold_command;
  if (!hold_position)
  {
    feedback.base_position_reference = chassis.base_position_world;
    // Release the whole S error, including the wheel offset, without clearing odometry.
    feedback.reference[S] = chassis.x[S];
    return;
  }

  const Eigen::Vector3d forward(std::cos(chassis.yaw), std::sin(chassis.yaw), 0.);
  const auto rotation = (Eigen::AngleAxisd(chassis.yaw, Eigen::Vector3d::UnitZ()) *
                         Eigen::AngleAxisd(chassis.pitch, Eigen::Vector3d::UnitY()) *
                         Eigen::AngleAxisd(chassis.roll, Eigen::Vector3d::UnitX()))
                            .toRotationMatrix();
  const Eigen::Vector2d actual_angles(chassis.x[THETA_L] - chassis.pitch, chassis.x[THETA_R] - chassis.pitch);
  const Eigen::Vector3d actual_wheel = wheelMidpointBase(chassis.length, actual_angles, config.hip_midpoint_base);
  const double actual_wheel_offset = forward.dot(rotation * actual_wheel);
  const double pitch_reference = feedback.reference[BODY_PITCH];
  const Eigen::Vector2d reference_angles(feedback.reference[THETA_L] - pitch_reference,
                                         feedback.reference[THETA_R] - pitch_reference);
  const Eigen::Vector3d reference_wheel =
      wheelMidpointBase(Eigen::Vector2d::Constant(requested_length), reference_angles, config.hip_midpoint_base);
  // The equilibrium reference has zero roll; retain its existing pitch-only projection.
  const double reference_wheel_offset =
      std::cos(pitch_reference) * reference_wheel.x() + std::sin(pitch_reference) * reference_wheel.z();
  const double base_position_error =
      forward.head<2>().dot(chassis.base_position_world - feedback.base_position_reference);
  // Lift the world-base task into the retained wheel-coordinate model.  The
  // observed wheel integral stays continuous, including while spinning in RAW.
  const double wheel_position_error = base_position_error + actual_wheel_offset - reference_wheel_offset;
  feedback.reference[S] = chassis.x[S] - wheel_position_error;
}

void Normal::computeFeedback(double velocity_reference, double yaw_rate, double requested_length)
{
  updateTaskReference(velocity_reference, yaw_rate, requested_length);
  const auto& config = controller->lqr_config_;
  const auto& chassis = controller->chassis_state_;
  auto& feedback = controller->normal_feedback_;
  Gain10 gain;
  Input4 feedforward;
  evaluate(config, chassis.length, gain, feedforward);
  feedback.output = feedforward - gain * (chassis.x - feedback.reference);
  feedback.active = true;
}

Joint6 Normal::computeGroundTorques(double velocity_reference, double yaw_rate, double requested_length)
{
  const auto& chassis = controller->chassis_state_;
  const auto& model = *controller->getModelParams();
  const double wheel_track = controller->getChassisGeometryParams()->wheel_track;
  auto& feedback = controller->normal_feedback_;
  const double circle = chassis.x_vel * chassis.x[YAW_RATE];
  computeFeedback(velocity_reference, yaw_rate, requested_length);
  const ros::Duration period(chassis.dt);
  const double roll_force = roll_->computeCommand(-chassis.roll, -chassis.roll_rate, period);
  const double length_error = requested_length - chassis.length.mean();
  const double length_rate_error = -chassis.dlength.mean();
  const auto rotation = (Eigen::AngleAxisd(chassis.pitch, Eigen::Vector3d::UnitY()) *
                         Eigen::AngleAxisd(chassis.roll, Eigen::Vector3d::UnitX()))
                            .toRotationMatrix();
  for (int side = 0; side < 2; ++side)
  {
    const auto& pos = controller->getLegState(static_cast<Side>(side)).vmc->getPos();
    double pid = legs_[side]->computeCommand(length_error, length_rate_error, period);
    clamp(pid, -150., 150.);
    const double turning = model.M * circle * pos.L0 / wheel_track;
    const double turning_force = side == LEFT ? -turning : turning;
    const double roll_component = side == LEFT ? roll_force : -roll_force;
    const double spring_force = -controller->springForce(pos.L0);
    const Eigen::Vector3d upward(std::sin(pos.theta), 0., std::cos(pos.theta));
    const double vertical_projection = (rotation * upward).z();
    // Length PID acts directly at the axial port; only the vertical support
    // components require conversion through the leg projection.
    feedback.axial_force[side] =
        pid + (turning_force + model.f_gravity + roll_component) / vertical_projection + spring_force;
  }
  double left_torque[2], right_torque[2];
  controller->getLegState(LEFT).vmc->legConv(feedback.axial_force[LEFT], feedback.output[2], left_torque);
  controller->getLegState(RIGHT).vmc->legConv(feedback.axial_force[RIGHT], feedback.output[3], right_torque);
  Joint6 output;
  output << left_torque[0], left_torque[1], right_torque[0], right_torque[1], feedback.output[0], feedback.output[1];
  return output;
}

void Normal::requestMode(int mode)
{
  // All Normal action exits occur before the ground KF/feedback branch.
  controller->integrateVelocity();
  if (mode == PROTECT || mode == SIT_DOWN)
    controller->chassis_state_.x[S] = 0.;
  auto& result = controller->normal_feedback_;
  result.active = result.reference_valid = false;
  controller->setMode(mode);
  controller->setStateChange(false);
  controller->setCompleteStand(false);
  controller->jumpCmd_ = false;
  jump_phase_ = IDLE;
}
Joint6 Normal::executeJump(const ros::Time& time, const ros::Duration& period)
{
  controller->integrateVelocity();
  const auto& action = controller->action_params_;
  const auto& body = controller->chassis_state_;
  auto& left = controller->getLegState(LEFT);
  auto& right = controller->getLegState(RIGHT);
  const double length = (left.vmc->getPos().L0 + right.vmc->getPos().L0) / 2.;
  const double gravity = controller->getModelParams()->f_gravity;
  const double roll_force = roll_->computeCommand(-body.roll, -body.roll_rate, period);
  LegCommand commands[2]{};
  for (int side = 0; side < 2; ++side)
  {
    auto& leg = side == 0 ? left : right;
    const auto& pos = leg.vmc->getPos();
    const double x = (pos.L0 - .12) / (.35 - .11);
    const double shape = 1. - 3. * x * x + 2. * x * x * x;
    double force = 0.;
    if (jump_phase_ == LEG_RETRACTION)
      force = legs_[side]->computeCommand(jumpLengthDes[LEG_RETRACTION].second - .02 - length, period) +
              gravity / std::cos(pos.theta) + (side == 0 ? roll_force : -roll_force);
    else if (jump_phase_ == JUMP_UP)
      force = action.jump_up_force * shape + gravity;
    else
    {
      const double flipped = 1. - x;
      force = -action.off_ground_force * (1. - 3. * flipped * flipped + 2. * flipped * flipped * flipped);
    }
    commands[side].force = force - controller->springForce(pos.L0);
    // The ground K10 is not used during the jump action.
    // This is the original action's mechanical PID port, replacing only the old K6 flight row.
    commands[side].torque = thetas_[side]->computeCommand(-pos.theta, period);
    leg.vmc->legConv(commands[side].force, commands[side].torque, commands[side].input);
  }
  const bool arrived =
      jump_phase_ == LEG_RETRACTION ? length < .13 : jump_phase_ == JUMP_UP ? length > .33 : length < .14;
  if (arrived)
    jump_dwell_ += period.toSec();
  const double dwell = jump_phase_ == LEG_RETRACTION ? .010 : jump_phase_ == JUMP_UP ? .004 : .100;
  if (jump_dwell_ >= dwell)
  {
    jump_dwell_ = 0.;
    if (jump_phase_ == LEG_RETRACTION)
      jump_phase_ = JUMP_UP;
    else if (jump_phase_ == JUMP_UP)
      jump_phase_ = OFF_GROUND;
    else
    {
      jump_phase_ = IDLE;
      last_jump_time_ = time.toSec();
      controller->jumpCmd_ = false;
      controller->setStateChange(false);
      controller->setCompleteStand(false);
      auto& result = controller->normal_feedback_;
      result.reference_valid = false;
      ROS_INFO("[balance] Jump end; re-enter Normal ten-state feedback");
    }
  }
  return jointCommands(commands[0], commands[1]);
}

}  // namespace rm_chassis_controllers
