#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include "bipedal_wheel_controller/controller.h"

namespace rm_chassis_controllers
{
namespace
{
AttitudeEstimator::Params attitudeTestParams()
{
  // Explicit test scenario values, independent of the production YAML tuning.
  AttitudeEstimator::Params params{};
  params.enabled = true;
  params.accel_gain_rate = 0.24;
  params.accel_error_low = 0.3;
  params.accel_error_high = 0.5;
  params.accel_gate_filter_tau = 0.4;
  params.yaw_accel_gate_low = 2.0;
  params.yaw_accel_gate_high = 5.0;
  params.yaw_accel_filter_tau = 0.02;
  params.spin_rate_low = 3.0;
  params.spin_rate_high = 8.0;
  params.spin_gain_scale = 0.10;
  return params;
}

void setAttitudeTestParams(ros::NodeHandle& nh, const AttitudeEstimator::Params& params, double radius_x = 0.)
{
  nh.setParam("attitude_estimator/enabled", params.enabled);
  nh.setParam("attitude_estimator/accel_gain_rate", params.accel_gain_rate);
  nh.setParam("attitude_estimator/accel_error_low", params.accel_error_low);
  nh.setParam("attitude_estimator/accel_error_high", params.accel_error_high);
  nh.setParam("attitude_estimator/accel_gate_filter_tau", params.accel_gate_filter_tau);
  nh.setParam("attitude_estimator/yaw_accel_gate_low", params.yaw_accel_gate_low);
  nh.setParam("attitude_estimator/yaw_accel_gate_high", params.yaw_accel_gate_high);
  nh.setParam("attitude_estimator/yaw_accel_filter_tau", params.yaw_accel_filter_tau);
  nh.setParam("attitude_estimator/spin_rate_low", params.spin_rate_low);
  nh.setParam("attitude_estimator/spin_rate_high", params.spin_rate_high);
  nh.setParam("attitude_estimator/spin_gain_scale", params.spin_gain_scale);
  nh.setParam("centripetal_radius_x", radius_x);
}

class YawTraceController : public BipedalController
{
public:
  geometry_msgs::Vector3 before_yaw_correction;

  void moveJoint(const ros::Time& time, const ros::Duration& period) override
  {
    before_yaw_correction = vel_cmd_;
    BipedalController::moveJoint(time, period);
  }
};
}  // namespace

// Exercise production methods with in-memory handles and a private rostest master.
// No RobotHW, simulation, or bus is involved. Status tests use only private ROS topics.
class BipedalObservationTest : public ::testing::Test
{
protected:
  YawTraceController controller_;
  double positions_[6]{}, velocities_[6]{}, efforts_[6]{}, commands_[6]{};
  double orientation_[4]{0., 0., 0., 1.}, gyro_[3]{}, acceleration_[3]{0., 0., 9.81};
  tf2_ros::Buffer transforms_;
  std::vector<hardware_interface::JointHandle> handles_;
  control_toolbox::Pid roll_{1500., 0., 35., 30., -30.};
  control_toolbox::Pid leg_l_{1000., 100., 60., 10., -10.}, leg_r_{1000., 100., 60., 10., -10.};
  control_toolbox::Pid theta_l_, theta_r_;
  std::unique_ptr<Normal> normal_;
  std::unique_ptr<RampFilter<double>> ramp_x_, ramp_y_, ramp_w_;

  void SetUp() override
  {
    ros::Time::init();
    for (int i = 0; i < 6; ++i)
      handles_.emplace_back(hardware_interface::JointStateHandle(std::to_string(i), &positions_[i],
                                                               &velocities_[i], &efforts_[i]), &commands_[i]);
    for (auto &handle : handles_)
      controller_.joint_handles_.push_back(&handle);
    controller_.left_hip_joint_handle_ = handles_[0];
    controller_.left_knee_joint_handle_ = handles_[1];
    controller_.right_hip_joint_handle_ = handles_[2];
    controller_.right_knee_joint_handle_ = handles_[3];
    controller_.left_wheel_joint_handle_ = handles_[4];
    controller_.right_wheel_joint_handle_ = handles_[5];
    controller_.imu_handle_ = hardware_interface::ImuSensorHandle(
        "test_imu", "test_imu_frame", orientation_, nullptr, gyro_, nullptr, acceleration_, nullptr);
    controller_.robot_state_handle_ = rm_control::RobotStateHandle("test_state", &transforms_);
    positions_[0] = positions_[2] = 2.7 - M_PI;
    positions_[1] = positions_[3] = M_PI - 2.7;
    for (int side = 0; side < 2; ++side)
    {
      auto &vmc = controller_.leg_state_[side].vmc;
      vmc = std::make_shared<VMC>(.21, .248);
      vmc->calcJacobian(2.7, M_PI - 2.7);
      vmc->legPos(2.7, M_PI - 2.7);
    }
    auto &config = controller_.lqr_config_;
    config.wheel_radius = .08;
    controller_.wheel_radius_ = config.wheel_radius;
    config.domain << .06, .40, .06, .40;
    // Simple valid trim and constant gains, only for exercising the real Normal path.
    config.model.geometry_domain << .06, .40;
    config.model.mb = 10.;
    config.model.g = 9.8;
    for (auto &leg : config.model.legs)
    {
      leg.mass = 1.;
      leg.lb[0] = .1;
      leg.lw[0] = .2;
      leg.inertia[0] = .01;
    }
    config.coeffs(0, 4 * V) = config.coeffs(0, 1 + 4 * V) = 1.;
    controller_.model_params_ = std::make_shared<ModelParams>();
    controller_.model_params_->M = 12.;
    controller_.model_params_->f_gravity = 110.;
    controller_.chassis_geometry_params_ = std::make_shared<ChassisGeometryParams>();
    controller_.chassis_geometry_params_->wheel_track = .446;
    controller_.legCmd_ = .15;
    controller_.balance_mode_ = NORMAL;
    controller_.complete_stand_ = true;
    controller_.attitude_estimator_.configure(attitudeTestParams());
    controller_.velocity_kf_.configure(VelocityKalmanFilter::Params{});
    stageGain(config.coeffs, config.q, config.r);
    normal_.reset(new Normal(&controller_, {&leg_l_, &leg_r_},
                             &roll_, {&theta_l_, &theta_r_}));
    state().linear_acc.z = 9.81;
    prepareCycle();
  }

  ChassisState &state() { return controller_.chassis_state_; }
  NormalFeedback &feedback() { return controller_.normal_feedback_; }
  Config &config() { return controller_.lqr_config_; }
  bool setupAttitudeEstimator(ros::NodeHandle& nh)
  {
    return controller_.setupAttitudeEstimator(nh);
  }
  AttitudeEstimator& attitudeEstimator()
  {
    return controller_.attitude_estimator_;
  }
  void imuCycle(double time, double dt = .001)
  {
    state().dt = dt;
    controller_.updateEstimation(ros::Time(time));
    controller_.updateChassisState();
    controller_.updateGroundVelocity();
  }
  Eigen::Vector3d imuPosition() const
  {
    return controller_.imu_position_base_;
  }
  void resetEstimators()
  {
    controller_.attitude_estimator_.reset();
    controller_.velocity_kf_.reset();
  }
  void legCommand(double length) { controller_.legCmd_ = length; }
  double observation_time_{0.};
  void observe(double time, double dt = .001)
  {
    observation_time_ = time;
    state().dt = dt;
    controller_.rotation_world_base_ =
        (Eigen::AngleAxisd(state().yaw, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(state().pitch, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(state().roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
    Joint6 position, velocity;
    for (int i = 0; i < 6; ++i)
    {
      position[i] = positions_[i];
      velocity[i] = velocities_[i];
    }
    controller_.updateVirtualLegs(position, velocity);
    controller_.updateChassisState();
  }
  void baseMode(int mode) { controller_.state_ = mode; }
  void prepareYawLoop(double previous, double acceleration = 8.)
  {
    controller_.starting(ros::Time::now());
    controller_.vel_cmd_ = geometry_msgs::Vector3{};
    ramp_w_->clear(0.);
    controller_.state_ = rm_msgs::ChassisCmd::RAW;
    controller_.state_changed_ = false;
    controller_.balance_mode_ = NORMAL;
    controller_.complete_stand_ = true;
    controller_.timeout_ = 1.;
    controller_.publish_rate_ = 0.;
    controller_.enable_odom_tf_ = false;
    controller_.odom2base_.header.frame_id = "odom";
    controller_.odom2base_.child_frame_id = "base_link";
    controller_.odom2base_.transform.rotation.w = 1.;
    controller_.twist_angular_ = 0.;
    controller_.pid_follow_.initPid(0., 0., 0., 0., 0.);
    PowerLimitConfig power;
    power.vel_coeff = .016;
    power.effort_coeff = 1.339;
    power.power_offset = 0.;
    controller_.power_limit_rt_buffer_.initRT(power);
    geometry_msgs::TransformStamped transform;
    transform.header.frame_id = "base_link";
    transform.child_frame_id = "test_imu_frame";
    transform.transform.rotation.w = 1.;
    EXPECT_TRUE(transforms_.setTransform(transform, "test", true));
    controller_.cmd_struct_ = Command{};
    auto& command = controller_.cmd_struct_.cmd_chassis_;
    command.mode = rm_msgs::ChassisCmd::RAW;
    command.accel.linear.x = command.accel.linear.y = 1.;
    command.accel.angular.z = acceleration;
    command.command_source_frame = command.follow_source_frame = "test_imu_frame";
    command.power_limit = 40.;
    controller_.cmd_struct_.cmd_vel_.angular.z = previous;
    controller_.cmd_struct_.stamp_ = ros::Time::now();
    controller_.cmd_rt_buffer_.initRT(controller_.cmd_struct_);
    // Establish history through real cycles, so the test also works before the fix.
    const int cycles = static_cast<int>(std::ceil(std::abs(previous) / (acceleration * .001)));
    for (int i = 0; i < cycles; ++i)
    {
      receiveYawVelocity(previous);
      yawCycle(acceleration * .001);
    }
    EXPECT_NEAR(controller_.getVelCmd().z, previous, 1e-10);
    controller_.state_ = rm_msgs::ChassisCmd::FOLLOW;
    command.mode = rm_msgs::ChassisCmd::FOLLOW;
    command.follow_vel_des = previous;
    controller_.cmd_struct_.cmd_vel_.angular.z = 0.;
    controller_.cmd_rt_buffer_.initRT(controller_.cmd_struct_);
  }
  void receiveYawMode(int mode, double follow_target = 0., double acceleration = 8.)
  {
    rm_msgs::ChassisCmdPtr message(new rm_msgs::ChassisCmd(controller_.cmd_struct_.cmd_chassis_));
    message->mode = mode;
    message->follow_vel_des = follow_target;
    message->accel.angular.z = acceleration;
    controller_.cmdChassisCallback(message);
  }
  void receiveYawVelocity(double target, double x = 0., double y = 0.)
  {
    geometry_msgs::TwistPtr message(new geometry_msgs::Twist);
    message->angular.z = target;
    message->linear.x = x;
    message->linear.y = y;
    controller_.cmdVelCallback(message);
  }
  double yawCycle(double max_step = .008)
  {
    const double previous = controller_.getVelCmd().z;
    const auto time = ros::Time::now();
    controller_.last_status_time_ = time.toSec();
    controller_.update(time, ros::Duration(.001));
    const auto command = controller_.getVelCmd();
    EXPECT_LE(std::abs(command.z - previous), max_step + 1e-10);
    EXPECT_NEAR(ramp_w_->output(), command.z, 1e-12);
    EXPECT_DOUBLE_EQ(controller_.before_yaw_correction.x, command.x);
    EXPECT_DOUBLE_EQ(controller_.before_yaw_correction.y, command.y);
    EXPECT_TRUE(feedback().active);
    EXPECT_TRUE(feedback().reference_valid);
    EXPECT_NEAR(feedback().reference[YAW_RATE], command.z, 1e-12);
    return command.z;
  }
  void velocityCommand(double velocity) { controller_.vel_cmd_.x = velocity; }
  void yawCommand(double velocity) { controller_.vel_cmd_.z = velocity; }
  void integrate() { controller_.integrateVelocity(); }
  void ground()
  {
    controller_.updateGroundVelocity();
    controller_.integrateVelocity();
  }
  void setLegMotion(int side, double length, double angle, double length_rate, double angle_rate)
  {
    const double l1 = .21, l2 = .248;
    const double separation = std::acos((l1 * l1 + length * length - l2 * l2) / (2. * l1 * length));
    const double separation_rate =
        -(1. - (l1 * l1 - l2 * l2) / (length * length)) * length_rate / (2. * l1 * std::sin(separation));
    positions_[2 * side] = angle - M_PI_2 + separation;
    positions_[2 * side + 1] = angle + M_PI_2 - separation;
    velocities_[2 * side] = angle_rate + separation_rate;
    velocities_[2 * side + 1] = angle_rate - separation_rate;
  }
  geometry_msgs::Twist odometry() { return controller_.odometry(); }
  void stageGain(const Eigen::Matrix<double, 10, 40> &coeffs, const State10 &q, const Input4 &r)
  {
    GainUpdate update;
    update.coeffs = coeffs;
    update.q = q;
    update.r = r;
    controller_.gain_update_buffer_.writeFromNonRT(update);
  }
  void applyCommands(const Joint6& commands)
  {
    setJointCommands(controller_.joint_handles_, commands);
  }
  void execute()
  {
    applyCommands(normal_->execute(ros::Time(observation_time_), ros::Duration(state().dt)));
  }
  void updateReference(double velocity, double yaw_rate, double length)
  {
    normal_->updateTaskReference(velocity, yaw_rate, length);
  }
  void computeFeedback(double velocity, double yaw_rate, double length)
  {
    normal_->computeFeedback(velocity, yaw_rate, length);
  }
  void prepareMechanicalModes()
  {
    controller_.leg_threshold_params_ = std::make_shared<LegStateThresholdParams>();
    auto& limits = *controller_.leg_threshold_params_;
    limits.under_lower = -.8708;
    limits.under_upper = -.8;
    limits.front_lower = -.8708;
    limits.front_upper = 2.6416;
    limits.behind_lower = -.8;
    limits.behind_upper = 2.6416;
    limits.upstair_des_theta = 1.1;
    limits.upstair_des_length = .14;
    limits.upstair_exit_theta_threshold = 1.;
    limits.upstair_exit_length_threshold = .24;
    limits.arrive_time_threshold = .1;
    leg_l_.initPid(1e8, 0., 0., 0., 0.);
    leg_r_.initPid(1e8, 0., 0., 0., 0.);
    theta_l_.initPid(7., 0., 0., 0., 0.);
    theta_r_.initPid(7., 0., 0., 0., 0.);
  }
  Eigen::Vector2d virtualInput(const Joint6& commands, Side side)
  {
    return controller_.getLegState(side).vmc->jacobian().transpose().inverse() * commands.segment<2>(2 * side);
  }
  void reenter()
  {
    controller_.setStateChange(false);
  }
  void jump()
  {
    controller_.jumpCmd_ = true;
  }
  void overturn()
  {
    controller_.overturn_ = true;
  }
  void prepareCycle()
  {
    ros::NodeHandle nh("~cycle");
    controller_.mode_manager_ = std::make_shared<ModeManager>(&controller_, nh);
    ramp_x_.reset(new RampFilter<double>(1., .001));
    ramp_y_.reset(new RampFilter<double>(1., .001));
    ramp_w_.reset(new RampFilter<double>(1., .001));
    controller_.ramp_x_ = ramp_x_.get();
    controller_.ramp_y_ = ramp_y_.get();
    controller_.ramp_w_ = ramp_w_.get();
    controller_.legged_chassis_mode_pub_.reset(
        new realtime_tools::RealtimePublisher<rm_msgs::LeggedChassisMode>(nh, "mode", 1));
    controller_.unstick_pub_ = nh.advertise<std_msgs::Bool>("unstick", 1);
    controller_.state_ = rm_msgs::ChassisCmd::FOLLOW;
  }
  void missingTfCycle()
  {
    controller_.last_status_time_ = 10.; // Compatibility publishers are prepared only by status tests.
    controller_.moveJoint(ros::Time(10.), ros::Duration(.001));
  }
  void restart()
  {
    prepareCycle();
    controller_.starting(ros::Time(20.));
    EXPECT_EQ(controller_.state_, rm_msgs::ChassisCmd::FALLEN);
  }
  void cycleWithPreStartCommand()
  {
    restart();
    ros::NodeHandle nh("~startup");
    controller_.legged_chassis_mode_pub_.reset(
        new realtime_tools::RealtimePublisher<rm_msgs::LeggedChassisMode>(nh, "mode", 1));
    controller_.unstick_pub_ = nh.advertise<std_msgs::Bool>("unstick", 1);
    geometry_msgs::TransformStamped transform;
    transform.header.frame_id = "base_link";
    transform.child_frame_id = "test_imu_frame";
    transform.transform.rotation.w = 1.;
    ASSERT_TRUE(transforms_.setTransform(transform, "test", true));
    // ChassisBase has selected RAW from the existing command buffer.
    controller_.cmd_struct_.stamp_ = ros::Time(19.);
    controller_.cmd_struct_.cmd_chassis_.stamp = ros::Time(19.);
    controller_.cmd_struct_.cmd_chassis_.mode = rm_msgs::ChassisCmd::RAW;
    controller_.cmd_rt_buffer_.initRT(controller_.cmd_struct_);
    controller_.state_ = rm_msgs::ChassisCmd::RAW;
    controller_.last_status_time_ = 20.001;
    controller_.moveJoint(ros::Time(20.001), ros::Duration(.001));
  }
  void stopStartYawRamp(double previous)
  {
    ramp_w_->clear(previous);
    controller_.stopping(ros::Time(10.));
    EXPECT_DOUBLE_EQ(ramp_w_->output(), previous);
    // Call the real starting() without prepareCycle(): rebuilding the fixture
    // ramps here would hide stale state from the previous run.
    controller_.starting(ros::Time(20.));
    EXPECT_DOUBLE_EQ(ramp_w_->output(), 0.);
    EXPECT_DOUBLE_EQ(controller_.vel_cmd_.z, 0.);
    EXPECT_EQ(controller_.state_, rm_msgs::ChassisCmd::FALLEN);
    for (double command : commands_) EXPECT_DOUBLE_EQ(command, 0.);
  }
  double rollDerivative()
  {
    double p, i, d;
    roll_.getCurrentPIDErrors(&p, &i, &d);
    return d;
  }

  uint64_t cycleSeq() const { return controller_.status_cycle_seq_; }
  void statusSnapshot(const ros::Time &time, rm_msgs::LeggedChassisStatus &chassis, rm_msgs::LeggedLQRStatus &lqr)
  {
    ros::NodeHandle nh("~status");
    // Only the publisher storage is prepared here; all field projection uses production code.
    controller_.legged_chassis_status_pub_.reset(
        new realtime_tools::RealtimePublisher<rm_msgs::LeggedChassisStatus>(nh, "chassis", 1));
    controller_.lqr_status_pub_.reset(
        new realtime_tools::RealtimePublisher<rm_msgs::LeggedLQRStatus>(nh, "lqr", 1));
    controller_.legged_chassis_status_pub_->msg_.linear_acc_base.resize(3);
    auto &m = controller_.lqr_status_pub_->msg_;
    m.left_leg_ref.resize(6);
    m.right_leg_ref.resize(6);
    m.left_leg_error.resize(6);
    m.right_leg_error.resize(6);
    m.left_leg_u.resize(2);
    m.right_leg_u.resize(2);
    m.F_leg.resize(2);
    m.unstick.resize(2);
    bool got_chassis = false, got_lqr = false;
    auto chassis_sub = nh.subscribe<rm_msgs::LeggedChassisStatus>("chassis", 1,
        [&](const rm_msgs::LeggedChassisStatus::ConstPtr &msg) { chassis = *msg; got_chassis = true; });
    auto lqr_sub = nh.subscribe<rm_msgs::LeggedLQRStatus>("lqr", 1,
        [&](const rm_msgs::LeggedLQRStatus::ConstPtr &msg) { lqr = *msg; got_lqr = true; });
    const auto deadline = ros::WallTime::now() + ros::WallDuration(2.);
    while ((!got_chassis || !got_lqr) && ros::WallTime::now() < deadline)
    {
      controller_.publishCompatibilityStatus(time);
      ros::spinOnce();
      ros::WallDuration(.001).sleep();
    }
    ASSERT_TRUE(got_chassis);
    ASSERT_TRUE(got_lqr);
  }
};

TEST_F(BipedalObservationTest, ModesReturnCompleteCommandsWithoutWritingHandles)
{
  observe(10.);
  std::fill(std::begin(commands_), std::end(commands_), 123.);
  const Joint6 result = normal_->execute(ros::Time(10.), ros::Duration(.001));
  EXPECT_TRUE(result.allFinite());
  EXPECT_GT(result.head<4>().norm(), 1.);
  EXPECT_DOUBLE_EQ(result[4], feedback().output[0]);
  EXPECT_DOUBLE_EQ(result[5], feedback().output[1]);
  for (double command : commands_)
    EXPECT_DOUBLE_EQ(command, 123.);
  control_toolbox::Pid wheel_l(2., 0., 0., 0., 0.), wheel_r(3., 0., 0., 0., 0.), diff, yaw;
  Protect protect(&controller_, { &leg_l_, &leg_r_ }, { &theta_l_, &theta_r_ }, { &wheel_l, &wheel_r }, &diff, &yaw);
  velocities_[4] = 2.;
  velocities_[5] = -3.;
  controller_.setMode(PROTECT);
  reenter();
  const Joint6 protected_result = protect.execute(ros::Time(10.001), ros::Duration(.001));
  EXPECT_DOUBLE_EQ(protected_result[4], -4.);
  EXPECT_DOUBLE_EQ(protected_result[5], 9.);
  for (double command : commands_)
    EXPECT_DOUBLE_EQ(command, 123.);
  controller_.setMode(SIT_DOWN);
  controller_.setStateChange(false);
  baseMode(rm_msgs::ChassisCmd::FALLEN);
  SitDown sit(&controller_);
  EXPECT_TRUE(sit.execute(ros::Time(10.001), ros::Duration(.001)).isZero());
  for (double command : commands_)
    EXPECT_DOUBLE_EQ(command, 123.);
}

TEST_F(BipedalObservationTest, MechanicalModesKeepForceLimitPlacementAndSwingControl)
{
  prepareMechanicalModes();
  // UNDER, BEHIND and FRONT exercise the shared classifier and position/rate selection.
  const double cases[][3] = { { -.83, .15, 0. }, { .2, .15, 0. }, { -1.1, .32, .2 } };
  for (const auto& sample : cases)
  {
    SCOPED_TRACE(sample[0]);
    for (Side side : { LEFT, RIGHT })
    {
      controller_.getLegState(side).vmc->resetSpeedFilter();
      setLegMotion(side, sample[1], sample[0], 0., sample[2]);
    }
    observe(10.);
    control_toolbox::Pid rate_l(3., 0., 0., 0., 0.), rate_r(3., 0., 0., 0., 0.);
    const std::vector<control_toolbox::Pid*> swing{ &theta_l_, &theta_r_, &rate_l, &rate_r };
    StandUp stand(&controller_, { &leg_l_, &leg_r_ }, swing);
    Upstairs upstairs(&controller_, { &leg_l_, &leg_r_ }, swing);
    std::fill(std::begin(commands_), std::end(commands_), 123.);
    controller_.setMode(STAND_UP);
    reenter();
    const Joint6 stand_result = stand.execute(ros::Time(10.), ros::Duration(.001));
    controller_.setMode(UPSTAIRS);
    reenter();
    const Joint6 upstairs_result = upstairs.execute(ros::Time(10.), ros::Duration(.001));
    for (Side side : { LEFT, RIGHT })
    {
      const double gravity_moment = 2.0f * 9.81f * (0.218f * sample[1] + 0.075f);
      const double beta = sample[0] + M_PI / 8.;
      const auto stand_input = virtualInput(stand_result, side);
      const auto upstairs_input = virtualInput(upstairs_result, side);
      // StandUp clips only PID to 100 N, then adds the spring and leg weight.
      const double length_pid = sample[0] == .2 ? -100. : 100.;
      EXPECT_NEAR(stand_input[0], length_pid - controller_.springForce(sample[1]) - gravity_moment * std::cos(beta),
                  1e-6);
      // Upstairs clips the combined axial force (including spring) to 250 N.
      EXPECT_NEAR(upstairs_input[0], -250., 1e-6);
      const bool front = sample[0] < -.8708;
      const double stand_swing = front ? 3. * (-5. - sample[2]) : sample[0] == .2 ? -.035 : 0.;
      const double upstairs_swing = front ? 3. * (-5. - sample[2]) : 7. * (1.1 - sample[0]);
      EXPECT_NEAR(stand_input[1], stand_swing + gravity_moment * std::sin(beta), 1e-6);
      EXPECT_NEAR(upstairs_input[1], upstairs_swing, 1e-6);
    }
    EXPECT_TRUE(stand_result.tail<2>().isZero());
    EXPECT_TRUE(upstairs_result.tail<2>().isZero());
    for (double command : commands_)
      EXPECT_DOUBLE_EQ(command, 123.);
  }
}

TEST_F(BipedalObservationTest, RecoverySharesLegVelocityMappingAcrossAllSelectionBranches)
{
  // roll, left/right mechanical angle, expected left/right velocity setpoints.
  const double cases[][5] = { { -.6, .0, .1, 5., 0. },
                              { .6, .0, .1, 0., 5. },
                              { 0., .0, -1.3, 5., 0. },
                              { 0., -1.3, .0, 0., 5. },
                              { 0., .0, .1, 5., 5. } };
  state().pitch = .5;  // Keep the recovery exit condition false.
  state().recovery_pitch = 1.;
  for (const auto& sample : cases)
  {
    SCOPED_TRACE(sample[0]);
    setLegMotion(LEFT, .25, sample[1], 0., 0.);
    setLegMotion(RIGHT, .25, sample[2], 0., 0.);
    observe(10.);
    state().recovery_roll = sample[0];
    control_toolbox::Pid rate_l(2., 0., 0., 0., 0.), rate_r(2., 0., 0., 0., 0.), diff(3., 0., 0., 0., 0.);
    Recover recover(&controller_, { &leg_l_, &leg_r_ }, { &theta_l_, &theta_r_, &rate_l, &rate_r }, &diff);
    controller_.setMode(RECOVER);
    reenter();
    std::fill(std::begin(commands_), std::end(commands_), 123.);
    const Joint6 result = recover.execute(ros::Time(10.), ros::Duration(.001));
    const double synchronization = sample[3] == sample[4] ? 3. * (sample[2] - sample[1]) : 0.;
    EXPECT_NEAR(virtualInput(result, LEFT)[1], 5. * sample[3] + synchronization, 1e-9);
    EXPECT_NEAR(virtualInput(result, RIGHT)[1], 5. * sample[4] - synchronization, 1e-9);
    EXPECT_TRUE(result.tail<2>().isZero());
    EXPECT_EQ(controller_.getBalanceMode(), RECOVER);
    for (double command : commands_)
      EXPECT_DOUBLE_EQ(command, 123.);
    controller_.setRecoveryLegSpdTurnback(true);
    const Joint6 reversed = recover.execute(ros::Time(10.001), ros::Duration(.001));
    EXPECT_NEAR(virtualInput(reversed, LEFT)[1], -5. * sample[3] + synchronization, 1e-9);
    EXPECT_NEAR(virtualInput(reversed, RIGHT)[1], -5. * sample[4] - synchronization, 1e-9);
  }
}

TEST_F(BipedalObservationTest, SpringCompensationMatchesReferenceCurve)
{
  // Reference values retain the float constants used by the original controller fit.
  const double cases[][2] = { { .06, -7.083710578124993 }, { .15, 67.86121426391603 }, { .20, 93.86939477539065 },
                              { .21, 97.91999804370116 },  { .348, 123.1070205465 },   { .40, 121.87998852539064 } };
  for (const auto& sample : cases)
  {
    SCOPED_TRACE(sample[0]);
    EXPECT_NEAR(controller_.springForce(sample[0]), sample[1], 1e-9);
  }
}

TEST_F(BipedalObservationTest, NormalSubtractsEachSpringBeforeVmcMapping)
{
  // Isolate spring compensation while exercising the production Normal command path.
  leg_l_.initPid(0., 0., 0., 0., 0.);
  leg_r_.initPid(0., 0., 0., 0., 0.);
  roll_.initPid(0., 0., 0., 0., 0.);
  controller_.getModelParams()->f_gravity = 0.;
  positions_[2] = 2.55 - M_PI;
  positions_[3] = M_PI - 2.55;
  observe(10.);
  execute();
  ASSERT_TRUE(feedback().active);
  ASSERT_GT(std::abs(state().length[LEFT] - state().length[RIGHT]), .01);
  for (const auto side : {LEFT, RIGHT})
  {
    auto &vmc = *controller_.getLegState(side).vmc;
    const double spring = controller_.springForce(vmc.getPos().L0);
    ASSERT_GT(spring, 1.);
    EXPECT_NEAR(feedback().axial_force[side], -spring, 1e-9);
    double expected[2];
    vmc.legConv(-spring, feedback().output[2 + side], expected);
    EXPECT_NEAR(commands_[2 * side], expected[0], 1e-9);
    EXPECT_NEAR(commands_[2 * side + 1], expected[1], 1e-9);
  }
}

TEST_F(BipedalObservationTest, NormalUsesOnlyModelFeedbackAtWheelAndSwingPorts)
{
  for (int input = 0; input < 4; ++input)
    for (int index = 0; index < 10; ++index)
      config().coeffs(0, input + 4 * index) = .05 * (input + 1) * (index + 1);
  config().uff << .1, -.2, .3, -.4;
  state().angular_vel.y = .7;
  velocities_[0] = .3;
  velocities_[1] = -.1;
  velocities_[2] = -.2;
  velocities_[3] = .4;
  for (int mode : { rm_msgs::ChassisCmd::FOLLOW, rm_msgs::ChassisCmd::RAW })
  {
    baseMode(mode);
    yawCommand(10.);
    observe(10.);
    execute();
    ASSERT_TRUE(feedback().active);
    Gain10 gain;
    Input4 feedforward;
    evaluate(config(), state().length, gain, feedforward);
    const Input4 expected = feedforward - gain * (state().x - feedback().reference);
    EXPECT_TRUE(feedback().output.isApprox(expected, 1e-12));
    for (const auto side : { LEFT, RIGHT })
    {
      double joint_torques[2];
      controller_.getLegState(side).vmc->legConv(feedback().axial_force[side], expected[2 + side], joint_torques);
      EXPECT_NEAR(commands_[2 * side], joint_torques[0], 1e-12);
      EXPECT_NEAR(commands_[2 * side + 1], joint_torques[1], 1e-12);
      EXPECT_DOUBLE_EQ(commands_[4 + side], expected[side]);
    }
  }
}

TEST_F(BipedalObservationTest, NormalMeanLengthPidIgnoresSwingAndPitchMotion)
{
  leg_l_.initPid(700., 0., 55., 0., 0.);
  leg_r_.initPid(700., 0., 55., 0., 0.);
  roll_.initPid(0., 0., 0., 0., 0.);
  controller_.getModelParams()->f_gravity = 0.;
  config().coeffs.setZero();
  legCommand(.15);
  for (double pitch : { -.1, 0., .1 })
  {
    SCOPED_TRACE(pitch);
    state().pitch = pitch;
    state().angular_vel.y = .4;
    setLegMotion(LEFT, .14, .3 - pitch, 0., 2.);
    setLegMotion(RIGHT, .16, .2 - pitch, 0., -1.);
    observe(10. + pitch);
    execute();
    ASSERT_TRUE(feedback().active);
    ASSERT_GT(std::abs(state().base_height_rate), .001);
    EXPECT_NEAR(leg_l_.getCurrentCmd(), 0., 1e-10);
    EXPECT_NEAR(leg_r_.getCurrentCmd(), 0., 1e-10);
    for (const auto side : { LEFT, RIGHT })
      EXPECT_NEAR(feedback().axial_force[side] + controller_.springForce(state().length[side]), 0., 1e-10);
  }
}

TEST_F(BipedalObservationTest, NormalLengthDampingRemovesJointEnergyWhileSwinging)
{
  // Lengthening while swinging can lower base height. Axial damping must still
  // oppose extension, independently of the sign of the vertical velocity.
  const double length = .15, angle = .3, angle_rate = 2., damping = 55.;
  const double length_rate = .5 * length * std::tan(angle) * angle_rate;
  leg_l_.initPid(0., 0., 0., 0., 0.);
  leg_r_.initPid(0., 0., 0., 0., 0.);
  roll_.initPid(0., 0., 0., 0., 0.);
  controller_.getModelParams()->f_gravity = 0.;
  config().coeffs.setZero();
  for (const auto side : { LEFT, RIGHT })
    setLegMotion(side, length, angle, length_rate, angle_rate);
  observe(10.);
  execute();
  ASSERT_TRUE(feedback().active);
  const Joint6 without_damping = Eigen::Map<Joint6>(commands_);
  leg_l_.initPid(0., 0., damping, 0., 0.);
  leg_r_.initPid(0., 0., damping, 0., 0.);
  observe(10.001);
  execute();
  ASSERT_TRUE(feedback().active);
  ASSERT_LT(state().base_height_rate, 0.);
  ASSERT_GT(state().dlength.minCoeff(), 0.);
  double joint_power = 0.;
  for (int i = 0; i < 4; ++i)
    joint_power += (commands_[i] - without_damping[i]) * velocities_[i];
  EXPECT_LT(joint_power, 0.);
  EXPECT_NEAR(joint_power, -2. * damping * length_rate * length_rate, 1e-10);
}

TEST_F(BipedalObservationTest, StatusReconstructsFullStateReferenceAndErrorWithPitchSigns)
{
  static_assert(ros::message_traits::HasHeader<rm_msgs::LeggedChassisStatus>::value, "ROS tools need a leading header");
  static_assert(ros::message_traits::HasHeader<rm_msgs::LeggedLQRStatus>::value, "ROS tools need a leading header");
  missingTfCycle(); // Count a real moveJoint call using in-memory IMU/TF handles.
  state().x << 1.2, -.3, 7.4, -.8, .11, -.12, .13, -.14, .15, -.16;
  state().length << .18, .23;
  state().roll = -.07;
  state().linear_acc.x = 1.;
  state().linear_acc.y = -2.;
  state().linear_acc.z = 9.7;
  feedback().reference << .9, -.2, 7.1, -.6, .01, -.02, .03, -.04, .05, -.06;
  feedback().reference_valid = feedback().active = true;
  rm_msgs::LeggedChassisStatus c;
  rm_msgs::LeggedLQRStatus f;
  const ros::Time time(1790754500, 123456789);
  statusSnapshot(time, c, f);
  ASSERT_EQ(c.cycle_seq, cycleSeq());
  ASSERT_EQ(c.cycle_seq, f.cycle_seq);
  EXPECT_EQ(c.header.stamp, time);
  EXPECT_EQ(f.header.stamp, time); // Preserve integer nanoseconds, not a double round-trip.
  EXPECT_TRUE(f.reference_valid);
  EXPECT_TRUE(f.normal_active);
  State10 x, ref, error;
  x << c.x, c.x_dot, c.yaw, c.d_yaw, c.left_leg_theta, c.left_leg_theta_dot,
       c.right_leg_theta, c.right_leg_theta_dot, -c.pitch, -c.d_pitch;
  ref << f.left_leg_ref[2], f.left_leg_ref[3], f.yaw_ref, f.yaw_rate_ref,
         f.left_leg_ref[0], f.left_leg_ref[1], f.right_leg_ref[0], f.right_leg_ref[1],
         -f.left_leg_ref[4], -f.left_leg_ref[5];
  error << f.left_leg_error[2], f.left_leg_error[3], c.yaw - f.yaw_ref, c.d_yaw - f.yaw_rate_ref,
           f.left_leg_error[0], f.left_leg_error[1], f.right_leg_error[0], f.right_leg_error[1],
           -f.left_leg_error[4], -f.left_leg_error[5];
  EXPECT_TRUE(x.isApprox(state().x, 1e-14));
  EXPECT_TRUE(ref.isApprox(feedback().reference, 1e-14));
  EXPECT_TRUE(error.isApprox(state().x - feedback().reference, 1e-14));
  EXPECT_DOUBLE_EQ(c.roll, state().roll);
  EXPECT_DOUBLE_EQ(c.left_leg_length, .18);
  EXPECT_DOUBLE_EQ(c.right_leg_length, .23);
  ASSERT_EQ(c.linear_acc_base.size(), 3u);
  EXPECT_DOUBLE_EQ(c.linear_acc_base[2], 9.7);
}

TEST_F(BipedalObservationTest, StatusDistinguishesFallbackReferenceFromInactiveOutput)
{
  state().x.setConstant(.2);
  state().x[YAW] = 7.4;
  state().x[YAW_RATE] = -.8;
  feedback().reference.setConstant(99.); // Old reference must not leak through the invalid flag.
  feedback().output.setConstant(42.);
  feedback().axial_force.setConstant(123.);
  rm_msgs::LeggedChassisStatus c;
  rm_msgs::LeggedLQRStatus f;
  statusSnapshot(ros::Time(10.), c, f);
  EXPECT_FALSE(f.reference_valid);
  EXPECT_FALSE(f.normal_active);
  EXPECT_DOUBLE_EQ(f.yaw_ref, c.yaw);
  EXPECT_DOUBLE_EQ(f.yaw_rate_ref, c.d_yaw);
  for (double e : f.left_leg_error) EXPECT_DOUBLE_EQ(e, 0.);
  for (double u : f.left_leg_u) EXPECT_DOUBLE_EQ(u, 0.);
  for (double force : f.F_leg) EXPECT_DOUBLE_EQ(force, 0.);
  feedback().reference_valid = true; // A retained reference alone does not imply active U/F.
  statusSnapshot(ros::Time(11.), c, f);
  EXPECT_TRUE(f.reference_valid);
  EXPECT_FALSE(f.normal_active);
  EXPECT_DOUBLE_EQ(f.yaw_ref, 99.);
  EXPECT_DOUBLE_EQ(f.yaw_rate_ref, 99.);
  for (double u : f.left_leg_u) EXPECT_DOUBLE_EQ(u, 0.);
}

TEST_F(BipedalObservationTest, StatusCycleCountsCallsAndSurvivesStopStart)
{
  EXPECT_EQ(cycleSeq(), 0u);
  missingTfCycle();
  missingTfCycle(); // Same ROS time and no published status, still a new control cycle.
  EXPECT_EQ(cycleSeq(), 2u);
  controller_.stopping(ros::Time(11.));
  restart();
  EXPECT_EQ(cycleSeq(), 2u);
  missingTfCycle(); // ROS label 10 is now older than starting's label 20.
  EXPECT_EQ(cycleSeq(), 3u);
}

TEST_F(BipedalObservationTest, JitterKeepsNormalReferencePidAndIntegration)
{
  velocities_[4] = velocities_[5] = 2.;
  observe(10.);
  execute();
  ASSERT_TRUE(feedback().active);
  feedback().reference[YAW] = .7;
  double t = 10.;
  for (double interval : {.001, .001023, .000977, .001023, .000977})
  {
    t += interval;
    observe(t); // Nominal host step stays 1 ms.
    const double previous_s = state().x[S];
    double p, old_i, d, new_i;
    leg_l_.getCurrentPIDErrors(&p, &old_i, &d);
    execute();
    leg_l_.getCurrentPIDErrors(&p, &new_i, &d);
    EXPECT_LT(new_i, old_i); // No spurious Normal reentry/PID reset.
    EXPECT_GT(state().x[S], previous_s);
    EXPECT_DOUBLE_EQ(feedback().reference[YAW], .7);
    EXPECT_EQ(controller_.getBalanceMode(), NORMAL);
    EXPECT_TRUE(feedback().active);
    EXPECT_NE(commands_[4], 0.);
  }
}

TEST_F(BipedalObservationTest, NormalRetainsObservationAndResumesPositionFeedbackAfterMotion)
{
  velocities_[4] = velocities_[5] = 2.;
  state().x[S] = 1.;
  state().base_position_world << 2., -3.;
  observe(10.);
  execute();
  ASSERT_TRUE(feedback().active);
  EXPECT_NEAR(state().x[S], 1.00016, 1e-12);
  EXPECT_TRUE(feedback().base_position_reference.isApprox(state().base_position_world, 1e-12));
  const Eigen::Vector2d initial_reference = feedback().base_position_reference;
  const double geometry_error = state().x[S] - feedback().reference[S];
  observe(10.001023);
  execute();
  EXPECT_NEAR(state().x[S], 1.00032, 1e-12);
  EXPECT_TRUE(feedback().base_position_reference.isApprox(initial_reference, 1e-12));
  EXPECT_NEAR(state().base_position_world.x(), 2.00032, 1e-12);
  velocityCommand(.2);
  observe(10.002);
  execute();
  EXPECT_NEAR(state().x[S], 1.00048, 1e-12);
  EXPECT_TRUE(feedback().base_position_reference.isApprox(state().base_position_world, 1e-12));
  EXPECT_DOUBLE_EQ(feedback().reference[S], state().x[S]);
  EXPECT_DOUBLE_EQ(feedback().reference[V], .2);
  const Eigen::Vector2d released = feedback().base_position_reference;
  velocityCommand(0.);
  observe(10.003);
  execute();
  EXPECT_NEAR(state().x[S], 1.00064, 1e-12);
  EXPECT_TRUE(feedback().base_position_reference.isApprox(released, 1e-12));
  EXPECT_DOUBLE_EQ(feedback().reference[V], 0.);
  EXPECT_NEAR(state().x[S] - feedback().reference[S], geometry_error + .00016, 1e-12);
  observe(10.004);
  execute();
  EXPECT_NEAR(state().x[S], 1.0008, 1e-12);
  EXPECT_TRUE(feedback().base_position_reference.isApprox(released, 1e-12));
  EXPECT_NEAR(state().x[S] - feedback().reference[S], geometry_error + .00032, 1e-12);
}

TEST_F(BipedalObservationTest, LengthCommandsReachTrimAndSupportPidInTheSameCycle)
{
  // Zero leg mass isolates a known length-dependent trim: theta = -offset(length).
  for (auto& leg : config().model.legs)
  {
    leg.mass = 0.;
    leg.lb[0] = leg.lw[0] = .2;
    leg.offset[0] = .02;
    leg.offset[1] = .03;
  }
  double time = 10.;
  const double commands[][2] = { { .15, .001 }, { .24, .01 }, { .12, .0005 }, { .24, .002 } };
  for (const auto& command : commands)
  {
    const double length = command[0], dt = command[1];
    legCommand(length);
    time += dt;
    observe(time, dt);
    execute();
    ASSERT_TRUE(feedback().active);
    const double angle = -(.02 + .03 * (2. * (length - .06) / (.40 - .06) - 1.));
    EXPECT_NEAR(feedback().reference[THETA_L], angle, 1e-12);
    EXPECT_NEAR(feedback().reference[THETA_R], angle, 1e-12);
    EXPECT_DOUBLE_EQ(feedback().reference[DTHETA_L], 0.);
    EXPECT_DOUBLE_EQ(feedback().reference[DTHETA_R], 0.);
    EXPECT_DOUBLE_EQ(feedback().reference[BODY_PITCH], 0.);
    EXPECT_DOUBLE_EQ(feedback().reference[BODY_RATE], 0.);
    EXPECT_DOUBLE_EQ(feedback().reference[V], 0.);
    for (auto* pid : { &leg_l_, &leg_r_ })
    {
      double p, i, d;
      pid->getCurrentPIDErrors(&p, &i, &d);
      EXPECT_NEAR(p, length - state().length.mean(), 1e-12);
      EXPECT_NEAR(d, -state().dlength.mean(), 1e-12);
    }
  }
}

TEST_F(BipedalObservationTest, StoppedReferenceRemainsFixedAndAcceptsNewCommandsImmediately)
{
  observe(10.);
  state().yaw = .7;
  state().x[YAW] = .7;
  state().dt = .5;
  state().x_vel = -.005;
  state().x[V] = .2;
  state().x[S] = 4.;
  double velocity_reference = .2;
  const double requested_length = state().length.mean();
  auto& task = feedback();
  auto update = [&] {
    velocityCommand(velocity_reference);
    updateReference(velocity_reference, 0., requested_length);
  };
  update();
  velocity_reference = 0.;
  update();
  const Eigen::Vector2d original = task.base_position_reference;
  const Eigen::Vector2d forward(std::cos(state().yaw), std::sin(state().yaw));
  for (double speed : { -.005, .005, 0. })
  {
    state().x_vel = speed;
    for (int i = 0; i < 10; ++i)
    {
      state().base_position_world += forward * speed * state().dt;
      update();
      EXPECT_TRUE(task.base_position_reference.isApprox(original, 1e-12));
      EXPECT_DOUBLE_EQ(task.reference[V], 0.);
      EXPECT_DOUBLE_EQ(state().x[S], 4.);
    }
  }
  velocity_reference = -.2;
  update();
  EXPECT_TRUE(task.base_position_reference.isApprox(state().base_position_world, 1e-12));
  EXPECT_DOUBLE_EQ(task.reference[S], state().x[S]);
  EXPECT_DOUBLE_EQ(task.reference[V], -.2);
}

TEST_F(BipedalObservationTest, RawReleasesPositionAndFollowResumesWithoutCapture)
{
  baseMode(rm_msgs::ChassisCmd::FOLLOW);
  observe(10.);
  legCommand(state().length.mean());
  execute();
  const double geometry_error = state().x[S] - feedback().reference[S];
  state().base_position_world.x() += 1.25;
  state().x[S] = 9.;
  observe(10.001);
  execute();
  EXPECT_NEAR(state().x[S] - feedback().reference[S], geometry_error + 1.25, 1e-12);
  baseMode(rm_msgs::ChassisCmd::RAW);
  for (int i = 0; i < 100; ++i)
  {
    state().base_position_world.x() += .01;
    observe(10.01 + i * .01, .01);
    execute();
    EXPECT_DOUBLE_EQ(feedback().reference[S], state().x[S]);
    EXPECT_DOUBLE_EQ(state().x[S], 9.);
    EXPECT_TRUE(feedback().base_position_reference.isApprox(state().base_position_world, 1e-12));
  }
  const Eigen::Vector2d released = feedback().base_position_reference;
  baseMode(rm_msgs::ChassisCmd::FOLLOW);
  state().base_position_world.x() += .02;
  observe(11.01);
  execute();
  EXPECT_TRUE(feedback().base_position_reference.isApprox(released, 1e-12));
  EXPECT_NEAR(state().x[S] - feedback().reference[S], geometry_error + .02, 1e-12);
  state().base_position_world.x() += .04;
  observe(11.02);
  execute();
  EXPECT_TRUE(feedback().base_position_reference.isApprox(released, 1e-12));
  EXPECT_NEAR(state().x[S] - feedback().reference[S], geometry_error + .06, 1e-12);
}

TEST_F(BipedalObservationTest, PositionHoldUsesOriginalSymmetricSpeedAndCommandThresholds)
{
  observe(10.);
  state().x[S] = 4.;
  const double length = state().length.mean();
  struct Sample
  {
    int mode;
    double speed, command;
    bool hold;
  };
  const Sample samples[] = {
    { rm_msgs::ChassisCmd::FOLLOW, .5, .01, true },    { rm_msgs::ChassisCmd::FOLLOW, -.5, -.01, true },
    { rm_msgs::ChassisCmd::FOLLOW, .5001, 0., false }, { rm_msgs::ChassisCmd::FOLLOW, -.5001, 0., false },
    { rm_msgs::ChassisCmd::FOLLOW, .2, .0101, false }, { rm_msgs::ChassisCmd::FOLLOW, -.2, -.0101, false },
    { rm_msgs::ChassisCmd::FOLLOW, 0., .2, false },    { rm_msgs::ChassisCmd::FOLLOW, 0., -.2, false },
    { rm_msgs::ChassisCmd::RAW, 0., 0., false },       { rm_msgs::ChassisCmd::RAW, -.2, -.01, false }
  };
  for (const auto& sample : samples)
  {
    SCOPED_TRACE(::testing::Message() << sample.mode << ' ' << sample.speed << ' ' << sample.command);
    feedback().reference_valid = false;
    baseMode(rm_msgs::ChassisCmd::FOLLOW);
    velocityCommand(0.);
    state().x[V] = 0.;
    updateReference(0., 0., length);
    const double geometry_error = state().x[S] - feedback().reference[S];
    state().base_position_world.x() += .04;
    baseMode(sample.mode);
    state().x[V] = sample.speed;
    velocityCommand(sample.command);
    updateReference(sample.command, 0., length);
    EXPECT_NEAR(state().x[S] - feedback().reference[S], sample.hold ? geometry_error + .04 : 0., 1e-12);
    EXPECT_DOUBLE_EQ(feedback().reference[V], sample.command);
    EXPECT_DOUBLE_EQ(state().x[S], 4.);
  }
}

TEST_F(BipedalObservationTest, CoastingUsesLastReleasedReferenceWhenSlowingInEitherDirection)
{
  observe(10.);
  baseMode(rm_msgs::ChassisCmd::FOLLOW);
  velocityCommand(0.);
  const double length = state().length.mean();
  for (double direction : { -1., 1. })
  {
    SCOPED_TRACE(direction);
    feedback().reference_valid = false;
    state().x[V] = 0.;
    updateReference(0., 0., length);
    const double geometry_error = state().x[S] - feedback().reference[S];
    state().base_position_world.x() += direction;
    state().x[V] = direction * .8;
    updateReference(0., 0., length);
    EXPECT_DOUBLE_EQ(feedback().reference[S], state().x[S]);
    const Eigen::Vector2d released = feedback().base_position_reference;
    state().base_position_world.x() += direction * .1;
    state().x[V] = direction * .49;
    updateReference(0., 0., length);
    EXPECT_TRUE(feedback().base_position_reference.isApprox(released, 1e-12));
    EXPECT_NEAR(state().x[S] - feedback().reference[S], geometry_error + direction * .1, 1e-12);
    state().base_position_world.x() += direction * .02;
    updateReference(0., 0., length);
    EXPECT_TRUE(feedback().base_position_reference.isApprox(released, 1e-12));
    EXPECT_NEAR(state().x[S] - feedback().reference[S], geometry_error + direction * .12, 1e-12);
  }
}

TEST_F(BipedalObservationTest, PositionReferenceKeepsMeasuredAndTargetGeometrySeparate)
{
  observe(10.);
  baseMode(rm_msgs::ChassisCmd::FOLLOW);
  velocityCommand(0.);
  config().hip_midpoint_base << .04, .025, .06;
  // Zero leg mass makes the trim angles exactly the negative geometric offsets.
  for (auto& leg : config().model.legs)
  {
    leg.mass = 0.;
    leg.lb[0] = leg.lw[0] = .2;
  }
  config().model.legs[LEFT].offset[0] = std::asin(.6);
  config().model.legs[RIGHT].offset[0] = -std::asin(.8);
  state().yaw = .7;
  state().pitch = .25;
  state().roll = .3;
  state().x[YAW] = state().yaw;
  state().x[BODY_PITCH] = state().pitch;
  state().x[S] = 3.;
  state().x[V] = 0.;
  state().base_position_world << 1.2, -.4;
  state().length << .25, .15;
  // Two 3-4-5 triangles give wheel offsets (-.15, 0, -.20) and (.12, 0, -.09).
  state().x[THETA_L] = state().pitch + std::atan2(3., 4.);
  state().x[THETA_R] = state().pitch + std::atan2(-4., 3.);
  const Eigen::Vector3d measured_midpoint(.025, .025, -.085);
  const double measured_offset = (Eigen::AngleAxisd(state().pitch, Eigen::Vector3d::UnitY()) *
                                  Eigen::AngleAxisd(state().roll, Eigen::Vector3d::UnitX()) * measured_midpoint)
                                     .x();
  const Eigen::Vector2d anchor = state().base_position_world;
  for (double requested_length : { .18, .30 })
  {
    updateReference(0., 0., requested_length);
    // Target sine values are -.6 and .8, with zero reference body pitch/roll.
    const double target_offset = .04 - .1 * requested_length;
    EXPECT_NEAR(state().x[S] - feedback().reference[S], measured_offset - target_offset, 1e-12);
    EXPECT_TRUE(feedback().base_position_reference.isApprox(anchor, 1e-12));
    EXPECT_DOUBLE_EQ(state().x[S], 3.);
  }
  const Eigen::Vector2d displacement(.03, -.02);
  state().base_position_world += displacement;
  updateReference(0., 0., .30);
  const Eigen::Vector2d forward(std::cos(state().yaw), std::sin(state().yaw));
  EXPECT_NEAR(state().x[S] - feedback().reference[S], forward.dot(displacement) + measured_offset - .01, 1e-12);
}

TEST_F(BipedalObservationTest, MotionAndRawRemovePositionTorqueIncludingWheelOffset)
{
  observe(10.);
  config().coeffs.setZero();
  // Zero leg mass and swing feedforward give zero trim and a known wheel offset.
  for (auto& leg : config().model.legs)
    leg.mass = 0.;
  config().uff << .1, -.2, 0., 0.;
  for (int input = 0; input < 4; ++input)
  {
    config().coeffs(0, input + 4 * S) = input + 1.;
    config().coeffs(0, input + 4 * V) = 2. * (input + 1.);
  }
  state().x[S] = 9.;
  state().length << .12, .18;
  state().x[THETA_L] = .2;
  state().x[THETA_R] = -.1;
  const double geometry_error = -.5 * (.12 * std::sin(.2) - .18 * std::sin(.1));
  ASSERT_GT(std::abs(geometry_error), .001);
  for (int mode : { rm_msgs::ChassisCmd::FOLLOW, rm_msgs::ChassisCmd::RAW })
  {
    baseMode(rm_msgs::ChassisCmd::FOLLOW);
    velocityCommand(0.);
    state().x[V] = 0.;
    feedback().reference_valid = false;
    computeFeedback(0., 0., .15);
    EXPECT_NEAR(state().x[S] - feedback().reference[S], geometry_error, 1e-12);
    state().base_position_world.x() += 1.;
    baseMode(mode);
    const double command = mode == rm_msgs::ChassisCmd::RAW ? 0. : .2;
    velocityCommand(command);
    state().x[V] = .1;
    computeFeedback(command, 0., .15);
    EXPECT_DOUBLE_EQ(feedback().reference[S], state().x[S]);
    for (int input = 0; input < 4; ++input)
      EXPECT_NEAR(feedback().output[input], config().uff[input] - 2. * (input + 1.) * (.1 - command), 1e-12);
  }
}

TEST_F(BipedalObservationTest, VelocityReferenceDoesNotRotateWithYawTarget)
{
  observe(10.);
  state().yaw = .7;
  state().x[YAW] = 2. * M_PI + state().yaw;
  state().dt = .001;
  updateReference(0., 0., .15);
  for (int mode : { rm_msgs::ChassisCmd::FOLLOW, rm_msgs::ChassisCmd::RAW })
  {
    baseMode(mode);
    for (double phase : { -M_PI, -.8, 0., .8, M_PI })
      for (double command : { -1., 1. })
      {
        SCOPED_TRACE(::testing::Message() << mode << ' ' << phase << ' ' << command);
        velocityCommand(command);
        const double yaw_reference = state().x[YAW] + phase;
        feedback().reference[YAW] = yaw_reference;
        updateReference(command, 10., .15);
        EXPECT_DOUBLE_EQ(feedback().reference[V], command);
        EXPECT_NEAR(feedback().reference[YAW], yaw_reference + .01, 1e-12);
        EXPECT_DOUBLE_EQ(feedback().reference[YAW_RATE], 10.);
      }
  }
}

TEST_F(BipedalObservationTest, PositionIntegralContinuesDuringMotionAndRaw)
{
  struct Sample
  {
    int mode;
    double speed, command, position;
  };
  const Sample samples[] = {
      {rm_msgs::ChassisCmd::FOLLOW, .5, .01, 1.0005},
      {rm_msgs::ChassisCmd::FOLLOW, -.5, -.01, .9995},
      {rm_msgs::ChassisCmd::FOLLOW, .5001, 0., 1.0005001},
      {rm_msgs::ChassisCmd::FOLLOW, -.5001, 0., .9994999},
      {rm_msgs::ChassisCmd::FOLLOW, .2, .0101, 1.0002},
      {rm_msgs::ChassisCmd::FOLLOW, -.2, -.0101, .9998},
      {rm_msgs::ChassisCmd::RAW, .2, 0., 1.0002}};
  for (const auto& sample : samples)
  {
    baseMode(sample.mode);
    velocityCommand(sample.command);
    state().x[S] = 1.;
    state().x[V] = sample.speed;
    // Integration consumes the already observed base-point velocity independently
    // of the wheel-midpoint coordinate and does not overwrite its projection.
    state().base_position_world << 2., -3.;
    state().base_velocity_world << sample.speed + .1, .3, 0.;
    state().x_vel = sample.speed + .1;
    state().dt = .001;
    integrate();
    EXPECT_NEAR(state().x[S], sample.position, 1e-12);
    EXPECT_DOUBLE_EQ(state().x[V], sample.speed);
    EXPECT_DOUBLE_EQ(state().x_vel, sample.speed + .1);
    EXPECT_NEAR(state().base_position_world.x(), 2. + (sample.speed + .1) * .001, 1e-12);
    EXPECT_NEAR(state().base_position_world.y(), -2.9997, 1e-12);
  }
}

TEST_F(BipedalObservationTest, SuppliedStepControlsIntegralNotRosLabels)
{
  velocities_[4] = velocities_[5] = 2.;
  observe(10.);
  integrate();
  double expected = .00016, t = 10.;
  EXPECT_NEAR(state().x[S], expected, 1e-12); // The first sample contributes its supplied dt.
  for (double dt : {.001, .001023, .000977})
  {
    t += .001; // A host may instead supply actual positive intervals.
    observe(t, dt);
    integrate();
    expected += .16 * dt;
    EXPECT_NEAR(state().x[S], expected, 1e-12);
  }
}

TEST_F(BipedalObservationTest, OdometryReportsBasePointVelocityInBaseAxes)
{
  missingTfCycle(); // Select the real Normal mode for the odometry publication path.
  state().yaw = M_PI / 2.;
  for (int i = 0; i < 4; ++i)
    velocities_[i] = .2;
  observe(10.001);
  double expected_forward = state().x[V], expected_vertical = 0.;
  for (int side = 0; side < 2; ++side)
  {
    const double angle = state().x[THETA_L + 2 * side];
    const double rate = state().x[DTHETA_L + 2 * side];
    expected_forward += .5 * (state().dlength[side] * std::sin(angle) +
                               state().length[side] * std::cos(angle) * rate);
    expected_vertical += .5 * (state().dlength[side] * std::cos(angle) -
                                state().length[side] * std::sin(angle) * rate);
  }
  ASSERT_GT(std::abs(expected_forward - state().x[V]), .001);
  EXPECT_NEAR(state().base_velocity_world.x(), 0., 1e-12);
  EXPECT_NEAR(state().base_velocity_world.y(), expected_forward, 1e-12);
  const auto twist = odometry();
  EXPECT_NEAR(twist.linear.x, expected_forward, 1e-12);
  EXPECT_NEAR(twist.linear.y, 0., 1e-12);
  EXPECT_NEAR(twist.linear.z, expected_vertical, 1e-12);
  EXPECT_DOUBLE_EQ(twist.angular.z, state().angular_vel.z);
}

TEST_F(BipedalObservationTest, JitterDoesNotReseedVelocityFilter)
{
  observe(10.);
  ground();
  velocities_[4] = velocities_[5] = 10.;
  observe(10.001023);
  ground();
  EXPECT_GT(state().x[V], 0.);
  EXPECT_LT(state().x[V], .8); // Reseeding would return the raw .8 m/s.
}

TEST_F(BipedalObservationTest, FilteredWheelAndBaseVelocitiesShareInstantaneousGeometry)
{
  // Differentiate prescribed wheel-point positions independently of the production
  // velocity mapping, including 31 Hz leg motion and changing body pitch/roll.
  const double frequency = 2. * M_PI * 31.;
  state().yaw = .7;
  const Eigen::Vector3d forward(std::cos(state().yaw), std::sin(state().yaw), 0.);
  double max_velocity_error = 0., max_world_error = 0.;
  for (double body_motion : { 0., 1. })
  {
    auto wheel_point_world = [&](double time) -> Eigen::Vector3d {
      const double roll = body_motion * .1 * std::sin(2. * M_PI * 7. * time);
      const double pitch = body_motion * .15 * std::sin(2. * M_PI * 5. * time);
      const Eigen::Matrix3d rotation = (Eigen::AngleAxisd(state().yaw, Eigen::Vector3d::UnitZ()) *
                                       Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                                       Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
      const double angle = .1 + .005 * std::sin(frequency * time);
      return rotation * Eigen::Vector3d(-.15 * std::sin(angle), 0., -.15 * std::cos(angle));
    };
    for (int sample = 0; sample < 500; ++sample)
    {
      const double time = sample * .001;
      state().roll = body_motion * .1 * std::sin(2. * M_PI * 7. * time);
      state().pitch = body_motion * .15 * std::sin(2. * M_PI * 5. * time);
      const double pitch_rate = body_motion * .15 * 2. * M_PI * 5. * std::cos(2. * M_PI * 5. * time);
      state().angular_vel.x = body_motion * .1 * 2. * M_PI * 7. * std::cos(2. * M_PI * 7. * time);
      state().angular_vel.y = pitch_rate * std::cos(state().roll);
      state().angular_vel.z = -pitch_rate * std::sin(state().roll);
      const double angle = .1 + .005 * std::sin(frequency * time);
      const double rate = .005 * frequency * std::cos(frequency * time);
      for (const auto side : { LEFT, RIGHT })
        setLegMotion(side, .15, angle, 0., rate);
      observe(10. + time);
      ground();
      const double epsilon = 1e-6;
      const Eigen::Vector3d point_velocity =
          (wheel_point_world(time + epsilon) - wheel_point_world(time - epsilon)) / (2. * epsilon);
      const double base_velocity = state().x[V] - forward.dot(point_velocity);
      max_velocity_error = std::max(max_velocity_error, std::abs(base_velocity - state().x_vel));
      max_world_error = std::max(max_world_error, std::abs(forward.dot(state().base_velocity_world) - state().x_vel));
    }
  }
  EXPECT_LT(max_velocity_error, 1e-7);
  EXPECT_LT(max_world_error, 1e-12);
}

TEST_F(BipedalObservationTest, RepeatedAndBackwardLabelsDoNotInterruptIntegration)
{
  velocities_[4] = velocities_[5] = 2.;
  state().yaw = 3.13;
  observe(10.);
  execute();
  feedback().reference[YAW] = .7;
  for (double t : {10., 9.})
  {
    const double previous_s = state().x[S];
    state().yaw = -3.13;
    observe(t);
    execute();
    EXPECT_NEAR(state().x[S], previous_s + state().x[V] * .001, 1e-12);
    EXPECT_NEAR(state().x[YAW], 2 * M_PI - 3.13, 1e-12);
    EXPECT_DOUBLE_EQ(feedback().reference[YAW], .7);
    EXPECT_TRUE(feedback().active);
    EXPECT_EQ(controller_.getBalanceMode(), NORMAL);
  }
}

TEST_F(BipedalObservationTest, RepeatedAndBackwardLabelsDoNotReseedVelocityFilter)
{
  observe(10.);
  ground();
  velocities_[4] = velocities_[5] = 10.;
  for (double t : {10., 9.})
  {
    observe(t);
    ground();
    EXPECT_GT(state().x[V], 0.);
    EXPECT_LT(state().x[V], .8); // A reseed would immediately use the raw speed.
  }
}

TEST_F(BipedalObservationTest, ForwardRosJumpIsNotIntegratedAsElapsedTime)
{
  velocities_[4] = velocities_[5] = 2.;
  observe(10.);
  integrate();
  observe(1000.);
  integrate();
  EXPECT_NEAR(state().x[S], .00032, 1e-12);
}

TEST_F(BipedalObservationTest, MissingTransformStillIntegratesTheCurrentCycle)
{
  velocities_[4] = velocities_[5] = 2.;
  observe(10.);
  missingTfCycle(); // Enter Normal through the real mode manager before accumulating S.
  observe(10.001);
  integrate();
  const double saved_s = state().x[S];
  missingTfCycle(); // The outer cycle continues through state calculation and Normal.
  EXPECT_NEAR(state().x[S], saved_s + .00016, 1e-12);
  observe(30.);
  integrate();
  EXPECT_NEAR(state().x[S], saved_s + .00032, 1e-12);
}

TEST_F(BipedalObservationTest, MissingTransformDoesNotReseedVelocityFilter)
{
  observe(10.);
  ground();
  velocities_[4] = velocities_[5] = 10.;
  observe(10.001);
  ground();
  missingTfCycle();
  observe(30.);
  ground();
  EXPECT_GT(state().x[V], 0.);
  EXPECT_LT(state().x[V], .8);
}

TEST_F(BipedalObservationTest, NormalPostureExitsClearPositionIntegral)
{
  velocities_[4] = velocities_[5] = 2.;
  for (const auto& exit : {std::make_pair(.9, SIT_DOWN), std::make_pair(.5, PROTECT)})
  {
    state().roll = exit.first;
    state().x[S] = .1;
    observe(10.);
    execute();
    EXPECT_EQ(controller_.getBalanceMode(), exit.second);
    EXPECT_DOUBLE_EQ(state().x[S], 0.);
    EXPECT_NEAR(state().x_vel, .16, 1e-12);
  }
}

TEST_F(BipedalObservationTest, JumpIntegratesKinematicVelocityOnce)
{
  velocities_[4] = velocities_[5] = 2.;
  jump();
  observe(10.);
  execute();
  EXPECT_FALSE(feedback().active);
  EXPECT_NEAR(state().x[S], .00016, 1e-12);
}

TEST_F(BipedalObservationTest, ObservationDoesNotRejectNonfiniteWheelFeedback)
{
  velocities_[4] = std::numeric_limits<double>::quiet_NaN();
  observe(10.);
  EXPECT_TRUE(std::isnan(state().x[V]));
}

TEST_F(BipedalObservationTest, MissingImuTransformContinuesNormalAndOverwritesTemporaryZeroCommands)
{
  velocities_[4] = velocities_[5] = 2.;
  for (double &command : commands_)
    command = 12.;
  missingTfCycle();
  EXPECT_TRUE(feedback().active);
  EXPECT_EQ(controller_.getBalanceMode(), NORMAL);
  EXPECT_NE(commands_[0], 0.);
  EXPECT_NEAR(commands_[4], feedback().reference[V] - .16, 1e-12);
  EXPECT_NEAR(state().x[S], .00016, 1e-12);
  missingTfCycle();
  EXPECT_TRUE(feedback().active);
  EXPECT_NEAR(state().x[S], .00032, 1e-12);
}

TEST_F(BipedalObservationTest, NonfiniteVelocityPropagatesWithoutFilterResetOrOutputZeroing)
{
  observe(10.);
  execute();
  ASSERT_TRUE(feedback().active);
  velocities_[4] = std::numeric_limits<double>::quiet_NaN();
  observe(10.001);
  execute();
  EXPECT_TRUE(feedback().active);
  EXPECT_TRUE(std::isnan(state().x[V]));
  EXPECT_TRUE(std::isnan(state().x[S])); // Continuous integration preserves the propagated nonfinite state.
  EXPECT_TRUE(std::isnan(commands_[4]));
  velocities_[4] = 0.;
  observe(10.002);
  execute();
  EXPECT_TRUE(feedback().active);
  EXPECT_TRUE(std::isnan(state().x[V])); // The KF no longer resets on a nonfinite sample.
  EXPECT_TRUE(std::isnan(commands_[4]));
}

TEST_F(BipedalObservationTest, SuppliedZeroAndNegativeStepAreNotRejected)
{
  velocities_[4] = velocities_[5] = 2.;
  observe(10.);
  integrate();
  observe(10.001, 0.);
  integrate();
  EXPECT_NEAR(state().x[S], .00016, 1e-12);
  observe(10.002, -.001);
  integrate();
  EXPECT_NEAR(state().x[S], 0., 1e-12);
}

TEST_F(BipedalObservationTest, GenuinePostureAndOverturnStillRouteToActions)
{
  state().pitch = 1.3;
  observe(10.); // Euler observation has no 1.2 rad admission threshold.
  EXPECT_DOUBLE_EQ(state().x[BODY_PITCH], 1.3);
  execute();
  EXPECT_EQ(controller_.getBalanceMode(), SIT_DOWN); // Original Normal posture action.
  overturn();
  execute();
  EXPECT_EQ(controller_.getBalanceMode(), RECOVER);
}

TEST_F(BipedalObservationTest, EquivalentLegEvaluationExtrapolatesWithoutDomainRejection)
{
  config().domain << .1, .2, .1, .2;
  config().model.geometry_domain << .1, .2;
  config().coeffs(1, 4 * V) = 2.;
  Gain10 gain;
  Input4 uff;
  State10 equilibrium;
  const Eigen::Vector2d inside(.15, .17), outside(.21, .24);
  evaluate(config(), inside, gain, uff, &equilibrium);
  EXPECT_NEAR((equilibrium - staticEquilibrium(config().model, inside, uff)).norm(), 0., 1e-12);
  EXPECT_NO_THROW(evaluate(config(), outside, gain, uff, &equilibrium));
  EXPECT_NEAR(gain(0, V), 3.4, 1e-12); // 1 + 2*x, with normalized x = 1.2 (unclamped).
  EXPECT_TRUE(equilibrium.allFinite());
  EXPECT_NEAR((equilibrium - staticEquilibrium(config().model, outside, uff)).norm(), 0., 1e-12);
  legCommand(.45); // Both the commanded length and measured VMC length exceed this domain.
  observe(10.);
  EXPECT_GT(state().length.minCoeff(), .2);
  execute();
  EXPECT_TRUE(feedback().active);
  EXPECT_EQ(controller_.getBalanceMode(), NORMAL);
}

TEST_F(BipedalObservationTest, RuntimeEquilibriumDoesNotClampInvalidTriangle)
{
  Gain10 gain;
  Input4 uff;
  State10 equilibrium;
  // The fixture's lb + lw = .3 m is shorter than the supplied .4 m chord.
  EXPECT_NO_THROW(evaluate(config(), Eigen::Vector2d(.4, .4), gain, uff, &equilibrium));
  EXPECT_TRUE(std::isnan(equilibrium[THETA_L]));
  EXPECT_TRUE(std::isnan(equilibrium[THETA_R]));
  // Non-RT model construction still rejects a trim that cannot be represented as real angles.
  EXPECT_THROW(staticEquilibrium(config().model, Eigen::Vector2d(.4, .4), uff), std::invalid_argument);
}

TEST_F(BipedalObservationTest, GainChangesAreConsumedByTheNextCycleWithoutRestart)
{
  restart();
  const auto changed_coeffs = (2. * config().coeffs).eval();
  const State10 changed_q = State10::Constant(3.);
  const Input4 changed_r = Input4::Constant(2.);
  stageGain(changed_coeffs, changed_q, changed_r);
  missingTfCycle(); // A TF failure also continues to consume the new gain data.
  EXPECT_TRUE(config().coeffs.isApprox(changed_coeffs));
  EXPECT_TRUE(config().q.isApprox(changed_q));
  EXPECT_TRUE(config().r.isApprox(changed_r));
  const auto next_coeffs = (3. * changed_coeffs).eval();
  stageGain(next_coeffs, changed_q, changed_r);
  missingTfCycle();
  EXPECT_TRUE(config().coeffs.isApprox(next_coeffs));
}

TEST(BipedalDesignTest, CareAcceptsZeroStateWeightWithAnObservablePositiveSemidefiniteQ)
{
  LinearModel model;
  for (int i = 0; i < 10; ++i)
    model.A(i, i) = -1. - .1 * i;
  model.A(0, 9) = .25; // The unweighted state remains observable through a weighted state.
  model.B.topRows<4>().setIdentity();
  State10 q = State10::Ones();
  q[9] = 0.;
  const Input4 r = Input4::Ones();
  DesignReport report;
  Gain10 gain;
  ASSERT_NO_THROW(gain = solveCare(model, q, r, report));
  EXPECT_TRUE(gain.allFinite());
  EXPECT_GT(gain.norm(), 0.);
  EXPECT_LT(report.max_real, 0.);
  q[9] = -1.;
  EXPECT_THROW(solveCare(model, q, r, report), std::invalid_argument);
  q[9] = 0.;
  Input4 invalid_r = r;
  invalid_r[0] = 0.;
  EXPECT_THROW(solveCare(model, q, invalid_r, report), std::invalid_argument);
}

TEST(BipedalDesignTest, StableUnweightedSystemHasZeroCostAndZeroGain)
{
  LinearModel model;
  for (int i = 0; i < 10; ++i)
    model.A(i, i) = -1. - .1 * i;
  model.B.topRows<4>().setIdentity();
  DesignReport report;
  Gain10 gain;
  // A is already stable and Q=0: the exact optimum is P=0, K=0.
  ASSERT_NO_THROW(gain = solveCare(model, State10::Zero(), Input4::Ones(), report));
  EXPECT_LT(gain.norm(), 1e-12);
  EXPECT_LT(report.care_residual, 1e-12);
  EXPECT_NEAR(report.max_real, -1., 1e-12);
}

TEST(BipedalDesignTest, StableUnweightedSlowModeDoesNotNeedAnExtraPoleMargin)
{
  LinearModel model;
  model.A = -Eigen::Matrix<double, 10, 10>::Identity();
  model.A(9, 9) = -1e-9;
  model.B.topRows<4>().setIdentity();
  State10 q = State10::Ones();
  q[9] = 0.;
  DesignReport report;
  Gain10 gain;
  ASSERT_NO_THROW(gain = solveCare(model, q, Input4::Ones(), report));
  Gain10 expected = Gain10::Zero();
  expected.leftCols<4>() = (std::sqrt(2.) - 1.) * Eigen::Matrix4d::Identity();
  EXPECT_LT((gain - expected).norm(), 1e-12);
  EXPECT_NEAR(report.max_real, -1e-9, 1e-15);
}

TEST(BipedalDesignTest, UncontrollableUnstableModeStillHasNoStabilizingSolution)
{
  LinearModel model;
  model.A = -Eigen::Matrix<double, 10, 10>::Identity();
  model.A(9, 9) = 1.;
  model.B.topRows<4>().setIdentity();
  DesignReport report;
  EXPECT_THROW(solveCare(model, State10::Ones(), Input4::Ones(), report), std::runtime_error);
}

TEST_F(BipedalObservationTest, NormalDoesNotRejectNonfiniteFeedbackOutput)
{
  config().coeffs(0, 4 * V) = std::numeric_limits<double>::quiet_NaN();
  observe(10.);
  execute();
  EXPECT_TRUE(feedback().active);
  EXPECT_TRUE(std::isnan(feedback().output[0]));
  EXPECT_TRUE(std::isnan(commands_[4]));
}

TEST_F(BipedalObservationTest, RollReentryHasProportionalForceWithoutFictitiousDerivative)
{
  state().roll = .06838551517;
  for (int entry = 0; entry < 3; ++entry)
  {
    reenter();
    observe(10. + .001 * entry);
    execute();
    ASSERT_TRUE(feedback().active);
    EXPECT_NEAR(roll_.getCurrentCmd(), -102.578272755, 1e-9);
    EXPECT_DOUBLE_EQ(rollDerivative(), 0.);
  }
}

TEST_F(BipedalObservationTest, RealRollMotionKeepsDampingOnGroundAndJumpEntry)
{
  state().roll = .06838551517;
  state().angular_vel.x = .2;
  observe(10.);
  execute();
  EXPECT_NEAR(roll_.getCurrentCmd(), -102.578272755 - 7., 1e-9);
  EXPECT_NEAR(rollDerivative(), -.2, 1e-12);
  reenter();
  jump();
  observe(10.001);
  execute();
  EXPECT_NEAR(roll_.getCurrentCmd(), -102.578272755 - 7., 1e-9);
  EXPECT_NEAR(rollDerivative(), -.2, 1e-12);
}

TEST_F(BipedalObservationTest, ProtectToNormalResetsLegIntegralWithoutRollKick)
{
  state().roll = .06838551517;
  observe(10.);
  execute();
  control_toolbox::Pid wheel_l, wheel_r, theta_diff, yaw;
  Protect protect(&controller_, {&leg_l_, &leg_r_}, {&theta_l_, &theta_r_},
                  {&wheel_l, &wheel_r}, &theta_diff, &yaw);
  controller_.setMode(PROTECT);
  reenter();
  observe(10.001);
  applyCommands(protect.execute(ros::Time(10.001), ros::Duration(.001)));
  ASSERT_EQ(controller_.getBalanceMode(), NORMAL);
  ASSERT_FALSE(controller_.getStateChange());
  // Deliberately leave a prior mechanical-task integral; Normal must reset it.
  leg_l_.computeCommand(-.1, 0., ros::Duration(.2));
  observe(10.002);
  execute();
  EXPECT_TRUE(feedback().active);
  EXPECT_NEAR(roll_.getCurrentCmd(), -102.578272755, 1e-9);
  EXPECT_DOUBLE_EQ(rollDerivative(), 0.);
  double p, i, d;
  leg_l_.getCurrentPIDErrors(&p, &i, &d);
  EXPECT_NEAR(i, p * .001, 1e-12); // Only this Normal cycle's integral remains.
  EXPECT_NEAR(d, -state().dlength.mean(), 1e-12);
  EXPECT_NEAR(feedback().axial_force[0] - feedback().axial_force[1],
              2. * roll_.getCurrentCmd() / std::cos(state().roll), 1e-9);
  controller_.stopping(ros::Time(10.003));
  EXPECT_FALSE(feedback().active);
  for (double command : commands_)
    EXPECT_DOUBLE_EQ(command, 0.);
}

TEST_F(BipedalObservationTest, StartupDoesNotRequireNewCommandTimestamps)
{
  velocities_[4] = velocities_[5] = 2.;
  cycleWithPreStartCommand();
  EXPECT_NEAR(state().x[S], .00016, 1e-12);
  EXPECT_EQ(controller_.getBaseState(), rm_msgs::ChassisCmd::RAW);
  EXPECT_EQ(controller_.getBalanceMode(), STAND_UP);
}

TEST_F(BipedalObservationTest, StopStartPreservesObservationPositionAndHeading)
{
  state().roll = .06838551517;
  observe(10.);
  execute();
  feedback().reference[YAW] = .7;
  state().x[S] = 1.;
  state().base_position_world << 2., -3.;
  state().x[YAW] = 2 * M_PI + .3;
  state().yaw = .3;
  controller_.stopping(ros::Time(10.001));
  restart();
  EXPECT_FALSE(feedback().reference_valid);
  EXPECT_DOUBLE_EQ(state().x[S], 1.);
  EXPECT_TRUE(state().base_position_world.isApprox(Eigen::Vector2d(2., -3.), 1e-12));
  EXPECT_DOUBLE_EQ(state().x[YAW], 2 * M_PI + .3);
  EXPECT_EQ(controller_.getBalanceMode(), SIT_DOWN);
  EXPECT_FALSE(controller_.getCompleteStand());
  for (double command : commands_)
    EXPECT_DOUBLE_EQ(command, 0.);
  // Exercise the later Normal entry separately; this is not a stand-up simulation.
  controller_.setMode(NORMAL);
  observe(20.001);
  execute();
  EXPECT_TRUE(feedback().reference_valid);
  EXPECT_DOUBLE_EQ(state().x[S], 1.);
  EXPECT_TRUE(feedback().base_position_reference.isApprox(Eigen::Vector2d(2., -3.), 1e-12));
  EXPECT_DOUBLE_EQ(feedback().reference[YAW], state().x[YAW]);
  EXPECT_NEAR(state().x[YAW], 2 * M_PI + .3, 1e-12);
  EXPECT_NEAR(roll_.getCurrentCmd(), -102.578272755, 1e-9);
  EXPECT_DOUBLE_EQ(rollDerivative(), 0.);
}

TEST_F(BipedalObservationTest, StopStartClearsPreviousEffectiveYawRamp)
{
  prepareYawLoop(10.);
  stopStartYawRamp(10.);
  controller_.setMode(NORMAL);
  controller_.setCompleteStand(true);
  receiveYawMode(rm_msgs::ChassisCmd::RAW);
  receiveYawVelocity(12.);
  EXPECT_NEAR(yawCycle(), .008, 1e-12);
}

TEST_F(BipedalObservationTest, RawEntryRampsFromPreviousEffectiveYawRate)
{
  const double cases[][4] = { { 0., 12., 8., .008 },
                              { .4, 12., 8., .408 },
                              { 0., 10., 15., .015 },
                              { 2., 10., 15., 2.015 },
                              { 2., -10., 15., 1.985 } };
  for (const auto& sample : cases)
  {
    SCOPED_TRACE(sample[0]);
    prepareYawLoop(sample[0], sample[2]);
    receiveYawMode(rm_msgs::ChassisCmd::RAW, 0., sample[2]);
    receiveYawVelocity(sample[1]);
    EXPECT_NEAR(yawCycle(sample[2] * .001), sample[3], 1e-10);
    EXPECT_DOUBLE_EQ(controller_.before_yaw_correction.z, sample[1]);
  }
}

TEST_F(BipedalObservationTest, RawEntryModeBeforeVelocityStaysContinuous)
{
  prepareYawLoop(.4);
  receiveYawMode(rm_msgs::ChassisCmd::RAW);
  EXPECT_NEAR(yawCycle(), .392, 1e-12);
  receiveYawVelocity(12.);
  EXPECT_NEAR(yawCycle(), .400, 1e-12);
}

TEST_F(BipedalObservationTest, RawEntryVelocityBeforeModeStaysContinuous)
{
  prepareYawLoop(.4);
  receiveYawVelocity(12.);
  EXPECT_NEAR(yawCycle(), .4, 1e-12);
  receiveYawMode(rm_msgs::ChassisCmd::RAW);
  EXPECT_NEAR(yawCycle(), .408, 1e-12);
}

TEST_F(BipedalObservationTest, RawEntryUsesConfiguredAccelerationAndPreservesTranslation)
{
  for (double acceleration : { 2., 8., 15. })
  {
    SCOPED_TRACE(acceleration);
    prepareYawLoop(0., acceleration);
    receiveYawMode(rm_msgs::ChassisCmd::RAW, 0., acceleration);
    receiveYawVelocity(12., .6, .2);
    EXPECT_NEAR(yawCycle(acceleration * .001), acceleration * .001, 1e-12);
    EXPECT_GT(controller_.getVelCmd().x, 0.);
    EXPECT_GT(controller_.getVelCmd().y, 0.);
  }
}

TEST_F(BipedalObservationTest, RawYawRampHasNoExtraLagAndReversesAtConfiguredRate)
{
  prepareYawLoop(0.);
  receiveYawMode(rm_msgs::ChassisCmd::RAW);
  for (int i = 1; i <= 1500; ++i)
  {
    receiveYawVelocity(12.);
    EXPECT_NEAR(yawCycle(), .008 * i, 1e-10);
    if (i > 1)
    {
      EXPECT_DOUBLE_EQ(controller_.before_yaw_correction.z, controller_.getVelCmd().z);
    }
  }
  for (int i = 1; i <= 3000; ++i)
  {
    receiveYawVelocity(-12.);
    EXPECT_NEAR(yawCycle(), 12. - .008 * i, 1e-10);
    EXPECT_DOUBLE_EQ(controller_.before_yaw_correction.z, controller_.getVelCmd().z);
  }
}

TEST_F(BipedalObservationTest, RawExitToFollowAndTwistStaysContinuous)
{
  for (double previous : { 12., -12. })
  {
    SCOPED_TRACE(previous);
    prepareYawLoop(previous);
    receiveYawMode(rm_msgs::ChassisCmd::RAW);
    receiveYawVelocity(previous);
    EXPECT_NEAR(yawCycle(), previous, 1e-10);
    receiveYawMode(rm_msgs::ChassisCmd::FOLLOW);
    receiveYawVelocity(0.);
    const double direction = previous > 0. ? -1. : 1.;
    EXPECT_NEAR(yawCycle(), previous + direction * .008, 1e-10);
    receiveYawMode(rm_msgs::ChassisCmd::TWIST);
    EXPECT_NEAR(yawCycle(), previous + direction * .016, 1e-10);
  }
}

TEST_F(BipedalObservationTest, RawEntryRecorded0841ReferencesStayContinuous)
{
  for (double previous : { -.7607487435622584, .40201967696289037, -.21149066308591113, .15717361607670913,
                           -.33631158314007936, -.46920953079241556 })
  {
    SCOPED_TRACE(previous);
    prepareYawLoop(previous);
    receiveYawMode(rm_msgs::ChassisCmd::RAW);
    receiveYawVelocity(12.);
    EXPECT_NEAR(yawCycle(), previous + .008, 1e-10);
  }
}

TEST_F(BipedalObservationTest, EulerRollRateMatchesRotatedBodyGyro)
{
  state().roll = .25;
  state().pitch = .3;
  state().yaw = -.6;
  const Eigen::Vector3d omega(.2, .3, -.4);
  state().angular_vel.x = omega.x();
  state().angular_vel.y = omega.y();
  state().angular_vel.z = omega.z();
  observe(10.);
  const Eigen::Matrix3d rotation = (Eigen::AngleAxisd(state().yaw, Eigen::Vector3d::UnitZ()) *
                                   Eigen::AngleAxisd(state().pitch, Eigen::Vector3d::UnitY()) *
                                   Eigen::AngleAxisd(state().roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
  const double dt = 1e-7;
  const Eigen::Matrix3d next = rotation * Eigen::AngleAxisd(omega.norm() * dt, omega.normalized()).toRotationMatrix();
  const double numerical = (std::atan2(next(2, 1), next(2, 2)) - state().roll) / dt;
  EXPECT_NEAR(state().roll_rate, numerical, 1e-7);
  EXPECT_GT(std::abs(state().roll_rate - omega.x()), .05);
}

TEST_F(BipedalObservationTest, RestartSeedsEachVirtualLegSpeedFromItsOwnSample)
{
  auto& left = *controller_.getLegState(LEFT).vmc;
  auto& right = *controller_.getLegState(RIGHT).vmc;
  left.legSpd(1., 2.);
  right.legSpd(-2., 3.);
  controller_.stopping(ros::Time(10.));
  restart();

  const Eigen::Vector2d left_rates = left.jacobian() * Eigen::Vector2d(-3., 1.);
  const Eigen::Vector2d right_rates = right.jacobian() * Eigen::Vector2d(2., -1.);
  left.legSpd(-3., 1.);
  right.legSpd(2., -1.);
  EXPECT_NEAR(left.getSpd().dL0, left_rates[0], 1e-12);
  EXPECT_NEAR(left.getSpd().dTheta, left_rates[1], 1e-12);
  EXPECT_NEAR(right.getSpd().dL0, right_rates[0], 1e-12);
  EXPECT_NEAR(right.getSpd().dTheta, right_rates[1], 1e-12);
}

TEST_F(BipedalObservationTest, ImuConfigurationRequiresSharedRadiusAndAttitudeParameters)
{
  ros::NodeHandle nh("~attitude_required");
  setAttitudeTestParams(nh, attitudeTestParams());
  ASSERT_TRUE(setupAttitudeEstimator(nh));
  // An old nested key must not silently replace a missing common radius.
  nh.setParam("attitude_estimator/centripetal_radius_x", .15962);
  const char* required[] = { "attitude_estimator/enabled",
                             "attitude_estimator/accel_gain_rate",
                             "attitude_estimator/accel_error_low",
                             "attitude_estimator/accel_error_high",
                             "attitude_estimator/accel_gate_filter_tau",
                             "attitude_estimator/yaw_accel_gate_low",
                             "attitude_estimator/yaw_accel_gate_high",
                             "attitude_estimator/yaw_accel_filter_tau",
                             "attitude_estimator/spin_rate_low",
                             "attitude_estimator/spin_rate_high",
                             "attitude_estimator/spin_gain_scale",
                             "centripetal_radius_x" };
  for (const char* name : required)
  {
    SCOPED_TRACE(name);
    const std::string key = name;
    XmlRpc::XmlRpcValue value;
    ASSERT_TRUE(nh.getParam(key, value));
    ASSERT_TRUE(nh.deleteParam(key));
    EXPECT_FALSE(setupAttitudeEstimator(nh));
    nh.setParam(key, "invalid");
    EXPECT_FALSE(setupAttitudeEstimator(nh));
    nh.setParam(key, value);
    EXPECT_TRUE(setupAttitudeEstimator(nh));
  }
}

TEST_F(BipedalObservationTest, AttitudeConfigurationUsesSuppliedValues)
{
  ros::NodeHandle nh("~attitude_values");
  auto params = attitudeTestParams();
  params.accel_gain_rate = 0.7;
  params.accel_error_low = 0.05;
  params.accel_error_high = 0.25;
  params.accel_gate_filter_tau = 0.3;
  params.yaw_accel_gate_low = 0.4;
  params.yaw_accel_gate_high = 1.2;
  params.yaw_accel_filter_tau = 0.04;
  params.spin_rate_low = 2.5;
  params.spin_rate_high = 6.5;
  params.spin_gain_scale = 0.15;
  // Explicit TF x coordinate, tuned radius, zero radius, then disabled filtering.
  const double radii[] = { 0.2, 0.12, 0., 0. };
  for (int scenario = 0; scenario < 4; ++scenario)
  {
    SCOPED_TRACE(scenario);
    params.enabled = scenario != 3;
    setAttitudeTestParams(nh, params, radii[scenario]);
    ASSERT_TRUE(setupAttitudeEstimator(nh));
    attitudeEstimator().reset();
    AttitudeEstimator reference;
    reference.configure(params);
    AttitudeEstimator::Input input;
    input.measured_world_base = Eigen::Quaterniond(Eigen::AngleAxisd(0.08, Eigen::Vector3d::UnitY()));
    input.imu_position_base = Eigen::Vector3d(radii[scenario], 0.01, -0.1);
    input.gravity = 9.8;
    input.dt = 0.002;
    for (int i = 0; i < 1000; ++i)
    {
      const double t = i * input.dt;
      input.angular_velocity_base = Eigen::Vector3d(0.02 * std::sin(t), -0.03 * std::cos(t), 3. + 0.8 * t);
      const auto& omega = input.angular_velocity_base;
      input.specific_force_base =
          Eigen::Vector3d(0.2 * std::sin(3. * t), 0., input.gravity * (1. + 0.15 * std::sin(t))) +
          omega.cross(omega.cross(input.imu_position_base));
      EXPECT_TRUE(attitudeEstimator().update(input).isApprox(reference.update(input), 1e-12));
    }
  }
}

TEST_F(BipedalObservationTest, SharedImuRadiusKeepsBothEstimatorsConsistentDuringPureSpin)
{
  ros::NodeHandle nh("~shared_imu_radius");
  const Eigen::Quaterniond mounting = Eigen::Quaterniond(Eigen::AngleAxisd(.2, Eigen::Vector3d::UnitZ()) *
                                                         Eigen::AngleAxisd(-.1, Eigen::Vector3d::UnitX()));
  geometry_msgs::TransformStamped transform;
  transform.header.frame_id = "base_link";
  transform.child_frame_id = "test_imu_frame";
  transform.transform.translation.x = .15962;
  transform.transform.translation.y = .01;
  transform.transform.translation.z = -.099125;
  transform.transform.rotation.x = mounting.x();
  transform.transform.rotation.y = mounting.y();
  transform.transform.rotation.z = mounting.z();
  transform.transform.rotation.w = mounting.w();
  ASSERT_TRUE(transforms_.setTransform(transform, "test", true));
  // Keep a conflicting legacy value to verify the common parameter is authoritative.
  nh.setParam("attitude_estimator/centripetal_radius_x", .2);

  for (double radius_x : { .15962, .105, 0. })
    for (bool enabled : { true, false })
      for (double yaw_rate : { -14., 14. })
      {
        SCOPED_TRACE(::testing::Message()
                     << "radius=" << radius_x << " enabled=" << enabled << " yaw_rate=" << yaw_rate);
        auto params = attitudeTestParams();
        params.enabled = enabled;
        setAttitudeTestParams(nh, params, radius_x);
        ASSERT_TRUE(setupAttitudeEstimator(nh));
        resetEstimators();

        const Eigen::Vector3d radius(radius_x, .01, -.099125);
        const Eigen::Vector3d omega(0., 0., yaw_rate);
        const Eigen::Vector3d force = Eigen::Vector3d(0., 0., config().model.g) + omega.cross(omega.cross(radius));
        const Eigen::Vector3d imu_gyro = mounting.conjugate() * omega;
        const Eigen::Vector3d imu_force = mounting.conjugate() * force;
        for (int axis = 0; axis < 3; ++axis)
        {
          gyro_[axis] = imu_gyro[axis];
          acceleration_[axis] = imu_force[axis];
        }
        // Equal and opposite wheel rates give zero wheel-midpoint translation.
        const double wheel_rate =
            yaw_rate * controller_.getChassisGeometryParams()->wheel_track / (2. * config().wheel_radius);
        velocities_[4] = -wheel_rate;
        velocities_[5] = wheel_rate;
        for (int i = 0; i < 2000; ++i)
        {
          const Eigen::Quaterniond measured =
              Eigen::Quaterniond(Eigen::AngleAxisd(yaw_rate * i * .001, Eigen::Vector3d::UnitZ())) * mounting;
          for (int component = 0; component < 4; ++component)
            orientation_[component] = measured.coeffs()[component];
          imuCycle(10. + i * .001);
        }
        EXPECT_TRUE(imuPosition().isApprox(radius, 1e-12));
        EXPECT_NEAR(state().roll, 0., 1e-9);
        EXPECT_NEAR(state().pitch, 0., 1e-9);
        EXPECT_NEAR(state().x[V], 0., 1e-9);
        EXPECT_NEAR(state().x_vel, 0., 1e-9);
        EXPECT_NEAR(state().linear_acc.x, force.x(), 1e-12);
        EXPECT_NEAR(state().linear_acc.y, force.y(), 1e-12);
        EXPECT_NEAR(state().linear_acc.z, force.z(), 1e-12);
      }
}

TEST(AttitudeEstimatorTest, SuppressesSpinUpCentripetalTilt)
{
  const Eigen::Vector3d radius(0.105, 0., -0.099125);
  const Eigen::Vector3d gravity(0., 0., 9.8);
  const double dt = 0.001;
  const double accel_yaw = 16.0;

  auto run_spinup = [&](bool gated) {
    AttitudeEstimator estimator;
    auto params = attitudeTestParams();
    if (!gated)
    {
      params.accel_error_low = 0.1;
      params.accel_error_high = 0.2;
      params.accel_gate_filter_tau = 0.;
      params.yaw_accel_gate_low = params.yaw_accel_gate_high = 0.;
      params.spin_gain_scale = 1.;
    }
    estimator.configure(params);

    Eigen::Quaterniond out = Eigen::Quaterniond::Identity();
    for (int i = 0; i <= 1000; ++i)
    {
      const double t = i * dt;
      const double wz = std::min(14.0, accel_yaw * t);
      const double dwz = (t > 0. && wz < 14.0) ? accel_yaw : 0.;
      const Eigen::Vector3d omega(0., 0., wz);
      const Eigen::Vector3d alpha(0., 0., dwz);
      const Eigen::Vector3d specific_force = gravity + alpha.cross(radius) + omega.cross(omega.cross(radius));

      AttitudeEstimator::Input input;
      input.measured_world_base = Eigen::Quaterniond(Eigen::AngleAxisd(0.5 * wz * t, Eigen::Vector3d::UnitZ()));
      input.angular_velocity_base = omega;
      input.specific_force_base = specific_force;
      input.imu_position_base = gated ? radius : Eigen::Vector3d::Zero();
      input.gravity = gravity.z();
      input.dt = dt;
      out = estimator.update(input);
    }
    const Eigen::Vector3d up = out * Eigen::Vector3d::UnitZ();
    return std::acos(std::max(-1., std::min(1., up.z()))) * 180.0 / M_PI;
  };

  EXPECT_GT(run_spinup(false), 0.5);
  EXPECT_LT(run_spinup(true), 0.05);
}

TEST(AttitudeEstimatorTest, ConvergesWhenStationaryAndRespectsDisabledMode)
{
  AttitudeEstimator estimator;
  auto params = attitudeTestParams();
  estimator.configure(params);

  const double initial_tilt = 5.0 * M_PI / 180.0;
  const Eigen::Quaterniond init_q(Eigen::AngleAxisd(initial_tilt, Eigen::Vector3d::UnitY()));
  AttitudeEstimator::Input input;
  input.measured_world_base = init_q;
  input.angular_velocity_base = Eigen::Vector3d::Zero();
  input.specific_force_base = Eigen::Vector3d(0., 0., 9.8);
  input.imu_position_base = Eigen::Vector3d::Zero();
  input.gravity = 9.8;
  input.dt = 0.001;

  Eigen::Quaterniond out = estimator.update(input);
  for (int i = 0; i < 5000; ++i)
  {
    out = estimator.update(input);
  }
  const Eigen::Vector3d up = out * Eigen::Vector3d::UnitZ();
  const double tilt_deg = std::acos(std::max(-1., std::min(1., up.z()))) * 180.0 / M_PI;
  const double expected_deg = 5.0 * std::exp(-0.24 * 5.0);
  EXPECT_NEAR(tilt_deg, expected_deg, 0.15);
  const double yaw = std::atan2((out.toRotationMatrix())(1, 0), (out.toRotationMatrix())(0, 0));
  EXPECT_LT(std::abs(yaw), 1e-6);

  params.enabled = false;
  estimator.configure(params);
  const Eigen::Quaterniond unnorm_measured(2.0, 0.2, -0.4, 0.6);
  input.measured_world_base = unnorm_measured;
  out = estimator.update(input);
  EXPECT_TRUE(out.isApprox(unnorm_measured.normalized(), 1e-12));
}

TEST(AttitudeEstimatorTest, CentripetalCompensationTracksVerticalAtSteadySpin)
{
  const Eigen::Vector3d omega(0., 0., 14.0);
  const Eigen::Vector3d gravity(0., 0., 9.8);
  const Eigen::Vector3d tf_radius(0.15962, 0., -0.099125);
  const Eigen::Vector3d override_radius(0.105, 0., -0.099125);

  AttitudeEstimator tf_estimator;
  auto tf_params = attitudeTestParams();
  tf_params.spin_gain_scale = 1.;
  tf_estimator.configure(tf_params);

  AttitudeEstimator::Input tf_input;
  tf_input.measured_world_base = Eigen::Quaterniond(Eigen::AngleAxisd(3.0 * M_PI / 180.0, Eigen::Vector3d::UnitX()));
  tf_input.angular_velocity_base = omega;
  tf_input.specific_force_base = gravity + omega.cross(omega.cross(tf_radius));
  tf_input.imu_position_base = tf_radius;
  tf_input.gravity = gravity.z();
  tf_input.dt = 0.001;

  Eigen::Quaterniond tf_out = tf_estimator.update(tf_input);
  for (int i = 0; i < 10000; ++i)
  {
    tf_out = tf_estimator.update(tf_input);
  }
  const Eigen::Vector3d tf_up = tf_out * Eigen::Vector3d::UnitZ();
  const double tf_tilt_deg = std::acos(std::max(-1., std::min(1., tf_up.z()))) * 180.0 / M_PI;
  EXPECT_LT(tf_tilt_deg, 0.35);

  AttitudeEstimator override_estimator;
  auto params = attitudeTestParams();
  params.yaw_accel_gate_low = params.yaw_accel_gate_high = 0.;
  params.spin_gain_scale = 1.;
  override_estimator.configure(params);

  AttitudeEstimator::Input override_input;
  override_input.measured_world_base =
      Eigen::Quaterniond(Eigen::AngleAxisd(3.0 * M_PI / 180.0, Eigen::Vector3d::UnitX()));
  override_input.angular_velocity_base = omega;
  override_input.specific_force_base = gravity + omega.cross(omega.cross(override_radius));
  override_input.imu_position_base = override_radius;
  override_input.gravity = gravity.z();
  override_input.dt = 0.001;

  Eigen::Quaterniond out = override_estimator.update(override_input);
  for (int i = 0; i < 10000; ++i)
  {
    out = override_estimator.update(override_input);
  }
  const Eigen::Vector3d up = out * Eigen::Vector3d::UnitZ();
  const double tilt_deg = std::acos(std::max(-1., std::min(1., up.z()))) * 180.0 / M_PI;
  EXPECT_LT(tilt_deg, 0.35);
}

TEST(AttitudeEstimatorTest, HandlesInvertedAttitudeWithoutNaN)
{
  AttitudeEstimator estimator;
  estimator.configure(attitudeTestParams());

  AttitudeEstimator::Input input;
  input.measured_world_base = Eigen::Quaterniond(Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()));
  input.angular_velocity_base = Eigen::Vector3d::Zero();
  input.specific_force_base = Eigen::Vector3d(0., 0., 9.8);
  input.imu_position_base = Eigen::Vector3d::Zero();
  input.gravity = 9.8;
  input.dt = 0.001;

  Eigen::Quaterniond out = estimator.update(input);
  for (int i = 0; i < 100; ++i)
  {
    out = estimator.update(input);
    EXPECT_TRUE(out.coeffs().allFinite());
    EXPECT_NEAR(out.norm(), 1.0, 1e-9);
  }
}

TEST(AttitudeEstimatorTest, HighSpinReducesLateralBiasCouplingWhileKeepingLowSpeedConvergence)
{
  const Eigen::Vector3d omega(0., 0., 14.0);
  const Eigen::Vector3d radius(0.105, 0., -0.099125);
  const Eigen::Vector3d lateral_bias(0., 2.0, 0.);
  const Eigen::Vector3d gravity(0., 0., 9.8);
  const double dt = 0.001;

  auto run_biased_spin = [&](double spin_gain_scale) {
    AttitudeEstimator estimator;
    auto params = attitudeTestParams();
    params.spin_gain_scale = spin_gain_scale;
    estimator.configure(params);

    Eigen::Quaterniond out = Eigen::Quaterniond::Identity();
    for (int i = 0; i <= 5000; ++i)
    {
      AttitudeEstimator::Input input;
      input.measured_world_base = Eigen::Quaterniond(Eigen::AngleAxisd(omega.z() * i * dt, Eigen::Vector3d::UnitZ()));
      input.angular_velocity_base = omega;
      input.specific_force_base = gravity + lateral_bias + omega.cross(omega.cross(radius));
      input.imu_position_base = radius;
      input.gravity = gravity.z();
      input.dt = dt;
      out = estimator.update(input);
    }
    const Eigen::Matrix3d rot = out.toRotationMatrix();
    return std::asin(std::max(-1., std::min(1., -rot(2, 0)))) * 180.0 / M_PI;
  };

  const double full_gain_pitch_bias = std::abs(run_biased_spin(1.0));
  const double scaled_pitch_bias = std::abs(run_biased_spin(0.10));
  EXPECT_GT(full_gain_pitch_bias, 0.15);
  EXPECT_LT(scaled_pitch_bias, 0.2 * full_gain_pitch_bias);
}

TEST(AttitudeEstimatorTest, SlowAccelGateFilterAttenuatesPeriodicGateModulation)
{
  const double dt = 0.001;
  const double freq_hz = 2.65;

  auto run_gate_chopping = [&](double gate_tau) {
    AttitudeEstimator estimator;
    auto params = attitudeTestParams();
    params.accel_gate_filter_tau = gate_tau;
    params.spin_gain_scale = 1.0;
    params.yaw_accel_gate_low = params.yaw_accel_gate_high = 0.;
    estimator.configure(params);

    double prev_pitch = 0.;
    double rate_sum_sq = 0.;
    double rate_sum = 0.;
    int count = 0;
    for (int i = 0; i <= 4000; ++i)
    {
      const double t = i * dt;
      // Oscillate across [12.74, 14.70] m/s^2 gate cliff at 2.65 Hz with zero gyro rate.
      const double ax = 10.5 + 2.2 * std::sin(2. * M_PI * freq_hz * t);
      AttitudeEstimator::Input input;
      input.measured_world_base = Eigen::Quaterniond::Identity();
      input.angular_velocity_base = Eigen::Vector3d::Zero();
      input.specific_force_base = Eigen::Vector3d(ax, 0., 9.8);
      input.imu_position_base = Eigen::Vector3d::Zero();
      input.gravity = 9.8;
      input.dt = dt;
      const Eigen::Quaterniond out = estimator.update(input);
      const Eigen::Matrix3d rot = out.toRotationMatrix();
      const double pitch = std::asin(std::max(-1., std::min(1., -rot(2, 0))));
      if (i > 2000)
      {
        const double pitch_rate = (pitch - prev_pitch) / dt;
        rate_sum += pitch_rate;
        rate_sum_sq += pitch_rate * pitch_rate;
        ++count;
      }
      prev_pitch = pitch;
    }
    const double mean = rate_sum / count;
    return std::sqrt(std::max(0., rate_sum_sq / count - mean * mean));
  };

  const double unfiltered_std = run_gate_chopping(0.0);
  const double filtered_std = run_gate_chopping(0.4);
  EXPECT_GT(unfiltered_std, 0.04);
  EXPECT_LT(filtered_std, 0.25 * unfiltered_std);
}
} // namespace rm_chassis_controllers

int main(int argc, char **argv)
{
  ros::init(argc, argv, "bipedal_observation_test");
  ros::NodeHandle keep_alive;
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
