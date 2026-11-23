#include <gtest/gtest.h>
#include <rm_chassis_controllers/chassis_base.h>

namespace rm_chassis_controllers
{
namespace
{
// Run the real ChassisBase update, FOLLOW, TWIST, timeout and RampFilter paths.
// Only joint movement/odometry are empty; there is no simulation or bus.
class ChassisTransitionHarness
  : public ChassisBase<rm_control::RobotStateInterface, hardware_interface::EffortJointInterface>
{
public:
  ChassisTransitionHarness() : x_(0., .001), y_(0., .001), w_(0., .001)
  {
    ramp_x_ = &x_;
    ramp_y_ = &y_;
    ramp_w_ = &w_;
    timeout_ = 1.;
    state_changed_ = false;
    robot_state_handle_ = rm_control::RobotStateHandle("transition_state", &transforms_);
    odom2base_.header.frame_id = "odom";
    odom2base_.child_frame_id = "base_link";
    odom2base_.transform.rotation.w = 1.;
    geometry_msgs::TransformStamped transform;
    transform.header.frame_id = "base_link";
    transform.child_frame_id = "transition_yaw";
    transform.transform.rotation.w = 1.;
    EXPECT_TRUE(transforms_.setTransform(transform, "test", true));
    pid_follow_.initPid(0., 0., 0., 0., 0.);
    PowerLimitConfig power;
    power.vel_coeff = power.effort_coeff = power.power_offset = 0.;
    power_limit_rt_buffer_.initRT(power);
  }

  void previous(int mode, double yaw)
  {
    state_ = mode;
    x_.clear(.2);
    y_.clear(-.2);
    w_.clear(yaw);
  }

  void command(int mode, double yaw_request, double follow_request, double stamp = 10.)
  {
    Command cmd;
    cmd.stamp_ = ros::Time(stamp);
    cmd.cmd_vel_.linear.x = .4;
    cmd.cmd_vel_.linear.y = -.4;
    cmd.cmd_vel_.angular.z = yaw_request;
    cmd.cmd_chassis_.mode = mode;
    cmd.cmd_chassis_.accel.linear.x = cmd.cmd_chassis_.accel.linear.y = 2.;
    cmd.cmd_chassis_.accel.angular.z = 15.;
    cmd.cmd_chassis_.follow_vel_des = follow_request;
    cmd.cmd_chassis_.command_source_frame = cmd.cmd_chassis_.follow_source_frame = "transition_yaw";
    cmd.cmd_chassis_.power_limit = 70.;
    cmd_rt_buffer_.initRT(cmd);
  }

  geometry_msgs::Vector3 output() const { return vel_cmd_; }

private:
  void moveJoint(const ros::Time&, const ros::Duration&) override {}
  geometry_msgs::Twist odometry() override { return geometry_msgs::Twist{}; }
  tf2_ros::Buffer transforms_;
  RampFilter<double> x_, y_, w_;
};
}  // namespace

TEST(ChassisBaseTransition, RawToFollowUsesOriginalRecoveryAndLinearRamps)
{
  for (double previous : {10., -10.})
  {
    ChassisTransitionHarness chassis;
    chassis.previous(rm_msgs::ChassisCmd::RAW, previous);
    const double direction = previous > 0. ? -1. : 1.;
    chassis.command(rm_msgs::ChassisCmd::FOLLOW, 0., direction * 2.);
    chassis.update(ros::Time(10.), ros::Duration(.001));
    // The reference branch resets yaw to the incoming angular command (zero)
    // before ramping toward the FOLLOW target.
    EXPECT_NEAR(chassis.output().z, direction * .015, 1e-12);
    EXPECT_NEAR(chassis.output().x, .202, 1e-12);
    EXPECT_NEAR(chassis.output().y, -.202, 1e-12);
    for (int i = 1; i < 100; ++i)
    {
      const double before = chassis.output().z;
      chassis.update(ros::Time(10. + i * .001), ros::Duration(.001));
      EXPECT_NEAR(chassis.output().z - before, direction * .015, 1e-12);
    }
  }
}

TEST(ChassisBaseTransition, TwistTransitionsKeepTheirExistingYawReset)
{
  ChassisTransitionHarness to_follow;
  to_follow.previous(rm_msgs::ChassisCmd::TWIST, 10.);
  to_follow.command(rm_msgs::ChassisCmd::FOLLOW, 0., -2.);
  to_follow.update(ros::Time(10.), ros::Duration(.001));
  EXPECT_NEAR(to_follow.output().z, -.015, 1e-12);

  ChassisTransitionHarness to_twist;
  to_twist.previous(rm_msgs::ChassisCmd::RAW, 10.);
  to_twist.command(rm_msgs::ChassisCmd::TWIST, 0., -2.);
  to_twist.update(ros::Time(10.), ros::Duration(.001));
  EXPECT_DOUBLE_EQ(to_twist.output().z, 0.);
}

TEST(ChassisBaseTransition, TimedOutRawToFollowKeepsExistingRecovery)
{
  ChassisTransitionHarness chassis;
  chassis.previous(rm_msgs::ChassisCmd::RAW, 10.);
  chassis.command(rm_msgs::ChassisCmd::FOLLOW, 10., -2., 8.);
  chassis.update(ros::Time(10.), ros::Duration(.001));
  // Existing timeout zeroes the request before FOLLOW recovery; FOLLOW still
  // computes its own target. This test preserves that existing responsibility.
  EXPECT_NEAR(chassis.output().z, -.015, 1e-12);
  EXPECT_DOUBLE_EQ(chassis.output().x, 0.);
  EXPECT_DOUBLE_EQ(chassis.output().y, 0.);
}
}  // namespace rm_chassis_controllers
