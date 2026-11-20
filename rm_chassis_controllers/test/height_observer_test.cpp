// Physical point, sensor-stage and reset contracts for the production height observer.
// No ROS, robot model, contact truth or tuning sweep is used.
#include "bipedal_wheel_controller/estimation/height_observer.h"
#include <gtest/gtest.h>
#include <Eigen/Geometry>

namespace rm_chassis_controllers
{
namespace
{
const Eigen::Vector3d kArm(.15962, 0., -.099125);
const Eigen::Vector3d kGravity(0., 0., -9.81);

TEST(HeightObserver, MovingImuArmDoesNotCreateBaseVerticalMotion)
{
  HeightObserver observer;
  observer.configure(HeightObserverSettings{});
  constexpr double h = .001, rate = 2.;
  const Eigen::Vector3d gyro(rate, 0., 0.);
  const Eigen::Vector3d rotational_acceleration = gyro.cross(gyro.cross(kArm));
  Eigen::Matrix3d previous = Eigen::Matrix3d::Identity();
  for (int i = 0; i <= 150; ++i)
  {
    const Eigen::Matrix3d rotation = Eigen::AngleAxisd(rate * i * h, Eigen::Vector3d::UnitX()).toRotationMatrix();
    // This is the previous-stage acceleration in the previous body frame.
    const Eigen::Vector3d force = rotational_acceleration - previous.transpose() * kGravity;
    const auto output = observer.update(h, rotation, gyro, force, kArm, .3, 0.);
    EXPECT_NEAR(output.height, .3, 2e-5);
    EXPECT_NEAR(output.velocity, 0., 1e-4);
    previous = rotation;
  }
}

TEST(HeightObserver, LaggedSpecificForceUsesPreviousAttitude)
{
  HeightObserver observer;
  observer.configure(HeightObserverSettings{});
  const auto old_rotation = Eigen::AngleAxisd(.2, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const auto current_rotation = Eigen::AngleAxisd(-.1, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Vector3d acceleration(1.2, -.4, .3);
  const Eigen::Vector3d old_force = old_rotation.transpose() * (acceleration - kGravity);
  observer.update(.001, old_rotation, Eigen::Vector3d::Zero(), old_force, Eigen::Vector3d::Zero(), .3, 0.);
  const auto output = observer.update(.001, current_rotation, Eigen::Vector3d::Zero(), old_force,
                                      Eigen::Vector3d::Zero(), .3, 0.);
  EXPECT_NEAR(output.acceleration, .3, 1e-12);
  const Eigen::Vector3d second_acceleration(-.5, .2, -.2);
  const auto next_rotation = Eigen::AngleAxisd(.12, Eigen::Vector3d::UnitX()).toRotationMatrix();
  const Eigen::Vector3d current_force = current_rotation.transpose() * (second_acceleration - kGravity);
  const auto next = observer.update(.001, next_rotation, Eigen::Vector3d::Zero(), current_force,
                                    Eigen::Vector3d::Zero(), .3, 0.);
  EXPECT_NEAR(next.acceleration, -.2, 1e-12);
}

TEST(HeightObserver, ConstantGeometryOffsetRemainsPositionOffset)
{
  HeightObserver reference, shifted;
  reference.configure(HeightObserverSettings{});
  shifted.configure(HeightObserverSettings{});
  const Eigen::Vector3d force(0., 0., 9.89); // Same +.08 accelerometer bias in both.
  for (int i = 0; i < 1000; ++i)
  {
    const auto a = reference.update(.001, Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(), force, kArm, .3, 0.);
    const auto b = shifted.update(.001, Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(), force, kArm, .304, 0.);
    EXPECT_NEAR(b.height - a.height, .004, 1e-12);
    EXPECT_NEAR(b.velocity, a.velocity, 1e-12);
    EXPECT_NEAR(b.bias, a.bias, 1e-12);
  }
}

TEST(HeightObserver, ResetDropsBiasAndAttitudeHistory)
{
  HeightObserverSettings settings;
  HeightObserver observer;
  observer.configure(settings);
  const auto old_rotation = Eigen::AngleAxisd(.25, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Vector3d old_force = old_rotation.transpose() * Eigen::Vector3d(0., 0., 9.89);
  for (int i = 0; i < 1000; ++i)
    observer.update(.001, old_rotation, Eigen::Vector3d::Zero(), old_force, kArm, .3, 0.);
  ASSERT_GT(observer.output().bias, .001);
  observer.reset();
  EXPECT_DOUBLE_EQ(observer.output().height, 0.);
  const auto rotation = Eigen::AngleAxisd(-.15, Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Vector3d gyro(.3, -.2, 8.);
  const auto first = observer.update(.003, rotation, gyro, Eigen::Vector3d::Constant(200.), kArm, .5, .07);
  EXPECT_NEAR(first.height, .5, 1e-12);
  EXPECT_NEAR(first.velocity, .07, 1e-12);
  EXPECT_DOUBLE_EQ(first.bias, 0.);
  EXPECT_DOUBLE_EQ(first.innovation, 0.);
  EXPECT_DOUBLE_EQ(first.acceleration, 0.); // Initialization does not consume stale acceleration.
  EXPECT_NEAR(observer.covariance()(0, 0), settings.geometry_stddev * settings.geometry_stddev, 1e-18);
  EXPECT_NEAR(observer.covariance()(1, 1), settings.initial_velocity_stddev * settings.initial_velocity_stddev, 1e-18);
  EXPECT_NEAR(observer.covariance()(2, 2), settings.initial_bias_stddev * settings.initial_bias_stddev, 1e-18);
  const Eigen::Vector3d acceleration(0., 0., .2);
  const Eigen::Vector3d force = rotation.transpose() * (acceleration - kGravity);
  const auto next = observer.update(.002, rotation, Eigen::Vector3d::Zero(), force, kArm, .5, 0.);
  EXPECT_NEAR(next.acceleration, .2, 1e-12);
}
}  // namespace
}  // namespace rm_chassis_controllers
