#include <gtest/gtest.h>
#include <array>
#include "bipedal_wheel_controller/vmc/VMC.h"

namespace rm_chassis_controllers
{
TEST(VmcTest, JacobianMatchesKinematicsAndVirtualWork)
{
  const std::array<Eigen::Vector2d, 3> poses = { Eigen::Vector2d(2.7, .44), Eigen::Vector2d(2.5, .8),
                                                 Eigen::Vector2d(3., .2) };
  for (double hip_spacing : { 0., .03 })
  {
    VMC vmc(.21, .248, hip_spacing);
    for (const auto& pose : poses)
    {
      vmc.calcJacobian(pose[0], pose[1]);
      Eigen::Matrix2d numerical_jacobian;
      constexpr double step = 1e-6;
      for (int joint = 0; joint < 2; ++joint)
      {
        Eigen::Vector2d plus = pose, minus = pose;
        plus[joint] += step;
        minus[joint] -= step;
        vmc.legPos(plus[0], plus[1]);
        const auto positive = vmc.getPos();
        vmc.legPos(minus[0], minus[1]);
        const auto negative = vmc.getPos();
        numerical_jacobian.col(joint) << (positive.L0 - negative.L0) / (2. * step),
            (positive.theta - negative.theta) / (2. * step);
      }
      EXPECT_TRUE(vmc.jacobian().isApprox(numerical_jacobian, 1e-8));

      const Eigen::Vector2d rates(.7, -1.3), force(130., -2.4);
      double torques[2];
      vmc.legConv(force[0], force[1], torques);
      const double joint_power = Eigen::Vector2d(torques[0], torques[1]).dot(rates);
      EXPECT_NEAR(joint_power, force.dot(numerical_jacobian * rates), 1e-6);
    }
  }
}

TEST(VmcTest, SpeedHistoryBelongsToEachLeg)
{
  VMC left(.21, .248), right(.21, .248);
  left.calcJacobian(2.7, .44);
  right.calcJacobian(2.5, .8);
  const Eigen::Vector2d left_rates = left.jacobian() * Eigen::Vector2d(1., -2.);
  const Eigen::Vector2d right_rates = right.jacobian() * Eigen::Vector2d(-.5, 1.);

  left.legSpd(1., -2.);
  right.legSpd(0., 0.);
  EXPECT_NEAR(left.getSpd().dL0, left_rates[0], 1e-12);
  EXPECT_NEAR(left.getSpd().dTheta, left_rates[1], 1e-12);
  EXPECT_DOUBLE_EQ(right.getSpd().dL0, 0.);
  EXPECT_DOUBLE_EQ(right.getSpd().dTheta, 0.);

  left.legSpd(0., 0.);
  right.legSpd(-.5, 1.);
  EXPECT_NEAR(left.getSpd().dL0, .6 * left_rates[0], 1e-12);
  EXPECT_NEAR(left.getSpd().dTheta, .6 * left_rates[1], 1e-12);
  EXPECT_NEAR(right.getSpd().dL0, .4 * right_rates[0], 1e-12);
  EXPECT_NEAR(right.getSpd().dTheta, .4 * right_rates[1], 1e-12);

  left.resetSpeedFilter();
  left.legSpd(-1., 2.);
  right.legSpd(0., 0.);
  EXPECT_NEAR(left.getSpd().dL0, -left_rates[0], 1e-12);
  EXPECT_NEAR(left.getSpd().dTheta, -left_rates[1], 1e-12);
  EXPECT_NEAR(right.getSpd().dL0, .6 * .4 * right_rates[0], 1e-12);
  EXPECT_NEAR(right.getSpd().dTheta, .6 * .4 * right_rates[1], 1e-12);
}
}  // namespace rm_chassis_controllers
