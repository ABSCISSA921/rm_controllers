//
// Created by wk on 2026/2/25.
//

#include "bipedal_wheel_controller/vmc/VMC.h"
#include <cmath>

namespace rm_chassis_controllers
{
void VMC::legPos(double phi1, double phi4)
{
  const double y_d = l4_ * std::sin(phi4);
  const double y_b = l1_ * std::sin(phi1);
  const double x_d = l5_ + l4_ * std::cos(phi4);
  const double x_b = l1_ * std::cos(phi1);
  const double l_bd = std::sqrt((x_d - x_b) * (x_d - x_b) + (y_d - y_b) * (y_d - y_b));
  const double a0 = 2. * l2_ * (x_d - x_b);
  const double b0 = 2. * l2_ * (y_d - y_b);
  const double c0 = l2_ * l2_ + l_bd * l_bd - l3_ * l3_;
  const double phi2 = 2. * std::atan2(b0 + std::sqrt(a0 * a0 + b0 * b0 - c0 * c0), a0 + c0);
  const double x_c = l1_ * std::cos(phi1) + l2_ * std::cos(phi2);
  const double y_c = l1_ * std::sin(phi1) + l2_ * std::sin(phi2);
  pos_.L0 = std::sqrt((x_c - l5_ / 2.) * (x_c - l5_ / 2.) + y_c * y_c);
  pos_.theta = -std::atan2(x_c - l5_ / 2., y_c);
}

void VMC::legSpd(double dphi1, double dphi4)
{
  const double length_rate = jacobian_(0, 0) * dphi1 + jacobian_(0, 1) * dphi4;
  const double angle_rate = jacobian_(1, 0) * dphi1 + jacobian_(1, 1) * dphi4;
  if (!speed_filter_initialized_)
  {
    spd_ = { length_rate, angle_rate };
    speed_filter_initialized_ = true;
    return;
  }
  spd_.dL0 = 0.4 * length_rate + 0.6 * spd_.dL0;
  spd_.dTheta = 0.4 * angle_rate + 0.6 * spd_.dTheta;
}

void VMC::resetSpeedFilter()
{
  spd_ = LegSpd{};
  speed_filter_initialized_ = false;
}

void VMC::legConv(double force, double swing_torque, double* torques)
{
  // J^T * [F; Tp]
  torques[0] = jacobian_(0, 0) * force + jacobian_(1, 0) * swing_torque;
  torques[1] = jacobian_(0, 1) * force + jacobian_(1, 1) * swing_torque;
}

void VMC::calcJacobian(double phi1, double phi4)
{
  const double y_d = l4_ * std::sin(phi4);
  const double y_b = l1_ * std::sin(phi1);
  const double x_d = l5_ + l4_ * std::cos(phi4);
  const double x_b = l1_ * std::cos(phi1);
  const double l_bd = std::sqrt((x_d - x_b) * (x_d - x_b) + (y_d - y_b) * (y_d - y_b));
  const double a0 = 2. * l2_ * (x_d - x_b);
  const double b0 = 2. * l2_ * (y_d - y_b);
  const double c0 = l2_ * l2_ + l_bd * l_bd - l3_ * l3_;
  const double phi2 = 2. * std::atan2(b0 + std::sqrt(a0 * a0 + b0 * b0 - c0 * c0), a0 + c0);
  const double phi3 = std::atan2(y_b - y_d + l2_ * std::sin(phi2), x_b - x_d + l2_ * std::cos(phi2));
  const double x_c = l1_ * std::cos(phi1) + l2_ * std::cos(phi2);
  const double y_c = l1_ * std::sin(phi1) + l2_ * std::sin(phi2);
  const double length = std::sqrt((x_c - l5_ / 2.) * (x_c - l5_ / 2.) + y_c * y_c);
  const double phi0 = std::atan2(y_c, x_c - l5_ / 2.);
  const double s32 = std::sin(phi3 - phi2);

  jacobian_(0, 0) = (l1_ * std::sin(phi0 - phi3) * std::sin(phi1 - phi2)) / s32;
  jacobian_(0, 1) = (l4_ * std::sin(phi0 - phi2) * std::sin(phi3 - phi4)) / s32;
  jacobian_(1, 0) = (l1_ * std::cos(phi0 - phi3) * std::sin(phi1 - phi2)) / (length * s32);
  jacobian_(1, 1) = (l4_ * std::cos(phi0 - phi2) * std::sin(phi3 - phi4)) / (length * s32);
}
}  // namespace rm_chassis_controllers
