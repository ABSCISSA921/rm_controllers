//
// Created by wk on 2026/2/25.
//

#include "bipedal_wheel_controller/vmc/VMC.h"
#include <algorithm>
#include <cmath>

namespace rm_chassis_controllers
{
void VMC::leg_pos(double phi1, double phi4)
{
  const double YD = l4_ * std::sin(phi4);
  const double YB = l1_ * std::sin(phi1);
  const double XD = l5_ + l4_ * std::cos(phi4);
  const double XB = l1_ * std::cos(phi1);
  const double lBD = std::sqrt((XD - XB) * (XD - XB) + (YD - YB) * (YD - YB));
  const double A0 = 2. * l2_ * (XD - XB);
  const double B0 = 2. * l2_ * (YD - YB);
  const double C0 = l2_ * l2_ + lBD * lBD - l3_ * l3_;
  const double phi2 = 2. * std::atan2(B0 + std::sqrt(A0 * A0 + B0 * B0 - C0 * C0), A0 + C0);
  const double XC = l1_ * std::cos(phi1) + l2_ * std::cos(phi2);
  const double YC = l1_ * std::sin(phi1) + l2_ * std::sin(phi2);
  pos_.L0 = std::sqrt((XC - l5_ / 2.) * (XC - l5_ / 2.) + YC * YC);
  pos_.theta = -std::atan2(XC - l5_ / 2., YC);
}

void VMC::leg_spd(double dphi1, double dphi4)
{
  const double length_rate = J_[0][0] * dphi1 + J_[0][1] * dphi4;
  const double angle_rate = J_[1][0] * dphi1 + J_[1][1] * dphi4;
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

void VMC::leg_conv(double F, double Tp, double* T)
{
  // J^T * [F; Tp]
  T[0] = J_[0][0] * F + J_[1][0] * Tp;
  T[1] = J_[0][1] * F + J_[1][1] * Tp;
}

void VMC::calc_jacobian(double phi1, double phi4)
{
  phi1_ = phi1;
  phi4_ = phi4;

  const double YD = l4_ * std::sin(phi4);
  const double YB = l1_ * std::sin(phi1);
  const double XD = l5_ + l4_ * std::cos(phi4);
  const double XB = l1_ * std::cos(phi1);
  const double lBD = std::sqrt((XD - XB) * (XD - XB) + (YD - YB) * (YD - YB));
  const double A0 = 2. * l2_ * (XD - XB);
  const double B0 = 2. * l2_ * (YD - YB);
  const double C0 = l2_ * l2_ + lBD * lBD - l3_ * l3_;
  const double phi2 = 2. * std::atan2(B0 + std::sqrt(A0 * A0 + B0 * B0 - C0 * C0), A0 + C0);
  const double phi3 = std::atan2(YB - YD + l2_ * std::sin(phi2), XB - XD + l2_ * std::cos(phi2));
  const double XC = l1_ * std::cos(phi1) + l2_ * std::cos(phi2);
  const double YC = l1_ * std::sin(phi1) + l2_ * std::sin(phi2);
  const double L0 = std::sqrt((XC - l5_ / 2.) * (XC - l5_ / 2.) + YC * YC);
  const double phi0 = std::atan2(YC, XC - l5_ / 2.);
  const double s32 = std::sin(phi3 - phi2);

  J_[0][0] = (l1_ * std::sin(phi0 - phi3) * std::sin(phi1 - phi2)) / s32;
  J_[0][1] = (l4_ * std::sin(phi0 - phi2) * std::sin(phi3 - phi4)) / s32;
  J_[1][0] = (l1_ * std::cos(phi0 - phi3) * std::sin(phi1 - phi2)) / (L0 * s32);
  J_[1][1] = (l4_ * std::cos(phi0 - phi2) * std::sin(phi3 - phi4)) / (L0 * s32);
}

Eigen::Matrix2d VMC::jacobian() const
{
  Eigen::Matrix2d result;
  result << J_[0][0], J_[0][1], J_[1][0], J_[1][1];
  return result;
}

bool VMC::solveVirtualForce(double tau1, double tau2, LegForce& out, double min_rcond) const
{
  return solveVirtualForce(jacobian(), l1_ + l2_, Eigen::Vector2d(tau1, tau2), out, min_rcond);
}

bool VMC::solveVirtualForce(const Eigen::Matrix2d& jacobian, double length_scale,
                            const Eigen::Vector2d& torque, LegForce& out, double min_rcond)
{
  if (!jacobian.allFinite() || !torque.allFinite() || !(length_scale > 0.) ||
      !std::isfinite(length_scale) || !(min_rcond > 0. && min_rcond <= 1.))
    return false;
  Eigen::Matrix2d scaled = jacobian;
  scaled.row(0) /= length_scale;
  const double determinant = scaled(0, 0) * scaled(1, 1) - scaled(0, 1) * scaled(1, 0);
  const double trace = scaled.squaredNorm();
  const double discriminant = std::max(0., trace * trace - 4. * determinant * determinant);
  const double denominator = trace + std::sqrt(discriminant);
  if (!(denominator > 0.) || 2. * std::abs(determinant) / denominator < min_rcond)
    return false;
  const double det = jacobian(0, 0) * jacobian(1, 1) - jacobian(0, 1) * jacobian(1, 0);
  const LegForce solved{ (jacobian(1, 1) * torque[0] - jacobian(1, 0) * torque[1]) / det,
                         (-jacobian(0, 1) * torque[0] + jacobian(0, 0) * torque[1]) / det };
  if (!std::isfinite(solved.F) || !std::isfinite(solved.Tp))
    return false;
  out = solved;
  return true;
}
}  // namespace rm_chassis_controllers
