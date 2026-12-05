#include "bipedal_wheel_controller/estimation/attitude_estimator.h"

#include <cmath>

namespace rm_chassis_controllers
{
namespace
{
double rampGate(double value, double low, double high)
{
  if (high <= low || value <= low)
  {
    return 1.;
  }
  if (value >= high)
  {
    return 0.;
  }
  return (high - value) / (high - low);
}
}  // namespace

void AttitudeEstimator::configure(const Params& params)
{
  params_ = params;
}

void AttitudeEstimator::reset()
{
  initialized_ = false;
  orientation_.setIdentity();
  yaw_rate_filtered_ = 0.;
  yaw_accel_filtered_ = 0.;
  accel_gate_filtered_ = 1.;
}

Eigen::Quaterniond AttitudeEstimator::update(const Input& input)
{
  if (!params_.enabled)
  {
    return input.measured_world_base.normalized();
  }

  const Eigen::Vector3d& omega = input.angular_velocity_base;
  const Eigen::Vector3d accel = input.specific_force_base - omega.cross(omega.cross(input.imu_position_base));
  const double accel_norm = accel.norm();
  if (!initialized_)
  {
    orientation_ = input.measured_world_base.normalized();
    yaw_rate_filtered_ = omega.z();
    yaw_accel_filtered_ = 0.;
    accel_gate_filtered_ = input.gravity > 0.
                               ? rampGate(std::abs(accel_norm - input.gravity) / input.gravity, params_.accel_error_low,
                                          params_.accel_error_high)
                               : 1.;
    initialized_ = true;
    return orientation_;
  }

  const double dt = input.dt;
  const double denom = params_.yaw_accel_filter_tau + dt;
  const double alpha = denom > 0. ? dt / denom : 1.;
  const double raw_yaw_accel = denom > 0. ? (omega.z() - yaw_rate_filtered_) / denom : 0.;
  yaw_rate_filtered_ += alpha * (omega.z() - yaw_rate_filtered_);
  yaw_accel_filtered_ += alpha * (raw_yaw_accel - yaw_accel_filtered_);

  const double omega_norm = omega.norm();
  const double angle = omega_norm * dt;
  Eigen::Quaterniond delta_q = Eigen::Quaterniond::Identity();
  if (angle > 1e-12)
  {
    delta_q = Eigen::Quaterniond(Eigen::AngleAxisd(angle, omega / omega_norm));
  }
  else
  {
    delta_q = Eigen::Quaterniond(1., 0.5 * omega.x() * dt, 0.5 * omega.y() * dt, 0.5 * omega.z() * dt).normalized();
  }
  const Eigen::Quaterniond predicted = (orientation_ * delta_q).normalized();

  double gain = 0.;
  if (params_.accel_gain_rate > 0. && accel_norm > 1e-6 && input.gravity > 0. && dt > 0.)
  {
    const double accel_error = std::abs(accel_norm - input.gravity) / input.gravity;
    const double raw_accel_gate = rampGate(accel_error, params_.accel_error_low, params_.accel_error_high);
    const double accel_gate_denom = params_.accel_gate_filter_tau + dt;
    const double accel_gate_alpha = accel_gate_denom > 0. ? dt / accel_gate_denom : 1.;
    accel_gate_filtered_ += accel_gate_alpha * (raw_accel_gate - accel_gate_filtered_);
    const double spin_blend = rampGate(std::abs(yaw_rate_filtered_), params_.spin_rate_low, params_.spin_rate_high);
    const double spin_scale = params_.spin_gain_scale + (1. - params_.spin_gain_scale) * spin_blend;
    const double gate =
        accel_gate_filtered_ *
        rampGate(std::abs(yaw_accel_filtered_), params_.yaw_accel_gate_low, params_.yaw_accel_gate_high);
    gain = -std::expm1(-params_.accel_gain_rate * spin_scale * dt) * gate;
  }

  if (gain > 0.)
  {
    const Eigen::Vector3d gravity_world = predicted * (accel / accel_norm);
    const double gx = gravity_world.x();
    const double gy = gravity_world.y();
    const double gz = gravity_world.z();
    Eigen::Quaterniond dq;
    if (gz >= 0.)
    {
      const double s = std::sqrt(2. * (gz + 1.));
      dq = Eigen::Quaterniond(0.5 * s, gy / s, -gx / s, 0.);
    }
    else
    {
      const double horiz = std::hypot(gx, gy);
      if (horiz > 1e-9)
      {
        const double half = 0.5 * std::atan2(horiz, gz);
        const double scale = std::sin(half) / horiz;
        dq = Eigen::Quaterniond(std::cos(half), gy * scale, -gx * scale, 0.);
      }
      else
      {
        dq = Eigen::Quaterniond(0., 1., 0., 0.);
      }
    }
    orientation_ = (Eigen::Quaterniond::Identity().slerp(gain, dq) * predicted).normalized();
  }
  else
  {
    orientation_ = predicted;
  }

  return orientation_;
}
}  // namespace rm_chassis_controllers
