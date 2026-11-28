#include "bipedal_wheel_controller/estimation/velocity_kf.h"
#include <Eigen/Cholesky>
#include <Eigen/Geometry>
#include <cmath>
namespace rm_chassis_controllers
{
void VelocityKalmanFilter::configure(const Params& params) { params_ = params; reset(); }
void VelocityKalmanFilter::reset()
{
  initialized_ = previous_velocity_ = previous_acceleration_ = false;
  prediction_age_ = 0.;
}
void VelocityKalmanFilter::update(const Input& input, Output& output)
{
  const Eigen::Vector3d point_velocity = input.rotation_world_base *
      (input.angular_velocity_base.cross(input.imu_position_base - input.wheel_midpoint_base) -
       input.wheel_midpoint_rate_base);
  const Eigen::Vector3d forward(std::cos(input.yaw), std::sin(input.yaw), 0.);
  const Eigen::Vector3d lateral(-std::sin(input.yaw), std::cos(input.yaw), 0.);
  const Eigen::Vector3d acceleration = input.rotation_world_base * input.specific_force_base + Eigen::Vector3d(0., 0., -9.81);
  const double point_forward = forward.dot(point_velocity), point_lateral = lateral.dot(point_velocity);
  const bool point_valid = std::isfinite(point_forward) && std::isfinite(point_lateral);
  const bool velocity_valid = input.use_velocity && point_valid && std::isfinite(input.kinematic_velocity);
  const bool acceleration_valid = input.use_acceleration && point_valid && acceleration.allFinite();
  const Eigen::Vector2d raw(input.kinematic_velocity + point_forward,
                            forward.dot(acceleration) + input.yaw_rate * point_lateral);
  if (!initialized_ && !velocity_valid)
  {
    output = Output{}; // An air-spinning wheel cannot supply the missing absolute velocity history.
    return;
  }
  Eigen::Vector2d observation = observation_;
  const double beta_v = -std::expm1(-input.dt / params_.velocity_filter_tau);
  const double beta_a = -std::expm1(-input.dt / params_.acceleration_filter_tau);
  if (velocity_valid)
    observation[0] = initialized_ && previous_velocity_ ? observation_[0] + beta_v * (raw[0] - observation_[0]) : raw[0];
  if (acceleration_valid)
    observation[1] = initialized_ && previous_acceleration_ ? observation_[1] + beta_a * (raw[1] - observation_[1]) : raw[1];
  const double point_filtered = !initialized_ ? point_forward :
      (point_valid ? point_velocity_filtered_ + beta_v * (point_forward - point_velocity_filtered_) : point_velocity_filtered_);
  Eigen::Matrix2d measurement_covariance = Eigen::Matrix2d::Zero();
  measurement_covariance.diagonal() << std::pow(params_.velocity_stddev, 2), std::pow(params_.acceleration_stddev, 2);
  Eigen::Vector2d state = observation;
  Eigen::Matrix2d covariance = measurement_covariance;
  if (!initialized_ && !acceleration_valid) state[1] = 0.;
  if (initialized_)
  {
    const double dt = input.dt;
    Eigen::Matrix2d transition;
    transition << 1., dt, 0., 1.;
    Eigen::Matrix2d process_covariance;
    process_covariance << dt * dt * dt / 3., dt * dt / 2., dt * dt / 2., dt;
    process_covariance *= params_.jerk_density;
    process_covariance(0, 0) += params_.velocity_process_density * dt;
    state = transition * state_;
    covariance = transition * covariance_ * transition.transpose() + process_covariance;
    if (velocity_valid && acceleration_valid)
    {
      // Preserve the existing ground update, including its covariance convention.
      const Eigen::Matrix2d innovation_covariance = covariance + measurement_covariance;
      const Eigen::LDLT<Eigen::Matrix2d> factor(innovation_covariance);
      const Eigen::Matrix2d gain = factor.solve(covariance.transpose()).transpose();
      state += gain * (observation - state);
      const Eigen::Matrix2d residual = Eigen::Matrix2d::Identity() - gain;
      covariance = residual * covariance * residual.transpose() + gain * measurement_covariance * gain.transpose();
    }
    else if (velocity_valid || acceleration_valid)
    {
      const int row = velocity_valid ? 0 : 1;
      const double variance = measurement_covariance(row, row);
      const Eigen::Vector2d gain = covariance.col(row) / (covariance(row, row) + variance);
      state += gain * (observation[row] - state[row]);
      Eigen::Matrix2d residual = Eigen::Matrix2d::Identity();
      residual.col(row) -= gain;
      covariance = residual * covariance * residual.transpose() + variance * gain * gain.transpose();
    }
  }
  prediction_age_ = acceleration_valid ? 0. : prediction_age_ + input.dt;
  output.velocity = state[0] - point_filtered;
  output.valid = std::isfinite(output.velocity) && point_valid && prediction_age_ <= params_.max_prediction_time;
  state_ = state; covariance_ = covariance; observation_ = observation;
  point_velocity_filtered_ = point_filtered;
  initialized_ = true;
  previous_velocity_ = velocity_valid;
  previous_acceleration_ = acceleration_valid;
}
}  // namespace rm_chassis_controllers
