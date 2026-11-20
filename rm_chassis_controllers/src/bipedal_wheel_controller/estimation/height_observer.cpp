#include "bipedal_wheel_controller/estimation/height_observer.h"

namespace rm_chassis_controllers
{
void HeightObserver::configure(const HeightObserverSettings& settings)
{
  settings_ = settings;
  reset();
}

void HeightObserver::reset()
{
  initialized_ = false;
  output_ = Output{};
}

Eigen::Matrix3d HeightObserver::transition(double dt)
{
  Eigen::Matrix3d a = Eigen::Matrix3d::Identity();
  a(0, 1) = dt;
  a(0, 2) = -.5 * dt * dt;
  a(1, 2) = -dt;
  return a;
}

Eigen::Matrix3d HeightObserver::processCovariance(double dt, double qa, double qb)
{
  const double h2 = dt * dt, h3 = h2 * dt, h4 = h3 * dt, h5 = h4 * dt;
  Eigen::Matrix3d q;
  q << qa * h3 / 3. + qb * h5 / 20., qa * h2 / 2. + qb * h4 / 8., -qb * h3 / 6.,
       qa * h2 / 2. + qb * h4 / 8., qa * dt + qb * h3 / 3., -qb * h2 / 2.,
       -qb * h3 / 6., -qb * h2 / 2., qb * dt;
  return q;
}

HeightObserver::Output HeightObserver::update(double dt, const Eigen::Matrix3d& rotation,
    const Eigen::Vector3d& gyro, const Eigen::Vector3d& specific_force, const Eigen::Vector3d& imu_position,
    double height, double velocity)
{
  const double offset = (rotation * imu_position).z();
  const double offset_velocity = (rotation * gyro.cross(imu_position)).z();
  const double measurement = height + offset;
  const double variance = settings_.geometry_stddev * settings_.geometry_stddev;
  if (!initialized_)
  {
    state_ << measurement, velocity + offset_velocity, 0.;
    covariance_.setZero();
    covariance_.diagonal() << variance, settings_.initial_velocity_stddev * settings_.initial_velocity_stddev,
                             settings_.initial_bias_stddev * settings_.initial_bias_stddev;
    initialized_ = true;
  }
  else
  {
    const Eigen::Matrix3d& acceleration_rotation = settings_.acceleration_lagged ? previous_rotation_ : rotation;
    output_.acceleration = (acceleration_rotation * specific_force).z() - 9.81;
    const Eigen::Matrix3d a = transition(dt);
    const Eigen::Vector3d input(.5 * dt * dt, dt, 0.);
    const Eigen::Vector3d predicted = a * state_ + input * output_.acceleration;
    const Eigen::Matrix3d predicted_covariance =
        a * covariance_ * a.transpose() + processCovariance(dt, settings_.acceleration_density, settings_.bias_density);
    output_.innovation = measurement - predicted[0];
    const Eigen::Vector3d gain = predicted_covariance.col(0) / (predicted_covariance(0, 0) + variance);
    state_ = predicted + gain * output_.innovation;
    Eigen::Matrix3d residual = Eigen::Matrix3d::Identity();
    residual.col(0) -= gain;
    covariance_ = residual * predicted_covariance * residual.transpose() + variance * gain * gain.transpose();
  }
  previous_rotation_ = rotation;
  output_.height = state_[0] - offset;
  output_.velocity = state_[1] - offset_velocity;
  output_.bias = state_[2];
  return output_;
}
}  // namespace rm_chassis_controllers
