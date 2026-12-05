#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace rm_chassis_controllers
{
// Post-sensor complementary attitude filter operating in base_link frame.
// Compensates centripetal acceleration and gates spin-up/down transients via yaw acceleration.
class AttitudeEstimator
{
public:
  struct Params
  {
    // Required values are loaded from the controller YAML before configure().
    bool enabled;
    double accel_gain_rate;        // 1/s
    double accel_error_low;        // |norm(a)-g|/g ramp start
    double accel_error_high;       // |norm(a)-g|/g cutoff
    double accel_gate_filter_tau;  // s, slow LPF on accel_error gate
    double yaw_accel_gate_low;     // rad/s^2
    double yaw_accel_gate_high;    // rad/s^2
    double yaw_accel_filter_tau;   // s
    double spin_rate_low;          // rad/s, |yaw_rate| gain reduction start
    double spin_rate_high;         // rad/s, |yaw_rate| gain reduction end
    double spin_gain_scale;        // high-spin accel gain multiplier
  };

  struct Input
  {
    Eigen::Quaterniond measured_world_base;
    Eigen::Vector3d angular_velocity_base;
    Eigen::Vector3d specific_force_base;
    Eigen::Vector3d imu_position_base;  // Shared IMU model position supplied by the controller.
    double gravity;
    double dt;
  };

  void configure(const Params& params);
  void reset();
  Eigen::Quaterniond update(const Input& input);

private:
  Params params_{};
  bool initialized_{ false };
  Eigen::Quaterniond orientation_{ Eigen::Quaterniond::Identity() };
  double yaw_rate_filtered_{ 0. };
  double yaw_accel_filtered_{ 0. };
  double accel_gate_filtered_{ 1. };
};
}  // namespace rm_chassis_controllers
