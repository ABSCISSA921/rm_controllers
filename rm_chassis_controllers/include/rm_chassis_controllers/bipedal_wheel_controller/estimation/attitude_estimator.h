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
    bool enabled{ true };
    double accel_gain_rate{ 0.24 };       // 1/s
    double accel_error_low{ 0.3 };        // |norm(a)-g|/g ramp start
    double accel_error_high{ 0.5 };       // |norm(a)-g|/g cutoff
    double yaw_accel_gate_low{ 2.0 };     // rad/s^2
    double yaw_accel_gate_high{ 5.0 };    // rad/s^2
    double yaw_accel_filter_tau{ 0.02 };  // s
    bool has_centripetal_radius_x{ false };
    double centripetal_radius_x{ 0. };    // optional override for imu_position_base.x()
  };

  struct Input
  {
    Eigen::Quaterniond measured_world_base;
    Eigen::Vector3d angular_velocity_base;
    Eigen::Vector3d specific_force_base;
    Eigen::Vector3d imu_position_base;
    double gravity;
    double dt;
  };

  void configure(const Params& params);
  void reset();
  Eigen::Quaterniond update(const Input& input);

private:
  Params params_;
  bool initialized_{ false };
  Eigen::Quaterniond orientation_{ Eigen::Quaterniond::Identity() };
  double yaw_rate_filtered_{ 0. };
  double yaw_accel_filtered_{ 0. };
};
}  // namespace rm_chassis_controllers
