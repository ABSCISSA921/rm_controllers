#pragma once

#include <Eigen/Core>
#include <array>
#include <limits>

namespace rm_chassis_controllers
{
enum class ContactState
{
  UNKNOWN,
  CONTACT,
  AIRBORNE
};

struct LegContactEstimate
{
  double force{ std::numeric_limits<double>::quiet_NaN() };
  double force_raw{ std::numeric_limits<double>::quiet_NaN() };
  double inertial_force_raw{ std::numeric_limits<double>::quiet_NaN() };
  // World-z specific accelerations (m/s^2), retained for offline model checks.
  double wheel_specific_force_z{ std::numeric_limits<double>::quiet_NaN() };
  double hip_specific_force_z{ std::numeric_limits<double>::quiet_NaN() };
  bool valid{ false }, airborne_candidate{ false }, contact_candidate{ false }, filter_reset{ false };
  ContactState state{ ContactState::UNKNOWN };
};

struct ContactEstimate
{
  double sample_time{ std::numeric_limits<double>::quiet_NaN() }, available_time{ 0. };
  std::array<LegContactEstimate, 2> legs;
};

// Observes wheel support only. No ROS, hardware access, mode changes, or command writes.
class ContactEstimator
{
public:
  struct Params
  {
    Eigen::Vector2d effective_inertia_mass{ Eigen::Vector2d::Zero() };
    // Equivalent link contribution: static gravity plus the carrier acceleration.
    // It multiplies hip specific acceleration, never a constant +m*g in free fall.
    Eigen::Vector2d link_gravity_mass{ Eigen::Vector2d::Zero() };
    Eigen::Vector3d imu_position_base{ Eigen::Vector3d::Zero() };
    std::array<Eigen::Vector3d, 2> virtual_hip_base{ { Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero() } };
    double length_scale{ 0. }, length_min{ 0.06 }, length_max{ 0.38 }, min_jacobian_rcond{ 1e-3 };
    double filter_tau{ 0. }, warmup_time{ 0.012 }, max_sample_gap{ 0.005 }, alignment_tolerance{ 4e-4 };
    double airborne_force{ 0. }, contact_force{ 0. }, airborne_dwell{ 0. }, contact_dwell{ 0. };
  };

  struct LegInput
  {
    double length{ 0. }, angle{ 0. }, length_rate{ 0. }, angle_rate{ 0. }, spring_force{ 0. };
    Eigen::Matrix2d jacobian{ Eigen::Matrix2d::Zero() };
    Eigen::Vector2d effort{ Eigen::Vector2d::Zero() };
    bool valid{ false };
  };

  struct Input
  {
    double time{ 0. }, effort_time{ 0. }, acceleration_time{ 0. };
    Eigen::Matrix3d rotation_world_base{ Eigen::Matrix3d::Identity() };
    Eigen::Vector3d angular_velocity_base{ Eigen::Vector3d::Zero() };
    Eigen::Vector3d specific_force_base{ Eigen::Vector3d::Zero() };
    std::array<LegInput, 2> legs;
  };

  bool configure(const Params& params);
  void reset();
  ContactEstimate update(const Input& input);

private:
  struct LegHistory
  {
    bool initialized{ false };
    bool air_candidate{ false }, contact_candidate{ false };
    double load{ 0. }, inertia{ 0. }, age{ 0. }, air_time{ 0. }, contact_time{ 0. };
    ContactState state{ ContactState::UNKNOWN };
  };
  Params params_;
  bool configured_{ false };
  int samples_{ 0 };
  std::array<Input, 3> samples_history_;
  std::array<LegHistory, 2> legs_history_;
};
}  // namespace rm_chassis_controllers
