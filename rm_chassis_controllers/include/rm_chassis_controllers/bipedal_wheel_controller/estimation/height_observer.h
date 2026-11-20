#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace rm_chassis_controllers
{
struct HeightObserverSettings
{
  bool enabled{false};
  double acceleration_density{1e-6}; // Continuous effective acceleration density, m^2/s^3.
  double bias_density{4e-8};         // Acceleration bias random walk, m^2/s^5.
  double geometry_stddev{.001};     // Local kinematic position uncertainty, m; not its unknown constant offset.
  double initial_velocity_stddev{.2}, initial_bias_stddev{.1};
  bool acceleration_lagged{true};  // Current MuJoCo: accel belongs to the previous physical acc stage.
};

// World-vertical state at the IMU point: [z_I, v_I, effective a_z bias].
// Kinematic height anchors position; an unknown constant geometric offset remains unobservable.
class HeightObserver
{
public:
  struct Output
  {
    double height{0.}, velocity{0.}, bias{0.}, innovation{0.}, acceleration{0.};
  };
  void configure(const HeightObserverSettings& settings);
  void reset();
  Output update(double dt, const Eigen::Matrix3d& rotation_world_base, const Eigen::Vector3d& gyro_base,
                const Eigen::Vector3d& specific_force_at_imu_base, const Eigen::Vector3d& imu_position_base,
                double geometric_base_height, double geometric_base_velocity);
  static Eigen::Matrix3d transition(double dt);
  static Eigen::Matrix3d processCovariance(double dt, double acceleration_density, double bias_density);
  const Output& output() const { return output_; }
  const Eigen::Vector3d& state() const { return state_; }
  const Eigen::Matrix3d& covariance() const { return covariance_; }

private:
  HeightObserverSettings settings_;
  Eigen::Vector3d state_{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d covariance_{Eigen::Matrix3d::Zero()}, previous_rotation_{Eigen::Matrix3d::Identity()};
  bool initialized_{false};
  Output output_;
};
}  // namespace rm_chassis_controllers
