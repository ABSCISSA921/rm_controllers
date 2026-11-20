#pragma once

#include "bipedal_wheel_controller/estimation/height_observer.h"
#include <Eigen/Cholesky>
#include <array>
#include <cstdint>

namespace rm_chassis_controllers
{
struct SupportMpcSettings
{
  bool enabled{false};
  double mass{28.1}, roll_inertia{1.5};
  double prediction_dt{.01};
  Eigen::Vector4d weights{1.62e6, 3.e4, 1.6e6, 2000.};
  double force_weight{1.}, common_force_change_weight{.1}, difference_force_change_weight{.1};
  double force_min{0.}, force_max{300.}, joint_torque_max{40.};
  HeightObserverSettings height_observer;
};

// Four-state local model [base height, height rate, Euler roll, body gyro p].
// Inputs are vertical components of the two axial VMC ports, not measured GRFs.
// Geometry, disturbances and the known Euler rate offset are frozen over a solve.
class SupportMpc
{
public:
  static constexpr int HORIZON = 20, VARIABLES = 2 * HORIZON;
  using Vector = Eigen::Matrix<double, VARIABLES, 1>;
  using Hessian = Eigen::Matrix<double, VARIABLES, VARIABLES>;
  using Prediction = Eigen::Matrix<double, 4, VARIABLES>;
  struct Input
  {
    Eigen::Vector4d state{Eigen::Vector4d::Zero()};
    Eigen::Vector4d affine{Eigen::Vector4d::Zero()}; // continuous derivative at the nominal force
    std::array<Eigen::Vector4d, HORIZON> reference;
    Eigen::Vector2d nominal{Eigen::Vector2d::Zero()};
    Eigen::Vector2d lower{Eigen::Vector2d::Zero()}, upper{Eigen::Vector2d::Zero()};
  };
  struct Stats
  {
    std::uint64_t calls{0}, failures{0}, constrained{0}, over_1ms{0};
    double total_us{0.}, max_us{0.}, max_kkt{0.};
    double update_total_us{0.}, update_max_us{0.};
    std::uint64_t update_calls{0}, update_over_1ms{0};
    int max_iterations{0};
  };
  struct Result
  {
    Eigen::Vector2d force{Eigen::Vector2d::Zero()};
    bool feasible{true}, converged{true};
    int iterations{0};
    double kkt{0.};
  };
  void configure(const SupportMpcSettings& settings, double track);
  void reset();
  void resetControl();
  Result solve(const Input& input);
  void recordUpdateTime(double microseconds);
  const Stats& stats() const { return stats_; }
  const Hessian& hessian() const { return hessian_; }
  const Vector& lastGradient() const { return gradient_; }
  const Vector& lastSolution() const { return solution_; }
  const Eigen::Matrix4d& terminalCost() const { return terminal_; }
  HeightObserver& heightObserver() { return height_observer_; }

private:
  SupportMpcSettings settings_;
  HeightObserver height_observer_;
  Eigen::Matrix4d transition_{Eigen::Matrix4d::Identity()}, terminal_{Eigen::Matrix4d::Zero()};
  Eigen::Matrix2d force_change_cost_{Eigen::Matrix2d::Zero()};
  std::array<Prediction, HORIZON> prediction_;
  Hessian hessian_{Hessian::Identity()};
  Eigen::LLT<Hessian> factor_;
  Vector gradient_{Vector::Zero()}, solution_{Vector::Zero()};
  Eigen::Vector2d previous_{Eigen::Vector2d::Zero()};
  bool initialized_{false};
  Stats stats_;
};
}  // namespace rm_chassis_controllers
