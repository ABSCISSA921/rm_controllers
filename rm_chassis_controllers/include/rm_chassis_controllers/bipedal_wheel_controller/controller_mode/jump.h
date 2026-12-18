#pragma once

#include "bipedal_wheel_controller/definitions.h"
#include <array>

namespace rm_chassis_controllers
{
enum class JumpPhase
{
  IDLE,
  PRELOAD,
  DRIVE,
  AIRBORNE,
  LANDING
};

struct JumpAllocation
{
  Eigen::Vector2d tau{ Eigen::Vector2d::Zero() };
  double motor_force{ 0.0 };
  double tp{ 0.0 };
};

// 5-phase bipedal jump state machine and closed-form torque allocator.
class JumpStateMachine
{
public:
  struct StepInput
  {
    double time{ 0.0 };
    bool request{ false }, ready{ false }, blocked{ false }, ground_allowed{ false };
    double velocity{ 0.0 }, ordinary_length{ 0.15 };
    Eigen::Vector2d eq_theta{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d filtered_world_rate{ Eigen::Vector2d::Zero() };
    double normal_gravity{ 125.0 };
    double normal_leg_imin{ -10.0 }, normal_leg_imax{ 10.0 }, normal_leg_integral{ 0.0 };
  };

  struct ControlInput
  {
    double normal_gravity{ 125.0 };
    double normal_leg_kp{ 700.0 }, normal_leg_ki{ 80.0 }, normal_leg_kd{ 55.0 };
    double normal_leg_imin{ -10.0 }, normal_leg_imax{ 10.0 };
    double roll_force{ 0.0 };
    Eigen::Vector2d preload_pid_force{ Eigen::Vector2d::Zero() };  // From Normal's existing leg PIDs.
    Eigen::Vector2d turning_force{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d mech_angle{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d filtered_world_rate{ Eigen::Vector2d::Zero() };
    Eigen::Vector4d leg_dq{ Eigen::Vector4d::Zero() };
    Eigen::Vector2d wheel_dq{ Eigen::Vector2d::Zero() };
    Input4 lqr_u{ Input4::Zero() };
    std::array<Eigen::Matrix2d, 2> jacobians{ Eigen::Matrix2d::Identity(), Eigen::Matrix2d::Identity() };
    Eigen::Vector2d spring_forces{ Eigen::Vector2d::Zero() };
  };

  struct Decision
  {
    JumpPhase phase{ JumpPhase::IDLE };
    bool was_air{ false };
    bool ground_control{ false };
    bool entered_landing{ false };
    bool returned_idle{ false };
    double v_ref{ 0.0 };
    double preload_kp{ 0.0 };                                // Additional proportional gain for both leg PIDs [N/m].
    double theta_rate_ref{ 0.0 }, wheel_feedforward{ 0.0 };  // Common PRELOAD references.
    Eigen::Vector2d length_ref{ Eigen::Vector2d::Zero() };
    double integral{ 0.0 };

    bool active() const { return phase != JumpPhase::IDLE; }
    bool integratePosition() const { return phase == JumpPhase::PRELOAD || phase == JumpPhase::LANDING; }
  };

  struct Output
  {
    Eigen::Vector2d motor_force{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d tp{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d tw{ Eigen::Vector2d::Zero() };
    Eigen::Vector4d leg_tau{ Eigen::Vector4d::Zero() };
  };

  explicit JumpStateMachine(const JumpParams& params = JumpParams());
  void configure(const JumpParams& params);
  void reset(bool request_level);
  Decision stepPhase(const ChassisState& state, const StepInput& in, const PhysicalModel& model);
  Output computeCommand(const ChassisState& state, const ControlInput& in, const PhysicalModel& model);

  bool active() const { return phase_ != JumpPhase::IDLE; }
  JumpPhase phase() const { return phase_; }
  const Eigen::Vector2d& dlengthRef() const { return dlength_ref_; }
  const Eigen::Vector2d& thetaRef() const { return theta_ref_; }  // World-frame leg angles in all phases.
  static const char* phaseName(JumpPhase phase);

  static JumpAllocation allocateLeg(const Eigen::Matrix2d& jacobian, double spring_force, double desired_total_force,
                                    double desired_tp, const Eigen::Vector2d& raw_dq);

private:
  void clearFlightState();
  void planPreload(const ChassisState& state, const StepInput& in, const Eigen::Vector2d& theta);
  void advancePreload(const ChassisState& state, const StepInput& in, const PhysicalModel& model, Decision& out);

  struct Preload
  {
    double duration{ 0.0 }, theta_start{ 0.0 }, theta_target{ 0.0 }, theta_span{ 0.0 };
    double hip_velocity{ 0.0 }, drive_velocity{ 0.0 }, drive_offset{ 0.0 };
    Eigen::Vector2d axial_feedforward{ Eigen::Vector2d::Zero() };
  } preload_;

  JumpParams params_;
  bool params_valid_{ false };
  JumpPhase phase_{ JumpPhase::IDLE };
  bool previous_request_{ false };
  bool drive_loaded_{ false };
  bool was_air_{ false };
  bool air_extending_{ false };
  double phase_time_{ 0.0 };
  double air_time_{ 0.0 };
  double length_start_time_{ 0.0 };
  double next_request_time_{ -1e9 };
  double integral_{ 0.0 };
  double air_speed_{ 0.0 };
  double landing_blend_{ 0.0 };
  Eigen::Vector2d prev_tp_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d length_ref_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d dlength_ref_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d theta_ref_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d length_start_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d release_F_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d air_theta_start_{ Eigen::Vector2d::Zero() };
};
}  // namespace rm_chassis_controllers
