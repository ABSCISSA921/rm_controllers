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

// 5-phase slim real-robot jump state machine and closed-form torque allocator.
class JumpStateMachine
{
public:
  struct Command
  {
    double time{ 0.0 };
    bool request{ false }, ready{ false }, blocked{ false }, ground_allowed{ false };
    double velocity{ 0.0 }, yaw_rate{ 0.0 }, ordinary_length{ 0.15 }, wheel_radius{ 0.06 };
    double normal_gravity{ 125.0 }, normal_leg_kp{ 700.0 }, normal_leg_ki{ 80.0 }, normal_leg_kd{ 55.0 };
    double normal_leg_imax{ 10.0 }, normal_leg_imin{ -10.0 }, normal_leg_integral{ 0.0 }, roll_force{ 0.0 };
    Eigen::Vector2d preload_pid_force{ Eigen::Vector2d::Zero() };  // From Normal's existing leg PIDs.
    Eigen::Vector2d turning_force{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d mech_angle{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d filtered_world_rate{ Eigen::Vector2d::Zero() };
    Eigen::Vector4d leg_dq{ Eigen::Vector4d::Zero() };
    Eigen::Vector2d wheel_dq{ Eigen::Vector2d::Zero() };
    State10 equilibrium{ State10::Zero() };
  };

  struct Decision
  {
    JumpPhase phase{ JumpPhase::IDLE };
    bool active{ false };
    bool was_air{ false };
    bool ground_control{ false };
    bool integrate_position{ false };
    bool landing_active{ false };
    bool entered_landing{ false };
    bool returned_idle{ false };
    double v_ref{ 0.0 };
    // Current-cycle references, generated before posture routing and force control.
    Eigen::Vector2d length_ref{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d dlength_ref{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d theta_ref{ Eigen::Vector2d::Zero() };
    double landing_blend{ 0.0 };
    double integral{ 0.0 };
  };

  struct Output
  {
    Eigen::Vector2d motor_force{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d tp{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d tw{ Eigen::Vector2d::Zero() };
    Eigen::Vector4d leg_tau{ Eigen::Vector4d::Zero() };
  };

  explicit JumpStateMachine(const JumpParams& params = JumpParams()) : params_(params) {}
  void configure(const JumpParams& params) { params_ = params; }
  void reset(bool request_level);
  Decision stepPhase(const ChassisState& state, const Command& cmd);
  Output computeCommand(const ChassisState& state, const Command& cmd, const Decision& decision, const Input4& lqr_u,
                        const std::array<Eigen::Matrix2d, 2>& jacobians, const Eigen::Vector2d& spring_forces);

  bool active() const { return phase_ != JumpPhase::IDLE; }
  JumpPhase phase() const { return phase_; }
  static const char* phaseName(JumpPhase phase);

  static JumpAllocation allocateLeg(const Eigen::Matrix2d& jacobian, double spring_force, double desired_total_force,
                                    double desired_tp, const Eigen::Vector2d& raw_dq,
                                    const Eigen::Vector2d* joint_cap_override = nullptr);

private:
  JumpParams params_;
  JumpPhase phase_{ JumpPhase::IDLE };
  bool previous_request_{ false };
  bool was_air_{ false };
  bool airborne_confirmed_{ false };
  bool air_extending_{ false };
  double phase_time_{ 0.0 };
  double air_time_{ 0.0 };
  double length_start_time_{ 0.0 };
  double next_request_time_{ -1e9 };
  double integral_{ 0.0 };
  double air_speed_{ 0.0 };
  double air_pitch_comp_{ 0.0 };
  Eigen::Vector2d prev_tp_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d prev_F_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d prev_length_ref_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d length_start_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d release_F_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d air_pose_{ Eigen::Vector2d::Zero() };
};
}  // namespace rm_chassis_controllers
