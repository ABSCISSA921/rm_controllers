#pragma once

#include "bipedal_wheel_controller/definitions.h"

#include <array>
#include <cstddef>
#include <limits>

namespace rm_chassis_controllers
{
struct JumpParams
{
  static constexpr double kUnset = std::numeric_limits<double>::quiet_NaN();

  // Switch & cadence (1)
  double cooldown{ kUnset };

  // Takeoff (11)
  double preload_length{ kUnset };
  double thrust_force{ kUnset };
  double thrust_length{ kUnset };
  double drive_force_ramp{ kUnset };
  double drive_kp{ kUnset };
  double drive_kd{ kUnset };
  double drive_pitch_target{ kUnset };
  double drive_rate_target{ kUnset };
  double theta_eq_launch_max{ kUnset };
  double preload_tilt_wait_max{ kUnset };
  double cone_exit_angle{ kUnset };

  // Airborne (16)
  double release_time{ kUnset };
  double min_air_time{ kUnset };
  double tuck_length{ kUnset };
  double air_tuck_time{ kUnset };
  double air_extend{ kUnset };
  double air_extend_start{ kUnset };
  double air_extend_time{ kUnset };
  double air_kp{ kUnset };
  double air_kd{ kUnset };
  double air_theta{ kUnset };
  double air_theta_vel_gain{ kUnset };
  double air_theta_time{ kUnset };
  double air_theta_kp{ kUnset };
  double air_theta_kd{ kUnset };
  double air_body_kd{ kUnset };
  double air_wheel_kp{ kUnset };

  // Landing (7)
  double landing_hold{ kUnset };
  double landing_v_hold{ kUnset };
  double landing_v_blend{ kUnset };
  double landing_kp_init{ kUnset };
  double landing_kd{ kUnset };
  double landing_shrink_time{ kUnset };
  double landing_pitch_kd{ kUnset };

  // Hardware & framework invariants
  static constexpr double kContactMaxAge = 0.01;
  static constexpr double kMotorTorqueMax = 46.0;
  static constexpr double kMotorTorqueHighSpeed = 27.0;
  static constexpr double kMotorDerateSpeedStart = 2.0;
  static constexpr double kMotorDerateSpeedEnd = 10.5;
  static constexpr double kWheelTorqueLimit = 3.58;
  static constexpr double kSwingTorqueLimit = 12.0;
  static constexpr double kAxialForceMin = -450.0;
  static constexpr double kAxialForceMax = 600.0;

  enum class FieldRule
  {
    POSITIVE,
    NON_NEGATIVE,
    FINITE
  };

  struct FieldSpec
  {
    const char* name;
    double JumpParams::*member;
    FieldRule rule;
  };

  static constexpr std::size_t kFieldCount = 35;
  static const std::array<FieldSpec, kFieldCount>& fields();
  bool valid() const;
};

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
  struct LegPidParams
  {
    double kp{ 700.0 };
    double ki{ 80.0 };
    double kd{ 55.0 };
    double imin{ -10.0 };
    double imax{ 10.0 };
  };

  struct CommonInput
  {
    double velocity{ 0.0 };
    double normal_gravity{ 125.0 };
    LegPidParams normal_leg;
    Eigen::Vector2d eq_theta{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d mech_angle{ Eigen::Vector2d::Zero() };
  };

  struct StepInput
  {
    double time{ 0.0 };
    bool trigger{ false };
    double ordinary_length{ 0.15 };
    double normal_leg_integral{ 0.0 };
  };

  struct ControlInput
  {
    double wheel_radius{ 0.06 };
    double roll_force{ 0.0 };
    Eigen::Vector2d preload_pid_force{ Eigen::Vector2d::Zero() };  // From Normal's existing leg PIDs.
    Eigen::Vector2d turning_force{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d filtered_world_rate{ Eigen::Vector2d::Zero() };
    Eigen::Vector4d leg_dq{ Eigen::Vector4d::Zero() };
    Eigen::Vector2d wheel_dq{ Eigen::Vector2d::Zero() };
    Input4 lqr_u{ Input4::Zero() };
    std::array<Eigen::Matrix2d, 2> jacobians{{ Eigen::Matrix2d::Identity(), Eigen::Matrix2d::Identity() }};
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
  void reset();
  Decision stepPhase(const ChassisState& state, const CommonInput& common, const StepInput& in);
  Output computeCommand(const ChassisState& state, const CommonInput& common, const ControlInput& in);

  bool active() const { return stage_ != Stage::IDLE; }
  JumpPhase phase() const { return publicPhase(stage_); }
  const Eigen::Vector2d& dlengthRef() const { return dlength_ref_; }
  const Eigen::Vector2d& thetaRef() const { return theta_ref_; }
  static const char* phaseName(JumpPhase phase);

  static JumpAllocation allocateLeg(const Eigen::Matrix2d& jacobian, double spring_force, double desired_total_force,
                                    double desired_tp, const Eigen::Vector2d& raw_dq);

private:
  enum class Stage
  {
    IDLE,
    PRELOAD,
    DRIVE,
    AIR_RELEASE,
    AIR_TUCK,
    AIR_EXTEND,
    LAND_AIR,
    LAND_ABORT
  };

  struct ContactSummary
  {
    bool both_contact{ false };
    bool both_air{ false };
    bool any_contact{ false };
    bool any_air_candidate{ false };
    bool any_contact_candidate{ false };
  };

  struct PhaseCommand
  {
    Eigen::Vector2d force{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d tp{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d tw{ Eigen::Vector2d::Zero() };
  };

  static JumpPhase publicPhase(Stage stage);
  static bool isConfirmedAir(Stage stage);
  static bool wasAir(Stage stage);
  static ContactSummary summarizeContact(const ChassisState& state, double time);
  bool canStart(const ChassisState& state, const ContactSummary& contact) const;
  Eigen::Vector2d computePreloadLength(const ChassisState& state) const;
  void enterPreload(const CommonInput& common);
  void enterDrive(const ChassisState& state);
  void enterAirborne();
  void enterLanding(bool landed_from_air, const CommonInput& common, const StepInput& in, Decision& out);
  void enterIdle(Decision& out);
  void advancePhase(const ChassisState& state, const CommonInput& common, const StepInput& in,
                    const ContactSummary& contact, const Eigen::Vector2d& preload_target, Decision& out);
  void updateReferences(const ChassisState& state, const CommonInput& common, const StepInput& in,
                        const Eigen::Vector2d& preload_target, Decision& out);

  PhaseCommand computePreloadCommand(const CommonInput& common, const ControlInput& in) const;
  PhaseCommand computeDriveCommand(const ChassisState& state, const CommonInput& common, const ControlInput& in) const;
  PhaseCommand computeAirborneCommand(const ChassisState& state, const CommonInput& common,
                                      const ControlInput& in) const;
  PhaseCommand computeLandingCommand(const ChassisState& state, const CommonInput& common, const ControlInput& in);

  JumpParams params_;
  bool params_valid_{ false };
  Stage stage_{ Stage::IDLE };
  double phase_time_{ 0.0 };
  double air_time_{ 0.0 };
  double length_start_time_{ 0.0 };
  double integral_{ 0.0 };
  double air_speed_{ 0.0 };
  double air_pitch_comp_{ 0.0 };
  double landing_blend_{ 0.0 };
  Eigen::Vector2d prev_tp_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d prev_force_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d length_ref_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d dlength_ref_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d theta_ref_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d length_start_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d release_force_{ Eigen::Vector2d::Zero() };
  Eigen::Vector2d air_pose_{ Eigen::Vector2d::Zero() };
};
}  // namespace rm_chassis_controllers
