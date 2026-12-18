#include "bipedal_wheel_controller/controller_mode/jump.h"

#include <algorithm>
#include <cmath>

namespace rm_chassis_controllers
{
constexpr double JumpParams::kUnset;
constexpr double JumpParams::kContactMaxAge, JumpParams::kMotorTorqueMax;
constexpr double JumpParams::kMotorTorqueHighSpeed, JumpParams::kMotorDerateSpeedStart, JumpParams::kMotorDerateSpeedEnd;
constexpr double JumpParams::kWheelTorqueLimit, JumpParams::kSwingTorqueLimit, JumpParams::kAxialForceMin;
constexpr double JumpParams::kAxialForceMax;
constexpr std::size_t JumpParams::kFieldCount;

namespace
{
// Leg geometry and posture clearance bounds [m] / [-].
constexpr double kLegLengthMin = 0.095;
constexpr double kLegLengthMax = 0.345;
constexpr double kPreloadLengthMin = 0.11;
constexpr double kPreloadLengthMax = 0.20;
constexpr double kTuckLengthMin = 0.11;
constexpr double kTuckLengthMax = 0.14;
constexpr double kBodyClearanceMin = 0.105;
constexpr double kBodyHalfLength = 0.25;
constexpr double kBodyHalfWidth = 0.155;
constexpr double kClearanceCosMin = 0.5;
constexpr double kGravityCosMin = 0.6;

// PRELOAD planning horizon, angular acceleration and usable stroke [s, rad/s^2, s, -].
constexpr double kPreloadTimeLimit = 0.100;
constexpr double kPreloadAngularAccel = 90.0;
constexpr double kPreloadTimeScale = 0.030;
constexpr double kStrokeFraction = 0.95;

// DRIVE thrust cone, leg sync, and wheel decoupling [s, -, N*m/rad, N*m*s/rad, N*m/(m/s), N*m].
constexpr double kDriveTimeout = 0.18;
constexpr double kConeFactor = 1.40;
constexpr double kConeSinMin = 1e-4;
constexpr double kDriveDiffKp = 18.0;
constexpr double kDriveDiffKd = 1.5;
constexpr double kDriveWheelThetaKp = 10.0;
constexpr double kDriveWheelThetaKd = 0.9;
constexpr double kDriveWheelVelKp = 0.8;
constexpr double kDriveResidualGain = 0.75;
constexpr double kDriveWheelYawLimit = 0.8;
constexpr double kDriveWheelTorqueLimit = 3.0;

// AIRBORNE limits and timeouts [N*m, N*m/s, s, rad].
constexpr double kAirTpLimit = 3.0;
constexpr double kAirTpSlew = 100.0;
constexpr double kFlightTimeout = 1.0;
constexpr double kAirWheelTorqueLimit = 1.0;
constexpr double kAirThetaMax = 0.22;
constexpr double kAirMechMax = 0.40;

// LANDING settle and ground torque slew [s, N*m/s].
constexpr double kAbortSettleTime = 0.25;
constexpr double kLandingMaxTimeout = 1.0;
constexpr double kGroundTpSlew = 400.0;

// Numerical tolerances.
constexpr double kEps = 1e-9;
constexpr double kSlopeEps = 1e-12;

const std::array<JumpParams::FieldSpec, JumpParams::kFieldCount> kJumpParamFields{{
    { "cooldown", &JumpParams::cooldown, JumpParams::FieldRule::POSITIVE },
    { "preload_length", &JumpParams::preload_length, JumpParams::FieldRule::POSITIVE },
    { "thrust_force", &JumpParams::thrust_force, JumpParams::FieldRule::POSITIVE },
    { "thrust_length", &JumpParams::thrust_length, JumpParams::FieldRule::POSITIVE },
    { "drive_force_ramp", &JumpParams::drive_force_ramp, JumpParams::FieldRule::POSITIVE },
    { "drive_kp", &JumpParams::drive_kp, JumpParams::FieldRule::POSITIVE },
    { "drive_kd", &JumpParams::drive_kd, JumpParams::FieldRule::POSITIVE },
    { "drive_momentum_gain", &JumpParams::drive_momentum_gain, JumpParams::FieldRule::NON_NEGATIVE },
    { "drive_pitch_target", &JumpParams::drive_pitch_target, JumpParams::FieldRule::FINITE },
    { "drive_rate_target", &JumpParams::drive_rate_target, JumpParams::FieldRule::FINITE },
    { "preload_max_time", &JumpParams::preload_max_time, JumpParams::FieldRule::POSITIVE },
    { "preload_speed", &JumpParams::preload_speed, JumpParams::FieldRule::POSITIVE },
    { "preload_tracking_kp", &JumpParams::preload_tracking_kp, JumpParams::FieldRule::NON_NEGATIVE },
    { "preload_angle_deadband", &JumpParams::preload_angle_deadband, JumpParams::FieldRule::NON_NEGATIVE },
    { "launch_theta_bias", &JumpParams::launch_theta_bias, JumpParams::FieldRule::FINITE },
    { "launch_coast_offset", &JumpParams::launch_coast_offset, JumpParams::FieldRule::FINITE },
    { "launch_sweep_gain", &JumpParams::launch_sweep_gain, JumpParams::FieldRule::NON_NEGATIVE },
    { "launch_velocity_gain", &JumpParams::launch_velocity_gain, JumpParams::FieldRule::NON_NEGATIVE },
    { "launch_pitch_gain", &JumpParams::launch_pitch_gain, JumpParams::FieldRule::NON_NEGATIVE },
    { "theta_eq_launch_max", &JumpParams::theta_eq_launch_max, JumpParams::FieldRule::POSITIVE },
    { "cone_exit_angle", &JumpParams::cone_exit_angle, JumpParams::FieldRule::POSITIVE },
    { "release_time", &JumpParams::release_time, JumpParams::FieldRule::POSITIVE },
    { "min_air_time", &JumpParams::min_air_time, JumpParams::FieldRule::NON_NEGATIVE },
    { "tuck_length", &JumpParams::tuck_length, JumpParams::FieldRule::POSITIVE },
    { "air_tuck_time", &JumpParams::air_tuck_time, JumpParams::FieldRule::POSITIVE },
    { "air_extend", &JumpParams::air_extend, JumpParams::FieldRule::POSITIVE },
    { "air_extend_start", &JumpParams::air_extend_start, JumpParams::FieldRule::POSITIVE },
    { "air_extend_time", &JumpParams::air_extend_time, JumpParams::FieldRule::POSITIVE },
    { "air_kp", &JumpParams::air_kp, JumpParams::FieldRule::POSITIVE },
    { "air_kd", &JumpParams::air_kd, JumpParams::FieldRule::POSITIVE },
    { "air_theta", &JumpParams::air_theta, JumpParams::FieldRule::FINITE },
    { "air_theta_vel_gain", &JumpParams::air_theta_vel_gain, JumpParams::FieldRule::NON_NEGATIVE },
    { "air_theta_time", &JumpParams::air_theta_time, JumpParams::FieldRule::POSITIVE },
    { "air_theta_kp", &JumpParams::air_theta_kp, JumpParams::FieldRule::POSITIVE },
    { "air_theta_kd", &JumpParams::air_theta_kd, JumpParams::FieldRule::POSITIVE },
    { "air_body_kd", &JumpParams::air_body_kd, JumpParams::FieldRule::POSITIVE },
    { "air_wheel_kp", &JumpParams::air_wheel_kp, JumpParams::FieldRule::NON_NEGATIVE },
    { "landing_hold", &JumpParams::landing_hold, JumpParams::FieldRule::NON_NEGATIVE },
    { "landing_v_hold", &JumpParams::landing_v_hold, JumpParams::FieldRule::POSITIVE },
    { "landing_v_blend", &JumpParams::landing_v_blend, JumpParams::FieldRule::POSITIVE },
    { "landing_kp_init", &JumpParams::landing_kp_init, JumpParams::FieldRule::POSITIVE },
    { "landing_kd", &JumpParams::landing_kd, JumpParams::FieldRule::POSITIVE },
    { "landing_shrink_time", &JumpParams::landing_shrink_time, JumpParams::FieldRule::POSITIVE },
    { "landing_pitch_kp", &JumpParams::landing_pitch_kp, JumpParams::FieldRule::POSITIVE },
    { "landing_pitch_kd", &JumpParams::landing_pitch_kd, JumpParams::FieldRule::POSITIVE },
}};

double clamp(double x, double lo, double hi)
{
  return std::max(lo, std::min(hi, x));
}

Eigen::Vector2d clamp(const Eigen::Vector2d& v, double lo, double hi)
{
  return v.cwiseMax(lo).cwiseMin(hi);
}

double clampSymmetric(double x, double limit)
{
  return clamp(x, -limit, limit);
}

Eigen::Vector2d clampSymmetric(const Eigen::Vector2d& v, double limit)
{
  return clamp(v, -limit, limit);
}

double lerp(double from, double to, double alpha)
{
  return from + alpha * (to - from);
}

Eigen::Vector2d lerp(const Eigen::Vector2d& from, const Eigen::Vector2d& to, double alpha)
{
  return from + alpha * (to - from);
}

double smoothStep(double x)
{
  const double u = clamp(x, 0.0, 1.0);
  return u * u * (3.0 - 2.0 * u);
}

double dSmoothStep(double x, double duration)
{
  return (duration > kEps && x > 0.0 && x < 1.0) ? (6.0 * x * (1.0 - x) / duration) : 0.0;
}

double gravitySupport(double normal_gravity, double mech_angle)
{
  return normal_gravity / std::max(kGravityCosMin, std::cos(mech_angle));
}

Eigen::Vector2d motorTorqueCap(const Eigen::Vector2d& raw_dq)
{
  constexpr double span = JumpParams::kMotorDerateSpeedEnd - JumpParams::kMotorDerateSpeedStart;
  constexpr double drop = JumpParams::kMotorTorqueMax - JumpParams::kMotorTorqueHighSpeed;
  Eigen::Vector2d cap;
  for (int j = 0; j < 2; ++j)
  {
    const double derate = clamp((std::abs(raw_dq[j]) - JumpParams::kMotorDerateSpeedStart) / span, 0.0, 1.0);
    cap[j] = JumpParams::kMotorTorqueMax - drop * derate;
  }
  return cap;
}
}  // namespace

const std::array<JumpParams::FieldSpec, JumpParams::kFieldCount>& JumpParams::fields()
{
  return kJumpParamFields;
}

bool JumpParams::valid() const
{
  for (const auto& field : kJumpParamFields)
  {
    const double value = this->*(field.member);
    if (!std::isfinite(value))
      return false;
    if (field.rule == FieldRule::POSITIVE && value <= 0.0)
      return false;
    if (field.rule == FieldRule::NON_NEGATIVE && value < 0.0)
      return false;
  }
  return std::abs(launch_coast_offset) <= theta_eq_launch_max && preload_max_time <= kPreloadTimeLimit &&
         preload_angle_deadband < theta_eq_launch_max && drive_force_ramp < kDriveTimeout &&
         preload_length >= kPreloadLengthMin && preload_length <= kPreloadLengthMax && thrust_length > preload_length &&
         tuck_length >= kTuckLengthMin && tuck_length <= kTuckLengthMax && thrust_length > tuck_length &&
         thrust_length <= kLegLengthMax && air_extend > tuck_length && air_extend <= kLegLengthMax;
}

JumpStateMachine::JumpStateMachine(const JumpParams& params) : params_(params), params_valid_(params_.valid())
{
}

void JumpStateMachine::configure(const JumpParams& params)
{
  params_ = params;
  params_valid_ = params_.valid();
}

JumpPhase JumpStateMachine::publicPhase(Stage stage)
{
  switch (stage)
  {
    case Stage::IDLE:
      return JumpPhase::IDLE;
    case Stage::PRELOAD:
      return JumpPhase::PRELOAD;
    case Stage::DRIVE:
      return JumpPhase::DRIVE;
    case Stage::AIR_RELEASE:
    case Stage::AIR_TUCK:
    case Stage::AIR_EXTEND:
      return JumpPhase::AIRBORNE;
    case Stage::LAND_AIR:
    case Stage::LAND_ABORT:
      return JumpPhase::LANDING;
  }
  return JumpPhase::IDLE;
}

bool JumpStateMachine::isConfirmedAir(Stage stage)
{
  return stage == Stage::AIR_TUCK || stage == Stage::AIR_EXTEND;
}

bool JumpStateMachine::wasAir(Stage stage)
{
  return isConfirmedAir(stage) || stage == Stage::LAND_AIR;
}

void JumpStateMachine::reset()
{
  stage_ = Stage::IDLE;
  phase_time_ = air_time_ = length_start_time_ = 0.0;
  preload_ = Preload{};
  drive_loaded_ = false;
  integral_ = air_speed_ = landing_blend_ = 0.0;
  prev_tp_.setZero();
  length_ref_.setZero();
  dlength_ref_.setZero();
  theta_ref_.setZero();
  length_start_.setZero();
  release_force_.setZero();
  air_theta_start_.setZero();
}

JumpStateMachine::ContactSummary JumpStateMachine::summarizeContact(const ChassisState& state, double time)
{
  const bool fresh = std::isfinite(state.contact.sample_time) && time >= state.contact.sample_time &&
                     time - state.contact.sample_time <= JumpParams::kContactMaxAge;
  std::array<bool, 2> contact{}, air{};
  ContactSummary summary;
  for (int side = 0; side < 2; ++side)
  {
    const auto& leg = state.contact.legs[side];
    const bool valid = fresh && leg.valid;
    contact[side] = valid && leg.state == ContactState::CONTACT;
    air[side] = valid && leg.state == ContactState::AIRBORNE;
    summary.any_air_candidate = summary.any_air_candidate || (valid && leg.airborne_candidate);
    summary.any_contact_candidate = summary.any_contact_candidate || (valid && leg.contact_candidate);
  }
  summary.both_contact = contact[0] && contact[1];
  summary.both_air = air[0] && air[1];
  summary.both_loaded = summary.both_contact && state.contact.legs[0].contact_candidate &&
                        state.contact.legs[1].contact_candidate;
  summary.any_contact = contact[0] || contact[1];
  return summary;
}

bool JumpStateMachine::canStart(const ChassisState& state, const ContactSummary& contact) const
{
  const bool geometry_valid = state.length.allFinite() && (state.length.array() >= kLegLengthMin).all() &&
                              (state.length.array() <= kLegLengthMax).all();
  return params_valid_ && contact.both_contact && geometry_valid && state.velocity_valid && std::isfinite(state.dt) &&
         state.dt > 0.0;
}

void JumpStateMachine::planPreload(const ChassisState& state, const CommonInput& common, const Eigen::Vector2d& theta)
{
  const double start = theta.mean(), eq = common.eq_theta.mean();
  preload_.hip_velocity = state.x[V];
  for (int side = 0; side < 2; ++side)
    preload_.hip_velocity += 0.5 * (state.dlength[side] * std::sin(theta[side]) +
                                    state.length[side] * std::cos(theta[side]) * common.filtered_world_rate[side]);

  // Express wheel-speed error in radians using the nominal hip LQR gain ratio K_v / K_theta.
  const double speed_angle = params_.launch_velocity_gain * (state.x[V] - common.velocity);
  const double ratio = speed_angle / params_.theta_eq_launch_max;
  // At motion onset, compare the requested change to hip speed and available leg sweep per second.
  const double sweep_speed = state.length.mean() * params_.theta_eq_launch_max / params_.preload_max_time;
  const double dv = common.velocity - preload_.hip_velocity;
  const double demand =
      ratio * ratio + dv * dv / (preload_.hip_velocity * preload_.hip_velocity + sweep_speed * sweep_speed);
  const double weight = 1.0 / (1.0 + demand * demand);
  preload_.drive_velocity = preload_.hip_velocity + weight * dv;

  // The first leg to reach the cutoff ends DRIVE. Estimate its length midway through the thrust ramp.
  const double direct_length =
      params_.thrust_length - kStrokeFraction * (params_.thrust_length - params_.preload_length);
  const double length = (state.length + 0.5 * params_.drive_force_ramp * state.dlength).maxCoeff();
  const double length_time = (length - direct_length) / params_.preload_speed;

  // Recenter during the available squat only. A zero request while still rolling is a braking maneuver.
  const double speed_ratio = std::hypot(common.velocity, preload_.hip_velocity) / sweep_speed;
  const double squat_weight = smoothStep(length_time / params_.preload_max_time);
  const double rest_weight = squat_weight * smoothStep(2.0 * (1.0 - speed_ratio));
  const double stationary = eq + params_.launch_velocity_gain * dv;
  const double moving =
      start + params_.launch_theta_bias + speed_angle - params_.launch_pitch_gain * state.x[BODY_PITCH];
  const double tracking = moving + rest_weight * (stationary - moving);

  // Scale the forward lead by both hip travel and available squat. A low leg has little
  // retraction left, so applying the full lead can reverse the pitch rate at liftoff.
  const double advance = preload_.hip_velocity * params_.preload_max_time / state.length.mean();
  const double sweep = squat_weight * smoothStep(common.velocity / sweep_speed) * smoothStep(advance) * (start - eq);
  const double coast = eq + params_.launch_coast_offset - params_.launch_sweep_gain * sweep;
  const double goal = coast + weight * (tracking - coast);
  preload_.theta_target = clamp(goal, eq - params_.theta_eq_launch_max, eq + params_.theta_eq_launch_max);
  const double preview = 0.5 * params_.preload_max_time;
  double angle_error = 0.0;
  for (int side = 0; side < 2; ++side)
  {
    const double rate = common.filtered_world_rate[side], error = preload_.theta_target - theta[side];
    angle_error = std::max(angle_error, std::max(std::abs(error), std::abs(error - preview * rate)));
  }

  // Peak acceleration of a rest-to-rest cubic is 6 |delta| / T^2. Squatting runs concurrently.
  const double correction = std::max(0.0, angle_error - params_.preload_angle_deadband);
  const double angle_time = std::sqrt(6.0 * correction / kPreloadAngularAccel);
  preload_.duration = std::min(params_.preload_max_time, std::max(angle_time, length_time));

  // Extra time for the squat may stretch the cubic, but must not amplify a small angular correction.
  const double angle_duration = std::min(angle_time, params_.preload_max_time);
  const double t2 = angle_duration * angle_duration;
  preload_.theta_start = start;
  preload_.theta_span = (preload_.theta_target - start) * t2 / (t2 + kPreloadTimeScale * kPreloadTimeScale);
}

void JumpStateMachine::advancePreload(const ChassisState& state, const CommonInput& common, const PhysicalModel& model,
                                      Decision& out)
{
  const double clearance =
      kBodyClearanceMin + kBodyHalfLength * std::abs(std::sin(state.x[BODY_PITCH])) +
      kBodyHalfWidth * std::abs(std::sin(state.roll));
  // Start braking the squat at s = 1/sqrt(2) to build support before DRIVE. Short plans use the
  // same prefix, so the peak downward acceleration stays bounded by 3 * travel / horizon^2.
  const double horizon = params_.preload_max_time;
  const double elapsed = phase_time_ + state.dt;
  const double s = std::min(1.0, elapsed / horizon);
  const double s2 = s * s;
  const double shape = 0.5 * s2 * (3.0 - s2);
  const double rate_per_m = s * (3.0 - 2.0 * s2) / horizon;
  const double accel_per_m = 3.0 * (1.0 - 2.0 * s2) / (horizon * horizon);
  out.preload_kp = s * params_.preload_tracking_kp;
  const double stroke = std::min(params_.preload_speed * horizon, model.g * horizon * horizon / 3.0);
  const double supported_mass = (common.normal_gravity + integral_) / model.g;
  for (int side = 0; side < 2; ++side)
  {
    const double safe = clearance / std::max(kClearanceCosMin, std::cos(state.x[THETA_L + 2 * side]));
    const double target = clamp(safe, params_.preload_length, kPreloadLengthMax);
    const double start = clamp(length_start_[side], target, kPreloadLengthMax);
    const double travel = std::min(start - target, stroke);
    out.length_ref[side] = start - travel * shape;
    dlength_ref_[side] = -travel * rate_per_m;
    preload_.axial_feedforward[side] = -supported_mass * travel * accel_per_m;
  }

  // A zero-duration plan has already entered DRIVE. Sample the angle cubic at the end of this interval.
  const double duration = preload_.duration, u = std::min(1.0, elapsed / duration);
  const double theta = preload_.theta_start + smoothStep(u) * preload_.theta_span;
  const double rate = dSmoothStep(u, duration) * preload_.theta_span;
  const double accel = u < 1.0 ? 6.0 * (1.0 - 2.0 * u) * preload_.theta_span / (duration * duration) : 0.0;
  theta_ref_.setConstant(theta);
  out.theta_rate_ref = rate;

  // V is the wheel midpoint speed. The hip moves ahead of it by L sin(theta).
  const double length = state.length.mean(), dlength = state.dlength.mean();
  const double hip_accel = model.g * length / (length + model.Rw) * (theta - common.eq_theta.mean());
  preload_.hip_velocity += hip_accel * state.dt;
  out.v_ref = preload_.hip_velocity - dlength * std::sin(theta) - length * std::cos(theta) * rate;

  // Small-angle sagittal feedforward per wheel, with the leg mass at midspan.
  const double wheel_mass = model.mw + model.Iw / (model.Rw * model.Rw);
  const double leg_mass = 0.5 * (model.legs[LEFT].mass + model.legs[RIGHT].mass);
  const double relative_accel = length * accel + 2.0 * dlength * rate;
  out.wheel_feedforward = model.Rw * ((0.5 * model.mb + leg_mass + wheel_mass) * hip_accel -
                                      (0.5 * leg_mass + wheel_mass) * relative_accel);
}

void JumpStateMachine::enterPreload(const ChassisState& state, const CommonInput& common, const StepInput& in)
{
  reset();
  stage_ = Stage::PRELOAD;
  planPreload(state, common, Eigen::Vector2d(state.x[THETA_L], state.x[THETA_R]));
  length_start_ = length_ref_ = state.length;
  integral_ = clamp(in.normal_leg_integral, common.normal_leg.imin, common.normal_leg.imax);
}

void JumpStateMachine::enterDrive(const ChassisState& state)
{
  stage_ = Stage::DRIVE;
  phase_time_ = 0.0;
  air_speed_ = state.x[V];
  // Direct jumps skip the cubic. Apply the measured residual once at handover.
  const double share = kPreloadTimeScale / std::hypot(kPreloadTimeScale, preload_.duration);
  const double theta = 0.5 * (state.x[THETA_L] + state.x[THETA_R]);
  preload_.drive_offset = kDriveResidualGain * share * (preload_.theta_target - theta);
  prev_tp_.setConstant(clampSymmetric(prev_tp_.mean(), JumpParams::kSwingTorqueLimit));
}

void JumpStateMachine::enterAirborne(bool confirmed, const Eigen::Vector2d& theta)
{
  stage_ = confirmed ? Stage::AIR_TUCK : Stage::AIR_RELEASE;
  phase_time_ = air_time_ = length_start_time_ = 0.0;
  length_start_ = length_ref_;
  if (confirmed)
    air_theta_start_ = theta;
}

void JumpStateMachine::enterLanding(bool landed_from_air, const CommonInput& common, const StepInput& in, Decision& out)
{
  stage_ = landed_from_air ? Stage::LAND_AIR : Stage::LAND_ABORT;
  phase_time_ = 0.0;
  length_start_ = length_ref_;
  integral_ = landed_from_air ? clamp(0.0, common.normal_leg.imin, common.normal_leg.imax)
                              : clamp(in.normal_leg_integral, common.normal_leg.imin, common.normal_leg.imax);
  if (landed_from_air)
  {
    prev_tp_.setZero();
    out.entered_landing = true;
  }
}

void JumpStateMachine::enterIdle(Decision& out)
{
  out.integral = integral_;
  reset();
  out.returned_idle = true;
}

void JumpStateMachine::advancePhase(const ChassisState& state, const CommonInput& common, const StepInput& in,
                                    const ContactSummary& contact, Decision& out)
{
  const Eigen::Vector2d theta(state.x[THETA_L], state.x[THETA_R]);
  switch (stage_)
  {
    case Stage::IDLE:
      break;
    case Stage::PRELOAD:
    {
      // Use the last whole control interval in the plan, allowing a same-cycle launch.
      if (phase_time_ + state.dt <= preload_.duration + kEps)
        break;
      if (contact.both_contact && state.length.maxCoeff() < params_.thrust_length &&
          (theta - common.eq_theta).cwiseAbs().maxCoeff() <= params_.theta_eq_launch_max &&
          theta.cwiseAbs().maxCoeff() < params_.cone_exit_angle)
        enterDrive(state);
      else
        enterLanding(false, common, in, out);
      break;
    }
    case Stage::DRIVE:
    {
      // Only a new unloading edge after both legs supported thrust can end DRIVE early.
      drive_loaded_ = drive_loaded_ || (phase_time_ >= params_.drive_force_ramp && contact.both_loaded);
      const bool cutoff = state.length.maxCoeff() >= params_.thrust_length || phase_time_ >= kDriveTimeout;
      const bool lost_support = !drive_loaded_ && !contact.both_air && !contact.both_contact;
      if (theta.cwiseAbs().maxCoeff() >= params_.cone_exit_angle || lost_support)
      {
        enterLanding(false, common, in, out);
        if (lost_support)
          length_start_ = state.length;  // No completed thrust stroke to unwind.
      }
      else if (cutoff || contact.both_air || (drive_loaded_ && contact.any_air_candidate))
        enterAirborne(false, theta);
      break;
    }
    case Stage::AIR_RELEASE:
      if (contact.both_air && phase_time_ >= params_.release_time)
      {
        stage_ = Stage::AIR_TUCK;
        air_time_ = 0.0;
        air_theta_start_ = theta;
      }
      break;
    case Stage::AIR_TUCK:
      air_time_ += state.dt;
      if ((contact.any_contact && air_time_ >= params_.min_air_time) || air_time_ >= kFlightTimeout)
      {
        enterLanding(true, common, in, out);
      }
      else if (air_time_ >= params_.air_extend_start)
      {
        stage_ = Stage::AIR_EXTEND;
        length_start_ = length_ref_;
        length_start_time_ = phase_time_;
      }
      break;
    case Stage::AIR_EXTEND:
    {
      air_time_ += state.dt;
      const bool touchdown = contact.any_contact || contact.any_contact_candidate;
      if ((touchdown && air_time_ >= params_.min_air_time) || air_time_ >= kFlightTimeout)
        enterLanding(true, common, in, out);
      break;
    }
    case Stage::LAND_AIR:
    case Stage::LAND_ABORT:
    {
      // A loaded stroke can still lift the chassis after a cone exit. Skip the release ramp on confirmed flight.
      if (stage_ == Stage::LAND_ABORT && drive_loaded_ && contact.both_air)
      {
        enterAirborne(true, theta);
        break;
      }
      const double done_time =
          (stage_ == Stage::LAND_AIR) ? (params_.landing_hold + params_.landing_shrink_time) : kAbortSettleTime;
      if ((contact.both_contact && phase_time_ >= done_time) || phase_time_ >= kLandingMaxTimeout)
        enterIdle(out);
      break;
    }
  }
}

void JumpStateMachine::updateReferences(const ChassisState& state, const CommonInput& common, const StepInput& in,
                                        const PhysicalModel& model, Decision& out)
{
  dlength_ref_.setZero();
  theta_ref_ = common.eq_theta;
  out.v_ref = common.velocity;
  landing_blend_ = 0.0;

  switch (stage_)
  {
    case Stage::IDLE:
      out.length_ref.setConstant(in.ordinary_length);
      break;
    case Stage::PRELOAD:
      advancePreload(state, common, model, out);
      break;
    case Stage::DRIVE:
      out.v_ref = preload_.drive_velocity;
      theta_ref_.array() += preload_.drive_offset;
      out.length_ref.setConstant(params_.thrust_length);
      break;
    case Stage::AIR_RELEASE:
    case Stage::AIR_TUCK:
    case Stage::AIR_EXTEND:
    {
      const bool extending = (stage_ == Stage::AIR_EXTEND);
      // Confirmation does not restart the tuck clock. Each new segment begins at the last reference.
      const double duration = extending ? params_.air_extend_time : params_.air_tuck_time;
      const double target = extending ? params_.air_extend : params_.tuck_length;
      const double u = (phase_time_ - length_start_time_) / duration;
      const Eigen::Vector2d span = Eigen::Vector2d::Constant(target) - length_start_;
      out.length_ref = length_start_ + smoothStep(u) * span;
      dlength_ref_ = dSmoothStep(u, duration) * span;

      if (stage_ == Stage::AIR_RELEASE)
        break;  // Keep the ground reference while the wheel torques unload.
      const double theta_blend = smoothStep(air_time_ / params_.air_theta_time);
      const double theta_bound = std::max(kAirThetaMax, std::abs(params_.air_theta));
      const double world_theta_target =
          clampSymmetric(params_.air_theta - params_.air_theta_vel_gain * air_speed_, theta_bound);
      // Keep the world target through extension. Only the mechanical travel limit follows the body.
      const double pitch = state.x[BODY_PITCH];
      theta_ref_ = clamp(lerp(air_theta_start_, Eigen::Vector2d::Constant(world_theta_target), theta_blend),
                         pitch - kAirMechMax, pitch + kAirMechMax);
      break;
    }
    case Stage::LAND_AIR:
    case Stage::LAND_ABORT:
    {
      const bool from_air = (stage_ == Stage::LAND_AIR);
      const double hold = from_air ? params_.landing_hold : 0.0;
      const double shrink = from_air ? params_.landing_shrink_time : kAbortSettleTime;
      const double u = std::max(0.0, phase_time_ - hold) / shrink;
      landing_blend_ = smoothStep(u);
      out.length_ref = lerp(length_start_, Eigen::Vector2d::Constant(in.ordinary_length), landing_blend_);
      break;
    }
  }
}

JumpStateMachine::Decision JumpStateMachine::stepPhase(const ChassisState& state, const CommonInput& common,
                                                       const StepInput& in, const PhysicalModel& model)
{
  Decision out;
  const ContactSummary contact = summarizeContact(state, in.time);

  if (stage_ == Stage::IDLE)
  {
    if (in.trigger && canStart(state, contact))
      enterPreload(state, common, in);
  }
  else
  {
    phase_time_ += state.dt;
  }

  advancePhase(state, common, in, contact, out);
  updateReferences(state, common, in, model, out);

  out.phase = publicPhase(stage_);
  out.was_air = wasAir(stage_);
  out.ground_control = (stage_ == Stage::PRELOAD) || (stage_ == Stage::LAND_ABORT) ||
                       (stage_ == Stage::LAND_AIR && phase_time_ >= params_.landing_hold);
  if (stage_ == Stage::LAND_AIR)
  {
    const double beta_v = smoothStep(std::max(0.0, phase_time_ - params_.landing_v_hold) / params_.landing_v_blend);
    out.v_ref = lerp(state.x[V], common.velocity, beta_v);
  }
  if (stage_ != Stage::IDLE)
    length_ref_ = out.length_ref;
  if (!out.returned_idle)
    out.integral = integral_;
  return out;
}

JumpAllocation JumpStateMachine::allocateLeg(const Eigen::Matrix2d& jacobian, double spring_force,
                                             double desired_total_force, double desired_tp,
                                             const Eigen::Vector2d& raw_dq)
{
  const Eigen::Vector2d cap = motorTorqueCap(raw_dq);
  const double lo_axial = JumpParams::kAxialForceMin - spring_force;
  const double hi_axial = JumpParams::kAxialForceMax - spring_force;
  const double desired_motor_force = desired_total_force - spring_force;

  // Each actuator torque constraint |J^T [F_m, s * Tp_des]|_j <= cap[j] defines a 1D F_m interval
  // centered at center_slope[j] * s with half_width[j]. By Helly's theorem, all three intervals
  // (axial box + 2 joints) intersect iff every pairwise gap is nonnegative; find max s in [0, 1].
  double scale = 1.0;
  double center_slope[2]{};
  double half_width[2]{};
  bool has_interval[2]{ false, false };
  for (int j = 0; j < 2; ++j)
  {
    const double force_coeff = jacobian(0, j);
    const double torque_coeff = jacobian(1, j);
    if (std::abs(force_coeff) <= kEps)
    {
      if (std::abs(torque_coeff * desired_tp) > kSlopeEps)
        scale = std::min(scale, cap[j] / std::abs(torque_coeff * desired_tp));
      continue;
    }
    center_slope[j] = -(torque_coeff * desired_tp) / force_coeff;
    half_width[j] = cap[j] / std::abs(force_coeff);
    has_interval[j] = true;
    if (center_slope[j] > kSlopeEps)
      scale = std::min(scale, (hi_axial + half_width[j]) / center_slope[j]);
    else if (center_slope[j] < -kSlopeEps)
      scale = std::min(scale, (lo_axial - half_width[j]) / center_slope[j]);
  }
  if (has_interval[0] && has_interval[1] && std::abs(center_slope[0] - center_slope[1]) > kSlopeEps)
    scale = std::min(scale, (half_width[0] + half_width[1]) / std::abs(center_slope[0] - center_slope[1]));
  const double tp = clamp(scale, 0.0, 1.0) * desired_tp;

  double lo_force = lo_axial;
  double hi_force = hi_axial;
  for (int j = 0; j < 2; ++j)
  {
    const double force_coeff = jacobian(0, j);
    const double torque_coeff = jacobian(1, j);
    if (std::abs(force_coeff) <= kEps)
      continue;
    const double bound_neg = (-cap[j] - torque_coeff * tp) / force_coeff;
    const double bound_pos = (cap[j] - torque_coeff * tp) / force_coeff;
    lo_force = std::max(lo_force, std::min(bound_neg, bound_pos));
    hi_force = std::min(hi_force, std::max(bound_neg, bound_pos));
  }

  JumpAllocation result;
  result.motor_force = (lo_force >= hi_force) ? 0.5 * (lo_force + hi_force) : clamp(desired_motor_force, lo_force, hi_force);
  result.tp = tp;
  result.tau = jacobian.transpose() * Eigen::Vector2d(result.motor_force, result.tp);
  result.tau[0] = clampSymmetric(result.tau[0], cap[0]);
  result.tau[1] = clampSymmetric(result.tau[1], cap[1]);
  return result;
}

JumpStateMachine::PhaseCommand JumpStateMachine::computePreloadCommand(const CommonInput& common,
                                                                       const ControlInput& in) const
{
  PhaseCommand cmd;
  cmd.tw = clampSymmetric(in.lqr_u.head<2>(), JumpParams::kWheelTorqueLimit);
  cmd.tp = in.lqr_u.tail<2>();
  for (int side = 0; side < 2; ++side)
    cmd.force[side] = gravitySupport(common.normal_gravity, common.mech_angle[side]) + in.preload_pid_force[side] +
                      preload_.axial_feedforward[side];
  return cmd;
}

JumpStateMachine::PhaseCommand JumpStateMachine::computeDriveCommand(const ChassisState& state, const CommonInput& common,
                                                                     const ControlInput& in,
                                                                     const PhysicalModel& model) const
{
  PhaseCommand cmd;
  const Eigen::Vector2d theta(state.x[THETA_L], state.x[THETA_R]);
  const Eigen::Vector2d& rate = common.filtered_world_rate;
  const Eigen::Vector2d ground_tw = clampSymmetric(in.lqr_u.head<2>(), JumpParams::kWheelTorqueLimit);

  const double ramp = smoothStep((phase_time_ + state.dt) / params_.drive_force_ramp);
  const double start_force = std::min(common.normal_gravity, params_.thrust_force);
  cmd.force.setConstant(lerp(start_force, params_.thrust_force, ramp));

  const double omega = params_.drive_kp / params_.drive_kd;
  const double body_error =
      state.x[BODY_RATE] - params_.drive_rate_target + omega * (state.x[BODY_PITCH] - params_.drive_pitch_target);
  const double drive_body = clampSymmetric(params_.drive_kd * body_error, JumpParams::kSwingTorqueLimit);
  const double sync = kDriveDiffKp * (theta[1] - theta[0]) + kDriveDiffKd * (rate[1] - rate[0]);
  cmd.tp = clampSymmetric(Eigen::Vector2d(drive_body + sync, drive_body - sync), JumpParams::kSwingTorqueLimit);

  const double yaw_diff = clampSymmetric(0.5 * (ground_tw[0] - ground_tw[1]), kDriveWheelYawLimit);
  const double vel_term = kDriveWheelVelKp * (state.x[V] - preload_.drive_velocity);
  // Sagittal angular error per wheel, with the leg mass at midspan.
  const double length = state.length.mean();
  const double leg_mass = 0.5 * (model.legs[LEFT].mass + model.legs[RIGHT].mass);
  const double leg_inertia = (model.mw + 0.25 * leg_mass) * length * length;
  const double leg_error = rate.mean() + omega * (theta.mean() - theta_ref_.mean());
  const double momentum_error = 0.5 * model.Ib * body_error + leg_inertia * leg_error;
  const double balance_tw = params_.drive_momentum_gain * model.Rw / (length + model.Rw) * momentum_error;
  const Eigen::Vector2d raw_tw = kDriveWheelThetaKp * (theta - theta_ref_) + kDriveWheelThetaKd * rate +
                                 Eigen::Vector2d(vel_term + balance_tw + yaw_diff, vel_term + balance_tw - yaw_diff);
  cmd.tw = clampSymmetric(raw_tw, kDriveWheelTorqueLimit);
  return cmd;
}

JumpStateMachine::PhaseCommand JumpStateMachine::computeAirborneCommand(const ChassisState& state,
                                                                        const CommonInput& common,
                                                                        const ControlInput& in,
                                                                        const PhysicalModel& model) const
{
  PhaseCommand cmd;
  const double dp = state.x[BODY_RATE];
  const double body_tp = params_.air_body_kd * dp;
  Eigen::Vector2d air_force =
      params_.air_kp * (length_ref_ - state.length) + params_.air_kd * (dlength_ref_ - state.dlength);
  if (stage_ != Stage::AIR_EXTEND)
  {
    // Brake the remaining tuck stroke h so that h'' + 2*w*h' + w^2*h >= 0 for each free leg.
    const double omega = 2.0 * params_.air_kp / params_.air_kd;
    for (int side = 0; side < 2; ++side)
    {
      const double mass = model.mw + 0.25 * model.legs[side].mass;
      const double stroke = state.length[side] - params_.tuck_length;
      const double brake_force = -mass * omega * (omega * stroke + 2.0 * state.dlength[side]);
      air_force[side] = std::max(air_force[side], brake_force);
    }
  }
  const Eigen::Vector2d target_wheel_dq = Eigen::Vector2d::Constant(air_speed_ / model.Rw);
  const Eigen::Vector2d air_tw = clampSymmetric(params_.air_wheel_kp * (target_wheel_dq - in.wheel_dq), kAirWheelTorqueLimit);

  if (stage_ == Stage::AIR_RELEASE)
  {
    const Eigen::Vector2d ground_tw = clampSymmetric(in.lqr_u.head<2>(), JumpParams::kWheelTorqueLimit);
    const double alpha = smoothStep(phase_time_ / params_.release_time);
    cmd.force = lerp(release_force_, air_force, alpha);
    cmd.tw = lerp(ground_tw, air_tw, alpha);
    cmd.tp.setConstant(clampSymmetric(body_tp, kAirTpLimit));
  }
  else
  {
    const Eigen::Vector2d theta(state.x[THETA_L], state.x[THETA_R]);
    cmd.force = air_force;
    cmd.tw = air_tw;
    cmd.tp = clampSymmetric(Eigen::Vector2d::Constant(body_tp) + params_.air_theta_kp * (theta_ref_ - theta) -
                                params_.air_theta_kd * common.filtered_world_rate,
                            kAirTpLimit);
  }
  return cmd;
}

JumpStateMachine::PhaseCommand JumpStateMachine::computeLandingCommand(const ChassisState& state,
                                                                       const CommonInput& common,
                                                                       const ControlInput& in)
{
  PhaseCommand cmd;
  cmd.tw = clampSymmetric(in.lqr_u.head<2>(), JumpParams::kWheelTorqueLimit);

  const double alpha = landing_blend_;
  const bool from_air = (stage_ == Stage::LAND_AIR);
  const double weight = from_air ? (1.0 - alpha) : 0.0;
  const double kp_eff = lerp(common.normal_leg.kp, params_.landing_kp_init, weight);
  const double kd_eff = lerp(common.normal_leg.kd, params_.landing_kd, 1.0 - alpha);
  const double s_lqr = (from_air && params_.landing_hold > kEps) ? smoothStep(phase_time_ / params_.landing_hold) : 1.0;

  const double length_error = length_ref_.mean() - state.length.mean();
  integral_ = clamp(integral_ + common.normal_leg.ki * length_error * state.dt, common.normal_leg.imin,
                    common.normal_leg.imax);

  const double pitch = state.x[BODY_PITCH];
  const double dp = state.x[BODY_RATE];
  for (int side = 0; side < 2; ++side)
  {
    cmd.force[side] = gravitySupport(common.normal_gravity, common.mech_angle[side]) + kp_eff * length_error +
                      alpha * integral_ - kd_eff * state.dlength[side];
    cmd.tp[side] =
        clampSymmetric((1.0 - s_lqr) * (params_.landing_pitch_kp * pitch) + s_lqr * in.lqr_u[2 + side] +
                           weight * params_.landing_pitch_kd * dp,
                       JumpParams::kSwingTorqueLimit);
  }
  return cmd;
}

JumpStateMachine::Output JumpStateMachine::computeCommand(const ChassisState& state, const CommonInput& common,
                                                          const ControlInput& in, const PhysicalModel& model)
{
  PhaseCommand cmd;
  switch (stage_)
  {
    case Stage::IDLE:
      return {};
    case Stage::PRELOAD:
      cmd = computePreloadCommand(common, in);
      break;
    case Stage::DRIVE:
      cmd = computeDriveCommand(state, common, in, model);
      break;
    case Stage::AIR_RELEASE:
    case Stage::AIR_TUCK:
    case Stage::AIR_EXTEND:
      cmd = computeAirborneCommand(state, common, in, model);
      break;
    case Stage::LAND_AIR:
    case Stage::LAND_ABORT:
      cmd = computeLandingCommand(state, common, in);
      break;
  }

  if (publicPhase(stage_) != JumpPhase::AIRBORNE)
  {
    cmd.force[LEFT] += in.roll_force - in.turning_force[LEFT];
    cmd.force[RIGHT] += -in.roll_force + in.turning_force[RIGHT];
  }
  if (stage_ == Stage::DRIVE)
  {
    const double phi = std::max(std::abs(state.x[THETA_L]), std::abs(state.x[THETA_R]));
    const double cone =
        kConeFactor * (JumpParams::kWheelTorqueLimit / model.Rw) / std::max(std::sin(std::min(phi, M_PI_2)), kConeSinMin);
    cmd.force = cmd.force.cwiseMin(cone);
  }
  cmd.force = clamp(cmd.force, JumpParams::kAxialForceMin, JumpParams::kAxialForceMax);

  const bool use_air_tp_slew = isConfirmedAir(stage_) && prev_tp_.cwiseAbs().maxCoeff() <= kAirTpLimit + kEps;
  const double slew = (use_air_tp_slew ? kAirTpSlew : kGroundTpSlew) * state.dt;
  if (stage_ != Stage::PRELOAD)
    cmd.tp = prev_tp_ + clampSymmetric(cmd.tp - prev_tp_, slew);

  prev_tp_ = cmd.tp;

  Output out;
  out.tw = cmd.tw;
  for (int side = 0; side < 2; ++side)
  {
    const JumpAllocation alloc =
        allocateLeg(in.jacobians[side], in.spring_forces[side], cmd.force[side], cmd.tp[side], in.leg_dq.segment<2>(2 * side));
    out.leg_tau.segment<2>(2 * side) = alloc.tau;
    out.motor_force[side] = alloc.motor_force;
    out.tp[side] = alloc.tp;
    if (stage_ == Stage::DRIVE)
      release_force_[side] = alloc.motor_force + in.spring_forces[side];  // Unload from the allocated force.
  }
  return out;
}

const char* JumpStateMachine::phaseName(JumpPhase phase)
{
  switch (phase)
  {
    case JumpPhase::IDLE:
      return "IDLE";
    case JumpPhase::PRELOAD:
      return "PRELOAD";
    case JumpPhase::DRIVE:
      return "DRIVE";
    case JumpPhase::AIRBORNE:
      return "AIRBORNE";
    case JumpPhase::LANDING:
      return "LANDING";
  }
  return "UNKNOWN";
}
}  // namespace rm_chassis_controllers
