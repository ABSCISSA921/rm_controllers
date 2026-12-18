#include "bipedal_wheel_controller/controller_mode/jump.h"

#include <algorithm>
#include <cmath>

namespace rm_chassis_controllers
{
constexpr double JumpParams::kContactMaxAge, JumpParams::kMotorTorqueMax;
constexpr double JumpParams::kMotorTorqueHighSpeed, JumpParams::kMotorDerateSpeedStart, JumpParams::kMotorDerateSpeedEnd;
constexpr double JumpParams::kWheelTorqueLimit, JumpParams::kSwingTorqueLimit, JumpParams::kAxialForceMin;
constexpr double JumpParams::kAxialForceMax;

namespace
{
constexpr double kPreloadLengthMax = 0.20, kPreloadTimeLimit = 0.100;
constexpr double kPreloadAngularAccel = 90.0, kPreloadTimeScale = 0.030;
constexpr double kStrokeFraction = 0.95;
constexpr double kDriveTimeout = 0.18, kConeFactor = 1.40;
constexpr double kDriveDiffKp = 18.0, kDriveDiffKd = 1.5;
constexpr double kDriveWheelThetaKp = 10.0, kDriveWheelThetaKd = 0.9, kDriveWheelVelKp = 0.8;
constexpr double kDriveResidualGain = 0.75;
constexpr double kDriveWheelYawLimit = 0.8, kDriveWheelTorqueLimit = 3.0;
constexpr double kAirTpLimit = 3.0, kAirTpSlew = 100.0, kFlightTimeout = 1.0;
constexpr double kAirWheelTorqueLimit = 1.0, kAirThetaMax = 0.22;
constexpr double kAirMechMax = 0.40;
constexpr double kAbortSettleTime = 0.25, kLandingMaxTimeout = 1.0, kGroundTpSlew = 400.0;

double bound(double x, double lo, double hi) { return std::max(lo, std::min(hi, x)); }

double smoothStep(double x)
{
  const double u = bound(x, 0.0, 1.0);
  return u * u * (3.0 - 2.0 * u);
}

double dSmoothStep(double x, double duration)
{
  return (duration > 1e-9 && x > 0.0 && x < 1.0) ? (6.0 * x * (1.0 - x) / duration) : 0.0;
}
}  // namespace

bool JumpParams::valid() const
{
  const double positive[] = {
    cooldown,        preload_length,      thrust_force,        thrust_length,    drive_force_ramp, drive_kp,
    drive_kd,        theta_eq_launch_max, preload_max_time,    cone_exit_angle,  release_time,     tuck_length,
    air_tuck_time,   air_extend,          air_extend_start,    air_extend_time,  air_kp,           air_kd,
    air_theta_time,  air_theta_kp,        air_theta_kd,        air_body_kd,      landing_v_hold,   landing_v_blend,
    landing_kp_init, landing_kd,          landing_shrink_time, landing_pitch_kp, landing_pitch_kd, preload_speed
  };
  for (double value : positive)
    if (!std::isfinite(value) || value <= 0.0)
      return false;
  const double non_negative[] = { preload_tracking_kp, preload_angle_deadband, launch_sweep_gain,  launch_velocity_gain,
                                  launch_pitch_gain,   min_air_time,           air_theta_vel_gain, air_wheel_kp,
                                  landing_hold,        drive_momentum_gain };
  for (double value : non_negative)
    if (!std::isfinite(value) || value < 0.0)
      return false;
  return std::isfinite(drive_pitch_target) && std::isfinite(drive_rate_target) && std::isfinite(air_theta) &&
         std::isfinite(launch_theta_bias) && std::abs(launch_coast_offset) <= theta_eq_launch_max &&
         preload_max_time <= kPreloadTimeLimit && preload_angle_deadband < theta_eq_launch_max &&
         drive_force_ramp < kDriveTimeout &&
         preload_length >= 0.11 && preload_length <= kPreloadLengthMax && thrust_length > preload_length &&
         tuck_length >= 0.11 && tuck_length <= 0.14 && thrust_length > tuck_length && thrust_length <= 0.345 &&
         air_extend > tuck_length && air_extend <= 0.345;
}

JumpStateMachine::JumpStateMachine(const JumpParams& params) : params_(params), params_valid_(params_.valid())
{
}

void JumpStateMachine::configure(const JumpParams& params)
{
  params_ = params;
  params_valid_ = params_.valid();
}

void JumpStateMachine::clearFlightState()
{
  preload_ = Preload{};
  drive_loaded_ = false;
  was_air_ = air_extending_ = false;
  phase_time_ = air_time_ = length_start_time_ = 0.0;
  air_speed_ = landing_blend_ = 0.0;
}

void JumpStateMachine::reset(bool request_level)
{
  phase_ = JumpPhase::IDLE;
  previous_request_ = request_level;
  clearFlightState();
  integral_ = 0.0;
  prev_tp_.setZero();
  length_ref_.setZero();
  dlength_ref_.setZero();
  theta_ref_.setZero();
  length_start_.setZero();
  release_F_.setZero();
  air_theta_start_.setZero();
}

void JumpStateMachine::planPreload(const ChassisState& state, const StepInput& in, const Eigen::Vector2d& theta)
{
  const double start = theta.mean(), eq = in.eq_theta.mean();
  preload_.hip_velocity = state.x[V];
  for (int side = 0; side < 2; ++side)
    preload_.hip_velocity += 0.5 * (state.dlength[side] * std::sin(theta[side]) +
                                    state.length[side] * std::cos(theta[side]) * in.filtered_world_rate[side]);

  // Express wheel-speed error in radians using the nominal hip LQR gain ratio K_v / K_theta.
  const double speed_angle = params_.launch_velocity_gain * (state.x[V] - in.velocity);
  const double ratio = speed_angle / params_.theta_eq_launch_max;
  // At motion onset, compare the requested change to hip speed and available leg sweep per second.
  const double sweep_speed = state.length.mean() * params_.theta_eq_launch_max / params_.preload_max_time;
  const double dv = in.velocity - preload_.hip_velocity;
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
  const double speed_ratio = std::hypot(in.velocity, preload_.hip_velocity) / sweep_speed;
  const double squat_weight = smoothStep(length_time / params_.preload_max_time);
  const double rest_weight = squat_weight * smoothStep(2.0 * (1.0 - speed_ratio));
  const double stationary = eq + params_.launch_velocity_gain * dv;
  const double moving =
      start + params_.launch_theta_bias + speed_angle - params_.launch_pitch_gain * state.x[BODY_PITCH];
  const double tracking = moving + rest_weight * (stationary - moving);

  // Scale the forward lead by both hip travel and available squat. A low leg has little
  // retraction left, so applying the full lead can reverse the pitch rate at liftoff.
  const double advance = preload_.hip_velocity * params_.preload_max_time / state.length.mean();
  const double sweep = squat_weight * smoothStep(in.velocity / sweep_speed) * smoothStep(advance) * (start - eq);
  const double coast = eq + params_.launch_coast_offset - params_.launch_sweep_gain * sweep;
  const double goal = coast + weight * (tracking - coast);
  preload_.theta_target = bound(goal, eq - params_.theta_eq_launch_max, eq + params_.theta_eq_launch_max);
  const double preview = 0.5 * params_.preload_max_time;
  double angle_error = 0.0;
  for (int side = 0; side < 2; ++side)
  {
    const double rate = in.filtered_world_rate[side], error = preload_.theta_target - theta[side];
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

void JumpStateMachine::advancePreload(const ChassisState& state, const StepInput& in, const PhysicalModel& model,
                                      Decision& out)
{
  const double clearance =
      0.105 + 0.25 * std::abs(std::sin(state.x[BODY_PITCH])) + 0.155 * std::abs(std::sin(state.roll));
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
  const double supported_mass = (in.normal_gravity + integral_) / model.g;
  for (int side = 0; side < 2; ++side)
  {
    const double safe = clearance / std::max(0.5, std::cos(state.x[THETA_L + 2 * side]));
    const double target = bound(safe, params_.preload_length, kPreloadLengthMax);
    const double start = bound(length_start_[side], target, kPreloadLengthMax);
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
  const double hip_accel = model.g * length / (length + model.Rw) * (theta - in.eq_theta.mean());
  preload_.hip_velocity += hip_accel * state.dt;
  out.v_ref = preload_.hip_velocity - dlength * std::sin(theta) - length * std::cos(theta) * rate;

  // Small-angle sagittal feedforward per wheel, with the leg mass at midspan.
  const double wheel_mass = model.mw + model.Iw / (model.Rw * model.Rw);
  const double leg_mass = 0.5 * (model.legs[LEFT].mass + model.legs[RIGHT].mass);
  const double relative_accel = length * accel + 2.0 * dlength * rate;
  out.wheel_feedforward = model.Rw * ((0.5 * model.mb + leg_mass + wheel_mass) * hip_accel -
                                      (0.5 * leg_mass + wheel_mass) * relative_accel);
}

JumpStateMachine::Decision JumpStateMachine::stepPhase(const ChassisState& state, const StepInput& in,
                                                       const PhysicalModel& model)
{
  Decision out;
  const bool rising = in.request && !previous_request_;
  previous_request_ = in.request;

  const bool fresh = std::isfinite(state.contact.sample_time) && in.time >= state.contact.sample_time &&
                     in.time - state.contact.sample_time <= JumpParams::kContactMaxAge;
  std::array<bool, 2> valid, contact, air, air_candidate, contact_candidate;
  for (int side = 0; side < 2; ++side)
  {
    const auto& leg = state.contact.legs[side];
    valid[side] = fresh && leg.valid;
    contact[side] = valid[side] && leg.state == ContactState::CONTACT;
    air[side] = valid[side] && leg.state == ContactState::AIRBORNE;
    air_candidate[side] = valid[side] && leg.airborne_candidate;
    contact_candidate[side] = valid[side] && leg.contact_candidate;
  }
  const bool both_contact = contact[0] && contact[1], both_air = air[0] && air[1];
  const bool confirmed_any_ground = contact[0] || contact[1], any_air_candidate = air_candidate[0] || air_candidate[1];
  const bool any_contact_candidate = contact_candidate[0] || contact_candidate[1];
  const bool both_loaded = both_contact && contact_candidate[0] && contact_candidate[1];
  const bool geometry = state.length.allFinite() && (state.length.array() >= 0.095).all() &&
                        (state.length.array() <= 0.345).all();
  const double dt = state.dt;
  const Eigen::Vector2d theta(state.x[THETA_L], state.x[THETA_R]);

  auto beginAirborne = [&](bool confirmed) {
    phase_ = JumpPhase::AIRBORNE;
    phase_time_ = air_time_ = length_start_time_ = 0.0;
    air_extending_ = false;
    was_air_ = confirmed;
    length_start_ = length_ref_;
    if (confirmed)
      air_theta_start_ = theta;
  };

  auto enterLanding = [&](bool landed_from_air) {
    phase_ = JumpPhase::LANDING;
    phase_time_ = 0.0;
    was_air_ = landed_from_air;
    length_start_ = length_ref_;
    integral_ = landed_from_air ? bound(0.0, in.normal_leg_imin, in.normal_leg_imax)
                                : bound(in.normal_leg_integral, in.normal_leg_imin, in.normal_leg_imax);
    if (landed_from_air)
    {
      prev_tp_.setZero();
      out.entered_landing = true;
    }
  };

  if (!active() && rising && params_valid_ && in.ready && !in.blocked && both_contact && geometry &&
      in.ground_allowed && state.velocity_valid && in.time >= next_request_time_ && std::isfinite(dt) && dt > 0.0)
  {
    phase_ = JumpPhase::PRELOAD;
    clearFlightState();
    planPreload(state, in, theta);
    length_start_ = length_ref_ = state.length;
    prev_tp_.setZero();
    integral_ = bound(in.normal_leg_integral, in.normal_leg_imin, in.normal_leg_imax);
  }
  else if (active())
    phase_time_ += dt;

  // Take the last whole control interval that fits in the plan, including a same-cycle launch.
  if (phase_ == JumpPhase::PRELOAD && phase_time_ + dt > preload_.duration + 1e-9)
  {
    // One handover at the planned time. A cancelled request cannot fire later.
    if (both_contact && state.length.maxCoeff() < params_.thrust_length &&
        (theta - in.eq_theta).cwiseAbs().maxCoeff() <= params_.theta_eq_launch_max &&
        theta.cwiseAbs().maxCoeff() < params_.cone_exit_angle)
    {
      phase_ = JumpPhase::DRIVE;
      phase_time_ = 0.0;
      air_speed_ = state.x[V];
      // Direct jumps skip the cubic. Carry the measured residual into the wheel law once at handover.
      const double share = kPreloadTimeScale / std::hypot(kPreloadTimeScale, preload_.duration);
      preload_.drive_offset = kDriveResidualGain * share * (preload_.theta_target - theta.mean());
      prev_tp_.setConstant(
          bound(0.5 * (prev_tp_[0] + prev_tp_[1]), -JumpParams::kSwingTorqueLimit, JumpParams::kSwingTorqueLimit));
    }
    else
      enterLanding(false);
  }
  else if (phase_ == JumpPhase::DRIVE)
  {
    const double phi = theta.cwiseAbs().maxCoeff();
    // Low load can persist through the force ramp. Use a new unloading edge only after both legs have
    // carried load under thrust. Confirmed flight and the stroke/time limits remain independent.
    drive_loaded_ = drive_loaded_ || (phase_time_ >= params_.drive_force_ramp && both_loaded);
    const bool cutoff = state.length.maxCoeff() >= params_.thrust_length || phase_time_ >= kDriveTimeout;
    const bool lost_support = !drive_loaded_ && !both_air && !both_contact;
    if (phi >= params_.cone_exit_angle || lost_support)
    {
      enterLanding(false);
      if (lost_support)
        length_start_ = state.length;  // No completed thrust stroke to unwind.
    }
    else if (cutoff || both_air || (drive_loaded_ && any_air_candidate))
      beginAirborne(false);
  }
  else if (phase_ == JumpPhase::AIRBORNE)
  {
    if (!was_air_)
    {
      if (both_air && phase_time_ >= params_.release_time)
      {
        was_air_ = true;
        air_time_ = 0.0;
        air_theta_start_ = theta;
      }
    }
    else
    {
      air_time_ += dt;
      if (((confirmed_any_ground || (air_extending_ && any_contact_candidate)) && air_time_ >= params_.min_air_time) ||
          air_time_ >= kFlightTimeout)
        enterLanding(true);
    }
  }
  // Terminating thrust at the angle limit cannot cancel the impulse already delivered. After
  // confirmed liftoff, tuck from the abort reference without replaying DRIVE or its release ramp.
  else if (phase_ == JumpPhase::LANDING && !was_air_ && drive_loaded_ && both_air)
    beginAirborne(true);
  else if (phase_ == JumpPhase::LANDING)
  {
    const double done_time = was_air_ ? (params_.landing_hold + params_.landing_shrink_time) : kAbortSettleTime;
    if ((both_contact && phase_time_ >= done_time) || phase_time_ >= kLandingMaxTimeout)
    {
      phase_ = JumpPhase::IDLE;
      next_request_time_ = in.time + params_.cooldown;
      out.returned_idle = true;
    }
  }

  // Generate the references for the resulting phase before any control or posture routing.
  dlength_ref_.setZero();
  theta_ref_ = in.eq_theta;
  out.v_ref = in.velocity;
  landing_blend_ = 0.0;
  switch (phase_)
  {
    case JumpPhase::IDLE:
      out.length_ref.setConstant(in.ordinary_length);
      break;
    case JumpPhase::PRELOAD:
      advancePreload(state, in, model, out);
      break;
    case JumpPhase::DRIVE:
      out.v_ref = preload_.drive_velocity;
      theta_ref_.array() += preload_.drive_offset;
      out.length_ref.setConstant(params_.thrust_length);
      break;
    case JumpPhase::AIRBORNE:
    {
      if (was_air_ && !air_extending_ && air_time_ >= params_.air_extend_start)
      {
        air_extending_ = true;
        length_start_ = length_ref_;
        length_start_time_ = phase_time_;
      }
      // Confirmation does not restart the tuck clock. Each new segment begins at the last reference.
      const double duration = air_extending_ ? params_.air_extend_time : params_.air_tuck_time;
      const double target = air_extending_ ? params_.air_extend : params_.tuck_length;
      const double u = (phase_time_ - length_start_time_) / duration;
      const Eigen::Vector2d span = Eigen::Vector2d::Constant(target) - length_start_;
      out.length_ref = length_start_ + smoothStep(u) * span;
      dlength_ref_ = dSmoothStep(u, duration) * span;
      if (!was_air_)
        break;  // Keep the ground reference while the wheel torques unload.
      const double a_th = smoothStep(air_time_ / params_.air_theta_time);
      const double theta_bound = std::max(kAirThetaMax, std::abs(params_.air_theta));
      const double world_theta_target =
          bound(params_.air_theta - params_.air_theta_vel_gain * air_speed_, -theta_bound, theta_bound);
      // Keep the same world target through re-extension. Only the mechanical travel limit follows the body.
      const double pitch = state.x[BODY_PITCH];
      for (int side = 0; side < 2; ++side)
      {
        const double world = (1.0 - a_th) * air_theta_start_[side] + a_th * world_theta_target;
        theta_ref_[side] = bound(world, pitch - kAirMechMax, pitch + kAirMechMax);
      }
      break;
    }
    case JumpPhase::LANDING:
    {
      const double hold = was_air_ ? params_.landing_hold : 0.0;
      const double shrink = was_air_ ? params_.landing_shrink_time : kAbortSettleTime;
      const double u = std::max(0.0, phase_time_ - hold) / shrink;
      const Eigen::Vector2d span = Eigen::Vector2d::Constant(in.ordinary_length) - length_start_;
      landing_blend_ = smoothStep(u);
      out.length_ref = length_start_ + landing_blend_ * span;
      break;
    }
  }

  out.phase = phase_;
  out.was_air = was_air_;
  out.ground_control =
      (phase_ == JumpPhase::PRELOAD) || (phase_ == JumpPhase::LANDING && (!was_air_ || phase_time_ >= params_.landing_hold));
  if (phase_ == JumpPhase::LANDING && was_air_)
  {
    const double beta_v = smoothStep(std::max(0.0, phase_time_ - params_.landing_v_hold) / params_.landing_v_blend);
    out.v_ref = (1.0 - beta_v) * state.x[V] + beta_v * in.velocity;
  }
  length_ref_ = out.length_ref;
  out.integral = integral_;
  return out;
}

JumpAllocation JumpStateMachine::allocateLeg(const Eigen::Matrix2d& jacobian, double spring_force,
                                             double desired_total_force, double desired_tp,
                                             const Eigen::Vector2d& raw_dq)
{
  Eigen::Vector2d cap;
  for (int j = 0; j < 2; ++j)
  {
    const double derate = bound((std::abs(raw_dq[j]) - JumpParams::kMotorDerateSpeedStart) /
                                    (JumpParams::kMotorDerateSpeedEnd - JumpParams::kMotorDerateSpeedStart),
                                0.0, 1.0);
    cap[j] = JumpParams::kMotorTorqueMax - (JumpParams::kMotorTorqueMax - JumpParams::kMotorTorqueHighSpeed) * derate;
  }

  const double lo_ax = JumpParams::kAxialForceMin - spring_force;
  const double hi_ax = JumpParams::kAxialForceMax - spring_force;
  const double des_fm = desired_total_force - spring_force;

  double s = 1.0, slope[2]{}, radius[2]{};
  bool has_slope[2]{ false, false };
  for (int j = 0; j < 2; ++j)
  {
    const double a = jacobian(0, j), b = jacobian(1, j), c = cap[j];
    if (std::abs(a) <= 1e-9)
    {
      if (std::abs(b * desired_tp) > 1e-12)
        s = std::min(s, c / std::abs(b * desired_tp));
    }
    else
    {
      slope[j] = -(b * desired_tp) / a;
      radius[j] = c / std::abs(a);
      has_slope[j] = true;
      if (slope[j] > 1e-12)
        s = std::min(s, (hi_ax + radius[j]) / slope[j]);
      else if (slope[j] < -1e-12)
        s = std::min(s, (lo_ax - radius[j]) / slope[j]);
    }
  }
  if (has_slope[0] && has_slope[1] && std::abs(slope[0] - slope[1]) > 1e-12)
    s = std::min(s, (radius[0] + radius[1]) / std::abs(slope[0] - slope[1]));
  const double tp = bound(s, 0.0, 1.0) * desired_tp;

  double lo_f = lo_ax, hi_f = hi_ax;
  for (int j = 0; j < 2; ++j)
  {
    const double a = jacobian(0, j), b = jacobian(1, j), c = cap[j];
    if (std::abs(a) <= 1e-9)
      continue;
    const double v1 = (-c - b * tp) / a, v2 = (c - b * tp) / a;
    lo_f = std::max(lo_f, std::min(v1, v2));
    hi_f = std::min(hi_f, std::max(v1, v2));
  }

  JumpAllocation result;
  result.motor_force = (lo_f >= hi_f) ? 0.5 * (lo_f + hi_f) : bound(des_fm, lo_f, hi_f);
  result.tp = tp;
  result.tau = jacobian.transpose() * Eigen::Vector2d(result.motor_force, result.tp);
  result.tau[0] = bound(result.tau[0], -cap[0], cap[0]);
  result.tau[1] = bound(result.tau[1], -cap[1], cap[1]);
  return result;
}

JumpStateMachine::Output JumpStateMachine::computeCommand(const ChassisState& state, const ControlInput& in,
                                                          const PhysicalModel& model)
{
  if (phase_ == JumpPhase::IDLE)
    return {};

  const double dt = state.dt;
  const double wheel_r = model.Rw;
  const Eigen::Vector2d &L = state.length, &dL = state.dlength, &rate = in.filtered_world_rate, &mech = in.mech_angle;
  const Eigen::Vector2d theta(state.x[THETA_L], state.x[THETA_R]);
  const double pitch = state.x[BODY_PITCH], dp = state.x[BODY_RATE];
  const auto groundTw = [&]() {
    return Eigen::Vector2d(bound(in.lqr_u[0], -JumpParams::kWheelTorqueLimit, JumpParams::kWheelTorqueLimit),
                           bound(in.lqr_u[1], -JumpParams::kWheelTorqueLimit, JumpParams::kWheelTorqueLimit));
  };

  Eigen::Vector2d F = Eigen::Vector2d::Zero(), tp = in.lqr_u.tail<2>(), tw = Eigen::Vector2d::Zero();
  if (phase_ == JumpPhase::PRELOAD)
  {
    tw = groundTw();
    for (int side = 0; side < 2; ++side)
      F[side] = in.normal_gravity / std::max(0.6, std::cos(mech[side])) + in.preload_pid_force[side] +
                preload_.axial_feedforward[side];
  }
  else if (phase_ == JumpPhase::DRIVE)
  {
    const Eigen::Vector2d ground_tw = groundTw();
    const double ramp = smoothStep((phase_time_ + dt) / params_.drive_force_ramp);
    const double start_force = std::min(in.normal_gravity, params_.thrust_force);
    F.setConstant(start_force + ramp * (params_.thrust_force - start_force));
    const double omega = params_.drive_kp / params_.drive_kd;
    const double body_error = dp - params_.drive_rate_target + omega * (pitch - params_.drive_pitch_target);
    const double drive_body =
        bound(params_.drive_kd * body_error, -JumpParams::kSwingTorqueLimit, JumpParams::kSwingTorqueLimit);
    const double sync = kDriveDiffKp * (theta[1] - theta[0]) + kDriveDiffKd * (rate[1] - rate[0]);
    tp[0] = bound(drive_body + sync, -JumpParams::kSwingTorqueLimit, JumpParams::kSwingTorqueLimit);
    tp[1] = bound(drive_body - sync, -JumpParams::kSwingTorqueLimit, JumpParams::kSwingTorqueLimit);
    const double yaw_diff = bound(0.5 * (ground_tw[0] - ground_tw[1]), -kDriveWheelYawLimit, kDriveWheelYawLimit);
    const double vel_term = kDriveWheelVelKp * (state.x[V] - preload_.drive_velocity);
    // Sagittal angular error per wheel, with the leg mass at midspan. Positive pitch and a trailing
    // axle both need a forward ground force. Near vertical, its moment arm is L + Rw.
    const double length = L.mean();
    const double leg_mass = 0.5 * (model.legs[LEFT].mass + model.legs[RIGHT].mass);
    const double leg_inertia = (model.mw + 0.25 * leg_mass) * length * length;
    const double leg_error = rate.mean() + omega * (theta.mean() - theta_ref_.mean());
    const double momentum_error = 0.5 * model.Ib * body_error + leg_inertia * leg_error;
    const double balance_tw = params_.drive_momentum_gain * wheel_r / (length + wheel_r) * momentum_error;
    for (int side = 0; side < 2; ++side)
    {
      const double raw_tw = kDriveWheelThetaKp * (theta[side] - theta_ref_[side]) + kDriveWheelThetaKd * rate[side] +
                            vel_term + balance_tw + (side == 0 ? yaw_diff : -yaw_diff);
      tw[side] = bound(raw_tw, -kDriveWheelTorqueLimit, kDriveWheelTorqueLimit);
    }
  }
  else if (phase_ == JumpPhase::AIRBORNE)
  {
    const double body_tp = params_.air_body_kd * dp;
    const double target_wheel_dq = air_speed_ / wheel_r;
    const Eigen::Vector2d air_tw(
        bound(params_.air_wheel_kp * (target_wheel_dq - in.wheel_dq[0]), -kAirWheelTorqueLimit, kAirWheelTorqueLimit),
        bound(params_.air_wheel_kp * (target_wheel_dq - in.wheel_dq[1]), -kAirWheelTorqueLimit, kAirWheelTorqueLimit));
    F = params_.air_kp * (length_ref_ - L) + params_.air_kd * (dlength_ref_ - dL);
    if (!air_extending_)
    {
      // Brake against the remaining tuck stroke h = L - L_tuck. For the free leg, require
      // h'' + 2*w*h' + w^2*h >= 0. Match the critical response's position/rate ratio to the PD.
      const double omega = 2.0 * params_.air_kp / params_.air_kd;
      for (int side = 0; side < 2; ++side)
      {
        const double mass = model.mw + 0.25 * model.legs[side].mass;
        const double stroke = L[side] - params_.tuck_length;
        const double brake_force = -mass * omega * (omega * stroke + 2.0 * dL[side]);
        F[side] = std::max(F[side], brake_force);
      }
    }
    if (!was_air_)
    {
      const double a = smoothStep(phase_time_ / params_.release_time);
      F = (1.0 - a) * release_F_ + a * F;
      tw = (1.0 - a) * groundTw() + a * air_tw;
      tp.setConstant(bound(body_tp, -kAirTpLimit, kAirTpLimit));
    }
    else
    {
      for (int side = 0; side < 2; ++side)
      {
        tp[side] =
            bound(body_tp + params_.air_theta_kp * (theta_ref_[side] - theta[side]) - params_.air_theta_kd * rate[side],
                  -kAirTpLimit, kAirTpLimit);
      }
      tw = air_tw;
    }
  }
  else if (phase_ == JumpPhase::LANDING)
  {
    tw = groundTw();
    const double a = landing_blend_, w = was_air_ ? (1.0 - a) : 0.0;
    const double kp_eff = in.normal_leg_kp + w * (params_.landing_kp_init - in.normal_leg_kp);
    const double kd_eff = in.normal_leg_kd + (1.0 - a) * (params_.landing_kd - in.normal_leg_kd);
    const double s_lqr = (was_air_ && params_.landing_hold > 1e-9) ? smoothStep(phase_time_ / params_.landing_hold) : 1.0;
    integral_ = bound(integral_ + in.normal_leg_ki * (length_ref_.mean() - L.mean()) * dt, in.normal_leg_imin,
                      in.normal_leg_imax);
    for (int side = 0; side < 2; ++side)
    {
      F[side] = in.normal_gravity / std::max(0.6, std::cos(mech[side])) + kp_eff * (length_ref_.mean() - L.mean()) +
                a * integral_ - kd_eff * dL[side];
      tp[side] = bound((1.0 - s_lqr) * (params_.landing_pitch_kp * pitch) + s_lqr * in.lqr_u[2 + side] +
                           w * params_.landing_pitch_kd * dp,
                       -JumpParams::kSwingTorqueLimit, JumpParams::kSwingTorqueLimit);
    }
  }

  if (phase_ != JumpPhase::AIRBORNE)
  {
    F[0] += in.roll_force - in.turning_force[0];
    F[1] -= in.roll_force - in.turning_force[1];
  }
  if (phase_ == JumpPhase::DRIVE)
  {
    const double phi = std::max(std::abs(theta[0]), std::abs(theta[1]));
    const double cone =
        kConeFactor * (JumpParams::kWheelTorqueLimit / wheel_r) / std::max(std::sin(std::min(phi, M_PI / 2.0)), 1e-4);
    F = F.cwiseMin(cone);
  }
  F[0] = bound(F[0], JumpParams::kAxialForceMin, JumpParams::kAxialForceMax);
  F[1] = bound(F[1], JumpParams::kAxialForceMin, JumpParams::kAxialForceMax);

  const bool use_air_tp_slew =
      (phase_ == JumpPhase::AIRBORNE) && was_air_ && prev_tp_.cwiseAbs().maxCoeff() <= kAirTpLimit + 1e-9;
  const double slew = (use_air_tp_slew ? kAirTpSlew : kGroundTpSlew) * dt;
  if (phase_ != JumpPhase::PRELOAD)
    for (int side = 0; side < 2; ++side)
      tp[side] = prev_tp_[side] + bound(tp[side] - prev_tp_[side], -slew, slew);

  prev_tp_ = tp;

  Output out;
  out.tw = tw;
  for (int side = 0; side < 2; ++side)
  {
    const JumpAllocation alloc =
        allocateLeg(in.jacobians[side], in.spring_forces[side], F[side], tp[side], in.leg_dq.segment<2>(2 * side));
    out.leg_tau.segment<2>(2 * side) = alloc.tau;
    out.motor_force[side] = alloc.motor_force;
    out.tp[side] = alloc.tp;
    if (phase_ == JumpPhase::DRIVE)
      release_F_[side] = alloc.motor_force + in.spring_forces[side];  // Start unloading at the allocated force.
  }
  return out;
}

const char* JumpStateMachine::phaseName(JumpPhase phase)
{
  switch (phase)
  {
    case JumpPhase::IDLE: return "IDLE";
    case JumpPhase::PRELOAD: return "PRELOAD";
    case JumpPhase::DRIVE: return "DRIVE";
    case JumpPhase::AIRBORNE: return "AIRBORNE";
    case JumpPhase::LANDING: return "LANDING";
  }
  return "UNKNOWN";
}
}  // namespace rm_chassis_controllers
