#include "bipedal_wheel_controller/controller_mode/jump.h"

#include <algorithm>
#include <cmath>

namespace rm_chassis_controllers
{
constexpr double JumpParams::kContactMaxAge, JumpParams::kJointTorqueBudget, JumpParams::kMotorTorqueMax;
constexpr double JumpParams::kMotorTorqueHighSpeed, JumpParams::kMotorDerateSpeedStart, JumpParams::kMotorDerateSpeedEnd;
constexpr double JumpParams::kWheelTorqueLimit, JumpParams::kSwingTorqueLimit, JumpParams::kAxialForceMin;
constexpr double JumpParams::kAxialForceMax;

namespace
{
constexpr double kPreloadMinTime = 0.04, kPreloadReadyError = 0.013, kPreloadReadyRate = 0.15,
                 kPreloadLengthMax = 0.20;
constexpr double kDriveTimeout = 0.18, kConeFactor = 1.40;
constexpr double kDriveDiffKp = 18.0, kDriveDiffKd = 1.5;
constexpr double kDriveWheelThetaKp = 10.0, kDriveWheelThetaKd = 0.9, kDriveWheelVelKp = 0.8;
constexpr double kDriveWheelYawLimit = 0.8, kDriveWheelTorqueLimit = 3.0;
constexpr double kAirTpLimit = 3.0, kAirTpSlew = 100.0, kFlightTimeout = 1.0;
constexpr double kAirWheelTorqueLimit = 1.0, kAirThetaMax = 0.22;
constexpr double kAirPitchCompMax = 0.18, kAirMechMax = 0.35;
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
    cooldown,        preload_length,      thrust_force,          thrust_length,   drive_force_ramp,
    drive_kp,        drive_kd,            theta_eq_launch_max,   preload_tilt_wait_max, cone_exit_angle,
    release_time,    tuck_length,         air_tuck_time,         air_extend,      air_extend_start,
    air_extend_time, air_kp,              air_kd,                air_theta_time,  air_theta_kp,
    air_theta_kd,    air_body_kd,         landing_v_hold,        landing_v_blend, landing_kp_init,
    landing_kd,      landing_shrink_time, landing_pitch_kd
  };
  for (double value : positive)
    if (!std::isfinite(value) || value <= 0.0)
      return false;
  const double non_negative[] = { min_air_time, air_theta_vel_gain, air_wheel_kp, landing_hold };
  for (double value : non_negative)
    if (!std::isfinite(value) || value < 0.0)
      return false;
  return std::isfinite(drive_pitch_target) && std::isfinite(drive_rate_target) && std::isfinite(air_theta) &&
         preload_length >= 0.11 && preload_length <= kPreloadLengthMax && thrust_length > preload_length &&
         tuck_length >= 0.11 && tuck_length <= 0.14 && thrust_length > tuck_length && thrust_length <= 0.345 &&
         air_extend > tuck_length && air_extend <= 0.345;
}

void JumpStateMachine::reset(bool request_level)
{
  phase_ = JumpPhase::IDLE;
  previous_request_ = request_level;
  was_air_ = airborne_confirmed_ = air_extending_ = false;
  phase_time_ = air_time_ = length_start_time_ = 0.0;
  integral_ = 0.0;
  air_speed_ = 0.0;
  air_pitch_comp_ = 0.0;
  prev_tp_.setZero();
  prev_F_.setZero();
  prev_length_ref_.setZero();
  length_start_.setZero();
  release_F_.setZero();
  air_pose_.setZero();
}

JumpStateMachine::Decision JumpStateMachine::stepPhase(const ChassisState& state, const Command& cmd)
{
  Decision out;
  const bool rising = cmd.request && !previous_request_;
  previous_request_ = cmd.request;

  const bool fresh = std::isfinite(state.contact.sample_time) && cmd.time >= state.contact.sample_time &&
                     cmd.time - state.contact.sample_time <= JumpParams::kContactMaxAge;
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
  const bool geometry = state.length.allFinite() && (state.length.array() >= 0.095).all() &&
                        (state.length.array() <= 0.345).all();
  const double dt = std::isfinite(state.dt) && state.dt > 0.0 ? state.dt : 0.001;
  const Eigen::Vector2d theta(state.x[THETA_L], state.x[THETA_R]);
  const Eigen::Vector2d eq_theta(cmd.equilibrium[THETA_L], cmd.equilibrium[THETA_R]);

  auto enterLanding = [&](bool landed_from_air) {
    phase_ = JumpPhase::LANDING;
    phase_time_ = 0.0;
    was_air_ = landed_from_air;
    length_start_ = prev_length_ref_;
    integral_ = landed_from_air ? bound(0.0, cmd.normal_leg_imin, cmd.normal_leg_imax)
                                : bound(cmd.normal_leg_integral, cmd.normal_leg_imin, cmd.normal_leg_imax);
    if (landed_from_air)
    {
      prev_tp_.setZero();
      out.entered_landing = true;
    }
  };

  if (!active() && rising && params_.enabled && params_.valid() && cmd.ready && !cmd.blocked && both_contact &&
      geometry && cmd.ground_allowed && state.velocity_valid && cmd.time >= next_request_time_ &&
      std::isfinite(state.dt) && state.dt > 0.0)
  {
    phase_ = JumpPhase::PRELOAD;
    phase_time_ = air_time_ = 0.0;
    was_air_ = airborne_confirmed_ = air_extending_ = false;
    air_speed_ = 0.0;
    air_pitch_comp_ = 0.0;
    prev_tp_.setZero();
    prev_F_.setConstant(cmd.normal_gravity);
    release_F_.setConstant(cmd.normal_gravity);
    integral_ = bound(cmd.normal_leg_integral, cmd.normal_leg_imin, cmd.normal_leg_imax);
  }
  else if (active())
    phase_time_ += dt;

  if (phase_ == JumpPhase::PRELOAD)
  {
    for (int side = 0; side < 2; ++side)
    {
      const double safe =
          (0.105 + 0.25 * std::abs(std::sin(state.x[BODY_PITCH])) + 0.155 * std::abs(std::sin(state.roll))) /
          std::max(0.5, std::cos(theta[side]));
      out.length_ref[side] = bound(std::max(params_.preload_length, safe), params_.preload_length, kPreloadLengthMax);
    }
    const bool ready = phase_time_ >= kPreloadMinTime &&
                       (state.length - out.length_ref).cwiseAbs().maxCoeff() < kPreloadReadyError &&
                       state.dlength.cwiseAbs().maxCoeff() < kPreloadReadyRate;
    if (ready && (theta - eq_theta).cwiseAbs().maxCoeff() <= params_.theta_eq_launch_max)
    {
      phase_ = JumpPhase::DRIVE;
      phase_time_ = 0.0;
      air_speed_ = std::isfinite(state.x[V]) ? state.x[V] : 0.0;
      prev_tp_.setConstant(
          bound(0.5 * (prev_tp_[0] + prev_tp_[1]), -JumpParams::kSwingTorqueLimit, JumpParams::kSwingTorqueLimit));
    }
    else if (phase_time_ >= params_.preload_tilt_wait_max)
      enterLanding(false);
  }
  else if (phase_ == JumpPhase::DRIVE)
  {
    const double phi = theta.cwiseAbs().maxCoeff();
    if (phi >= params_.cone_exit_angle)
      enterLanding(false);
    else if (state.length.maxCoeff() >= params_.thrust_length || phase_time_ >= kDriveTimeout || any_air_candidate)
    {
      phase_ = JumpPhase::AIRBORNE;
      phase_time_ = air_time_ = length_start_time_ = 0.0;
      airborne_confirmed_ = air_extending_ = false;
      air_pitch_comp_ = 0.0;
      release_F_ = prev_F_;
      length_start_ = prev_length_ref_;
    }
  }
  else if (phase_ == JumpPhase::AIRBORNE)
  {
    if (!airborne_confirmed_)
    {
      if (both_air && phase_time_ >= params_.release_time)
      {
        airborne_confirmed_ = was_air_ = true;
        air_time_ = 0.0;
        air_pose_ = cmd.mech_angle;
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
  else if (phase_ == JumpPhase::LANDING)
  {
    const double done_time = was_air_ ? (params_.landing_hold + params_.landing_shrink_time) : kAbortSettleTime;
    if ((both_contact && phase_time_ >= done_time) || phase_time_ >= kLandingMaxTimeout)
    {
      phase_ = JumpPhase::IDLE;
      next_request_time_ = cmd.time + params_.cooldown;
      out.returned_idle = true;
    }
  }

  // Generate the references for the resulting phase before any control or posture routing.
  out.theta_ref = eq_theta;
  switch (phase_)
  {
    case JumpPhase::IDLE:
      out.length_ref.setConstant(cmd.ordinary_length);
      break;
    case JumpPhase::PRELOAD:
      break;  // The readiness check above used this cycle's posture-adjusted target.
    case JumpPhase::DRIVE:
      out.length_ref.setConstant(params_.thrust_length);
      break;
    case JumpPhase::AIRBORNE:
    {
      if (!air_extending_)
        air_pitch_comp_ = bound(state.x[BODY_PITCH], -kAirPitchCompMax, kAirPitchCompMax);
      if (airborne_confirmed_ && !air_extending_ && air_time_ >= params_.air_extend_start)
      {
        air_extending_ = true;
        length_start_ = prev_length_ref_;
        length_start_time_ = phase_time_;
      }
      // Confirmation does not restart the tuck clock. Each new segment begins at the last reference.
      const double duration = air_extending_ ? params_.air_extend_time : params_.air_tuck_time;
      const double target = air_extending_ ? params_.air_extend : params_.tuck_length;
      const double u = (phase_time_ - length_start_time_) / duration;
      const Eigen::Vector2d span = Eigen::Vector2d::Constant(target) - length_start_;
      out.length_ref = length_start_ + smoothStep(u) * span;
      out.dlength_ref = dSmoothStep(u, duration) * span;
      const double a_th = smoothStep(air_time_ / params_.air_theta_time);
      const double theta_bound = std::max(kAirThetaMax, std::abs(params_.air_theta));
      const double world_theta_target =
          bound(params_.air_theta - params_.air_theta_vel_gain * air_speed_, -theta_bound, theta_bound);
      const double mech_bound = std::max(kAirMechMax, theta_bound + kAirPitchCompMax);
      const double air_mech_target = bound(world_theta_target - air_pitch_comp_, -mech_bound, mech_bound);
      out.theta_ref = (1.0 - a_th) * air_pose_ + a_th * Eigen::Vector2d::Constant(air_mech_target);
      break;
    }
    case JumpPhase::LANDING:
    {
      const double hold = was_air_ ? params_.landing_hold : 0.0;
      const double shrink = was_air_ ? params_.landing_shrink_time : kAbortSettleTime;
      const double u = std::max(0.0, phase_time_ - hold) / shrink;
      const Eigen::Vector2d span = Eigen::Vector2d::Constant(cmd.ordinary_length) - length_start_;
      out.landing_blend = smoothStep(u);
      out.length_ref = length_start_ + out.landing_blend * span;
      out.dlength_ref = dSmoothStep(u, shrink) * span;
      break;
    }
  }

  out.phase = phase_;
  out.active = active();
  out.was_air = was_air_;
  out.ground_control =
      (phase_ == JumpPhase::PRELOAD) || (phase_ == JumpPhase::LANDING && (!was_air_ || phase_time_ >= params_.landing_hold));
  out.integrate_position = (phase_ == JumpPhase::PRELOAD || phase_ == JumpPhase::LANDING);
  out.landing_active = (phase_ == JumpPhase::LANDING && was_air_);
  if (out.landing_active)
  {
    const double beta_v = smoothStep(std::max(0.0, phase_time_ - params_.landing_v_hold) / params_.landing_v_blend);
    out.v_ref = (1.0 - beta_v) * state.x[V] + beta_v * cmd.velocity;
  }
  else
  {
    out.v_ref = cmd.velocity;
  }
  prev_length_ref_ = out.length_ref;
  out.integral = integral_;
  return out;
}

JumpAllocation JumpStateMachine::allocateLeg(const Eigen::Matrix2d& jacobian, double spring_force,
                                             double desired_total_force, double desired_tp,
                                             const Eigen::Vector2d& raw_dq, const Eigen::Vector2d* joint_cap_override)
{
  Eigen::Vector2d cap;
  for (int j = 0; j < 2; ++j)
  {
    if (joint_cap_override != nullptr)
      cap[j] = bound((*joint_cap_override)[j], 0.0, JumpParams::kJointTorqueBudget);
    else
    {
      const double derate = bound((std::abs(raw_dq[j]) - JumpParams::kMotorDerateSpeedStart) /
                                      (JumpParams::kMotorDerateSpeedEnd - JumpParams::kMotorDerateSpeedStart),
                                  0.0, 1.0);
      cap[j] = std::min(JumpParams::kJointTorqueBudget,
                        JumpParams::kMotorTorqueMax -
                            (JumpParams::kMotorTorqueMax - JumpParams::kMotorTorqueHighSpeed) * derate);
    }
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
  if (lo_f <= hi_f + 1e-9)
  {
    result.motor_force = (lo_f >= hi_f) ? 0.5 * (lo_f + hi_f) : bound(des_fm, lo_f, hi_f);
    result.tp = tp;
    result.tau = jacobian.transpose() * Eigen::Vector2d(result.motor_force, result.tp);
  }
  else
  {
    result.tau = jacobian.transpose() * Eigen::Vector2d(des_fm, tp);
  }
  result.tau[0] = bound(result.tau[0], -cap[0], cap[0]);
  result.tau[1] = bound(result.tau[1], -cap[1], cap[1]);
  return result;
}

JumpStateMachine::Output JumpStateMachine::computeCommand(const ChassisState& state, const Command& cmd,
                                                          const Decision& decision, const Input4& lqr_u,
                                                          const std::array<Eigen::Matrix2d, 2>& jacobians,
                                                          const Eigen::Vector2d& spring_forces)
{
  if (decision.phase == JumpPhase::IDLE)
    return {};

  const double dt = std::isfinite(state.dt) && state.dt > 0.0 ? state.dt : 0.001;
  const double wheel_r = cmd.wheel_radius;
  const Eigen::Vector2d &L = state.length, &dL = state.dlength, &rate = cmd.filtered_world_rate, &mech = cmd.mech_angle;
  const Eigen::Vector2d theta(state.x[THETA_L], state.x[THETA_R]);
  const double pitch = state.x[BODY_PITCH], dp = state.x[BODY_RATE];
  const Eigen::Vector2d ground_tw(bound(lqr_u[0], -JumpParams::kWheelTorqueLimit, JumpParams::kWheelTorqueLimit),
                                  bound(lqr_u[1], -JumpParams::kWheelTorqueLimit, JumpParams::kWheelTorqueLimit));
  const double phi = std::max(std::abs(theta[0]), std::abs(theta[1]));
  const double cone =
      kConeFactor * (JumpParams::kWheelTorqueLimit / wheel_r) / std::max(std::sin(std::min(phi, M_PI / 2.0)), 1e-4);

  const auto& Lref = decision.length_ref;
  const auto& dLref = decision.dlength_ref;
  Eigen::Vector2d F = Eigen::Vector2d::Zero(), tp = lqr_u.tail<2>(), tw = ground_tw;

  if (decision.phase == JumpPhase::PRELOAD)
  {
    for (int side = 0; side < 2; ++side)
      F[side] = cmd.normal_gravity / std::max(0.6, std::cos(mech[side])) + cmd.preload_pid_force[side];
  }
  else if (decision.phase == JumpPhase::DRIVE)
  {
    const double ramp = smoothStep((phase_time_ + dt) / params_.drive_force_ramp);
    const double start_force = std::min(cmd.normal_gravity, params_.thrust_force);
    F.setConstant(std::min(cone, start_force + ramp * (params_.thrust_force - start_force)));
    const double drive_body = bound(
        params_.drive_kp * (pitch - params_.drive_pitch_target) + params_.drive_kd * (dp - params_.drive_rate_target),
        -JumpParams::kSwingTorqueLimit, JumpParams::kSwingTorqueLimit);
    const double sync = kDriveDiffKp * (theta[1] - theta[0]) + kDriveDiffKd * (rate[1] - rate[0]);
    tp[0] = bound(drive_body + sync, -JumpParams::kSwingTorqueLimit, JumpParams::kSwingTorqueLimit);
    tp[1] = bound(drive_body - sync, -JumpParams::kSwingTorqueLimit, JumpParams::kSwingTorqueLimit);
    const double yaw_diff = bound(0.5 * (ground_tw[0] - ground_tw[1]), -kDriveWheelYawLimit, kDriveWheelYawLimit);
    const double vel_term = kDriveWheelVelKp * (state.x[V] - cmd.velocity);
    for (int side = 0; side < 2; ++side)
    {
      const double raw_tw = kDriveWheelThetaKp * (theta[side] - cmd.equilibrium[THETA_L + 2 * side]) +
                            kDriveWheelThetaKd * rate[side] + vel_term + (side == 0 ? yaw_diff : -yaw_diff);
      tw[side] = bound(raw_tw, -kDriveWheelTorqueLimit, kDriveWheelTorqueLimit);
    }
  }
  else if (decision.phase == JumpPhase::AIRBORNE)
  {
    const double body_tp = params_.air_body_kd * dp;
    const Eigen::Vector2d mech_rate = rate - Eigen::Vector2d::Constant(dp);
    const double target_wheel_dq = air_speed_ / wheel_r;
    const Eigen::Vector2d air_tw(
        bound(params_.air_wheel_kp * (target_wheel_dq - cmd.wheel_dq[0]), -kAirWheelTorqueLimit, kAirWheelTorqueLimit),
        bound(params_.air_wheel_kp * (target_wheel_dq - cmd.wheel_dq[1]), -kAirWheelTorqueLimit, kAirWheelTorqueLimit));
    if (!decision.was_air)
    {
      const double a = smoothStep(phase_time_ / params_.release_time);
      for (int side = 0; side < 2; ++side)
      {
        const double air_f = params_.air_kp * (Lref[side] - L[side]) + params_.air_kd * (dLref[side] - dL[side]);
        F[side] = (1.0 - a) * release_F_[side] + a * air_f;
        tw[side] = (1.0 - a) * ground_tw[side] + a * air_tw[side];
      }
      tp.setConstant(bound(body_tp, -kAirTpLimit, kAirTpLimit));
    }
    else
    {
      for (int side = 0; side < 2; ++side)
      {
        F[side] = params_.air_kp * (Lref[side] - L[side]) + params_.air_kd * (dLref[side] - dL[side]);
        tp[side] = bound(body_tp + params_.air_theta_kp * (decision.theta_ref[side] - mech[side]) -
                             params_.air_theta_kd * mech_rate[side],
                         -kAirTpLimit, kAirTpLimit);
      }
      tw = air_tw;
    }
  }
  else if (decision.phase == JumpPhase::LANDING)
  {
    const double a = decision.landing_blend, w = decision.was_air ? (1.0 - a) : 0.0;
    const double kp_eff = cmd.normal_leg_kp + w * (params_.landing_kp_init - cmd.normal_leg_kp);
    const double kd_eff = cmd.normal_leg_kd + (1.0 - a) * (params_.landing_kd - cmd.normal_leg_kd);
    const double support = cmd.normal_gravity;
    const double s_lqr =
        (decision.was_air && params_.landing_hold > 1e-9) ? smoothStep(phase_time_ / params_.landing_hold) : 1.0;
    integral_ = bound(integral_ + cmd.normal_leg_ki * (Lref.mean() - L.mean()) * dt, cmd.normal_leg_imin,
                      cmd.normal_leg_imax);
    for (int side = 0; side < 2; ++side)
    {
      F[side] = support / std::max(0.6, std::cos(mech[side])) + kp_eff * (Lref.mean() - L.mean()) + a * integral_ -
                kd_eff * dL[side];
      tp[side] = bound((1.0 - s_lqr) * (params_.drive_kp * pitch) + s_lqr * lqr_u[2 + side] +
                           w * params_.landing_pitch_kd * dp,
                       -JumpParams::kSwingTorqueLimit, JumpParams::kSwingTorqueLimit);
    }
  }

  if (decision.phase != JumpPhase::AIRBORNE)
  {
    F[0] += cmd.roll_force - cmd.turning_force[0];
    F[1] -= cmd.roll_force - cmd.turning_force[1];
  }
  if (decision.phase == JumpPhase::DRIVE)
    F = F.cwiseMin(cone);
  F[0] = bound(F[0], JumpParams::kAxialForceMin, JumpParams::kAxialForceMax);
  F[1] = bound(F[1], JumpParams::kAxialForceMin, JumpParams::kAxialForceMax);

  const bool use_air_tp_slew = (decision.phase == JumpPhase::AIRBORNE) && decision.was_air &&
                               prev_tp_.cwiseAbs().maxCoeff() <= kAirTpLimit + 1e-9;
  const double slew = (use_air_tp_slew ? kAirTpSlew : kGroundTpSlew) * dt;
  if (decision.phase != JumpPhase::PRELOAD)
    for (int side = 0; side < 2; ++side)
      tp[side] = prev_tp_[side] + bound(tp[side] - prev_tp_[side], -slew, slew);

  prev_tp_ = tp;
  prev_F_ = F;

  Output out;
  out.tw = tw;
  for (int side = 0; side < 2; ++side)
  {
    const JumpAllocation alloc =
        allocateLeg(jacobians[side], spring_forces[side], F[side], tp[side], cmd.leg_dq.segment<2>(2 * side));
    out.leg_tau.segment<2>(2 * side) = alloc.tau;
    out.motor_force[side] = alloc.motor_force;
    out.tp[side] = alloc.tp;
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
