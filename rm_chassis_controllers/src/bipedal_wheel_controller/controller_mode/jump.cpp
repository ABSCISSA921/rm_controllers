#include "bipedal_wheel_controller/controller_mode/jump.h"

#include <algorithm>
#include <cmath>

namespace rm_chassis_controllers
{
constexpr double JumpParams::kContactMaxAge, JumpParams::kJointTorqueBudget, JumpParams::kMotorTorqueMax;
constexpr double JumpParams::kMotorTorqueHighSpeed, JumpParams::kMotorDerateSpeedStart, JumpParams::kMotorDerateSpeedEnd;
constexpr double JumpParams::kWheelTorqueLimit, JumpParams::kSwingTorqueLimit, JumpParams::kAxialForceMin;
constexpr double JumpParams::kAxialForceMax, JumpParams::kSupportBias;

namespace
{
constexpr double kPreloadMinTime = 0.04, kPreloadReadyError = 0.015, kPreloadLengthMax = 0.20;
constexpr double kPreloadKp = 800.0, kPreloadKd = 70.0;
constexpr double kDriveForceRamp = 0.025, kDriveTimeout = 0.18, kConeFactor = 0.95;
constexpr double kDriveDiffKp = 18.0, kDriveDiffKd = 1.5;
constexpr double kReleaseTime = 0.014, kReleaseGroundTimeout = 0.08;
constexpr double kAirTuckTime = 0.13, kAirThetaTime = 0.18, kAirTpLimit = 3.0, kAirTpSlew = 100.0, kFlightTimeout = 1.0;
constexpr double kLandingHold = 0.05, kAbortSettleTime = 0.25, kLandingMaxTimeout = 1.0, kGroundTpSlew = 400.0;
constexpr double kWheelRadiusFallback = 0.06;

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
    cooldown, thrust_force, thrust_length, drive_kp, drive_kd, theta_eq_launch_max, preload_tilt_wait_max,
    cone_exit_angle, tuck_length, air_extend, air_extend_start, air_extend_time, air_kp, air_kd, air_theta_kp,
    air_theta_kd, air_body_kd, landing_v_hold, landing_v_blend, landing_kp_init, landing_kd, landing_shrink_time,
    landing_pitch_kd
  };
  for (double value : positive)
    if (!std::isfinite(value) || value <= 0.0)
      return false;
  return std::isfinite(drive_pitch_target) && std::isfinite(drive_rate_target) && std::isfinite(air_theta) &&
         tuck_length >= 0.11 && tuck_length <= 0.14 && thrust_length > tuck_length && thrust_length <= 0.345 &&
         air_extend > tuck_length && air_extend <= 0.345;
}

void JumpStateMachine::reset(bool request_level)
{
  phase_ = JumpPhase::IDLE;
  previous_request_ = request_level;
  was_air_ = airborne_confirmed_ = false;
  phase_time_ = air_time_ = 0.0;
  integral_ = 10.0;
  prev_tp_.setZero();
  prev_F_.setConstant(JumpParams::kSupportBias);
  prev_length_ref_.setConstant(params_.tuck_length);
  release_F_.setConstant(JumpParams::kSupportBias);
  tuck_start_.setConstant(params_.tuck_length);
  air_pose_.setZero();
  land_length_.setConstant(0.15);
}

JumpStateMachine::Decision JumpStateMachine::stepPhase(const ChassisState& state, const Command& cmd)
{
  Decision out;
  const bool rising = cmd.request && !previous_request_;
  previous_request_ = cmd.request;

  const bool fresh = std::isfinite(state.contact.sample_time) && cmd.time >= state.contact.sample_time &&
                     cmd.time - state.contact.sample_time <= JumpParams::kContactMaxAge;
  std::array<bool, 2> valid, contact, air, air_candidate;
  for (int side = 0; side < 2; ++side)
  {
    const auto& leg = state.contact.legs[side];
    valid[side] = fresh && leg.valid;
    contact[side] = valid[side] && leg.state == ContactState::CONTACT;
    air[side] = valid[side] && leg.state == ContactState::AIRBORNE;
    air_candidate[side] = valid[side] && leg.airborne_candidate;
  }
  const bool both_contact = contact[0] && contact[1], both_air = air[0] && air[1];
  const bool confirmed_any_ground = contact[0] || contact[1], any_air_candidate = air_candidate[0] || air_candidate[1];
  const bool geometry = state.length.allFinite() && (state.length.array() >= 0.095).all() &&
                        (state.length.array() <= 0.345).all();
  const double dt = std::isfinite(state.dt) && state.dt > 0.0 ? state.dt : 0.001;
  const Eigen::Vector2d theta(state.x[THETA_L], state.x[THETA_R]);
  const Eigen::Vector2d eq_theta(cmd.equilibrium[THETA_L], cmd.equilibrium[THETA_R]);

  auto enterLanding = [&](bool landed_from_air) {
    phase_ = JumpPhase::LANDING;
    phase_time_ = 0.0;
    was_air_ = landed_from_air;
    land_length_ = state.length;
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
    was_air_ = airborne_confirmed_ = false;
    prev_tp_.setZero();
    prev_F_.setConstant(JumpParams::kSupportBias);
    prev_length_ref_ = state.length;
    release_F_.setConstant(JumpParams::kSupportBias);
    integral_ = cmd.normal_leg_imax;
  }
  else if (active())
  {
    phase_time_ += dt;
    const double phi = std::max(std::abs(theta[0]), std::abs(theta[1]));

    if (phase_ == JumpPhase::PRELOAD)
    {
      const bool ready = phase_time_ >= kPreloadMinTime &&
                         (state.length.array() - params_.tuck_length).abs().maxCoeff() < kPreloadReadyError;
      if (ready && (theta - eq_theta).cwiseAbs().maxCoeff() <= params_.theta_eq_launch_max)
      {
        phase_ = JumpPhase::DRIVE;
        phase_time_ = 0.0;
        prev_tp_.setConstant(0.5 * (prev_tp_[0] + prev_tp_[1]));
      }
      else if (phase_time_ >= params_.preload_tilt_wait_max)
      {
        enterLanding(false);
      }
    }
    else if (phase_ == JumpPhase::DRIVE)
    {
      if (phi >= params_.cone_exit_angle)
      {
        enterLanding(false);
      }
      else if (state.length.maxCoeff() >= params_.thrust_length || phase_time_ >= kDriveTimeout || any_air_candidate)
      {
        phase_ = JumpPhase::AIRBORNE;
        phase_time_ = air_time_ = 0.0;
        airborne_confirmed_ = false;
        release_F_ = prev_F_;
        tuck_start_ = state.length;
      }
    }
    else if (phase_ == JumpPhase::AIRBORNE)
    {
      if (!airborne_confirmed_)
      {
        if (both_air && phase_time_ >= kReleaseTime)
        {
          airborne_confirmed_ = was_air_ = true;
          air_time_ = 0.0;
          air_pose_ = theta;
        }
        else if (both_contact && phase_time_ >= kReleaseGroundTimeout)
        {
          enterLanding(false);
        }
      }
      else
      {
        air_time_ += dt;
        if (confirmed_any_ground || air_time_ >= kFlightTimeout)
          enterLanding(true);
      }
    }
    else if (phase_ == JumpPhase::LANDING)
    {
      const double done_time = was_air_ ? (kLandingHold + params_.landing_shrink_time) : kAbortSettleTime;
      if ((both_contact && phase_time_ >= done_time) || phase_time_ >= kLandingMaxTimeout)
      {
        phase_ = JumpPhase::IDLE;
        next_request_time_ = cmd.time + params_.cooldown;
        out.returned_idle = true;
      }
    }
  }

  out.phase = phase_;
  out.active = active();
  out.was_air = was_air_;
  out.ground_control =
      (phase_ == JumpPhase::PRELOAD) || (phase_ == JumpPhase::LANDING && (!was_air_ || phase_time_ >= kLandingHold));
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
  out.length_ref = prev_length_ref_;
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
                                                          const Input4& lqr_u,
                                                          const std::array<Eigen::Matrix2d, 2>& jacobians,
                                                          const Eigen::Vector2d& spring_forces)
{
  const double dt = std::isfinite(state.dt) && state.dt > 0.0 ? state.dt : 0.001;
  const double wheel_r = cmd.wheel_radius > 0.0 ? cmd.wheel_radius : kWheelRadiusFallback;
  const Eigen::Vector2d &L = state.length, &dL = state.dlength, &rate = cmd.filtered_world_rate, &mech = cmd.mech_angle;
  const Eigen::Vector2d theta(state.x[THETA_L], state.x[THETA_R]);
  const double pitch = state.x[BODY_PITCH], dp = state.x[BODY_RATE];
  const Eigen::Vector2d ground_tw(bound(lqr_u[0], -JumpParams::kWheelTorqueLimit, JumpParams::kWheelTorqueLimit),
                                  bound(lqr_u[1], -JumpParams::kWheelTorqueLimit, JumpParams::kWheelTorqueLimit));
  const double phi = std::max(std::abs(theta[0]), std::abs(theta[1]));
  const double cone =
      kConeFactor * (JumpParams::kWheelTorqueLimit / wheel_r) / std::max(std::sin(std::min(phi, M_PI / 2.0)), 1e-4);

  Eigen::Vector2d Lref = prev_length_ref_, F = Eigen::Vector2d::Zero(), tp = lqr_u.tail<2>(), tw = ground_tw;

  if (phase_ == JumpPhase::PRELOAD)
  {
    for (int side = 0; side < 2; ++side)
    {
      const double safe = (0.115 + 0.25 * std::abs(std::sin(pitch)) + 0.155 * std::abs(std::sin(state.roll))) /
                          std::max(0.5, std::cos(theta[side]));
      Lref[side] = bound(std::max(params_.tuck_length, safe), params_.tuck_length, kPreloadLengthMax);
      F[side] = JumpParams::kSupportBias / std::max(0.6, std::cos(mech[side])) + kPreloadKp * (Lref[side] - L[side]) -
                kPreloadKd * dL[side];
    }
  }
  else if (phase_ == JumpPhase::DRIVE)
  {
    const double ramp = smoothStep((phase_time_ + dt) / kDriveForceRamp);
    Lref.setConstant(params_.thrust_length);
    F.setConstant(std::min(cone, JumpParams::kSupportBias + ramp * (params_.thrust_force - JumpParams::kSupportBias)));
    const double drive_body = bound(
        params_.drive_kp * (pitch - params_.drive_pitch_target) + params_.drive_kd * (dp - params_.drive_rate_target),
        -JumpParams::kSwingTorqueLimit, JumpParams::kSwingTorqueLimit);
    const double sync = kDriveDiffKp * (theta[1] - theta[0]) + kDriveDiffKd * (rate[1] - rate[0]);
    tp[0] = bound(drive_body + sync, -JumpParams::kSwingTorqueLimit, JumpParams::kSwingTorqueLimit);
    tp[1] = bound(drive_body - sync, -JumpParams::kSwingTorqueLimit, JumpParams::kSwingTorqueLimit);
  }
  else if (phase_ == JumpPhase::AIRBORNE)
  {
    Eigen::Vector2d dLref = Eigen::Vector2d::Zero();
    if (!airborne_confirmed_ || air_time_ < params_.air_extend_start)
    {
      const double u = (airborne_confirmed_ ? (kReleaseTime + air_time_) : phase_time_) / kAirTuckTime;
      const Eigen::Vector2d span = Eigen::Vector2d::Constant(params_.tuck_length) - tuck_start_;
      Lref = tuck_start_ + smoothStep(u) * span;
      dLref = dSmoothStep(u, kAirTuckTime) * span;
    }
    else
    {
      const double u = (air_time_ - params_.air_extend_start) / params_.air_extend_time;
      const double span = params_.air_extend - params_.tuck_length;
      Lref.setConstant(params_.tuck_length + smoothStep(u) * span);
      dLref.setConstant(dSmoothStep(u, params_.air_extend_time) * span);
    }
    const double body_tp = params_.air_body_kd * dp;
    if (!airborne_confirmed_)
    {
      const double a = smoothStep(phase_time_ / kReleaseTime);
      for (int side = 0; side < 2; ++side)
      {
        const double air_f = params_.air_kp * (Lref[side] - L[side]) + params_.air_kd * (dLref[side] - dL[side]);
        F[side] = (1.0 - a) * release_F_[side] + a * air_f;
        tw[side] = (1.0 - a) * ground_tw[side];
      }
      tp.setConstant(bound(body_tp, -kAirTpLimit, kAirTpLimit));
    }
    else
    {
      const double a_th = smoothStep(air_time_ / kAirThetaTime);
      for (int side = 0; side < 2; ++side)
      {
        F[side] = params_.air_kp * (Lref[side] - L[side]) + params_.air_kd * (dLref[side] - dL[side]);
        const double theta_ref = (1.0 - a_th) * air_pose_[side] + a_th * params_.air_theta;
        tp[side] = bound(body_tp + params_.air_theta_kp * (theta_ref - theta[side]) - params_.air_theta_kd * rate[side],
                         -kAirTpLimit, kAirTpLimit);
      }
      tw.setZero();
    }
  }
  else  // LANDING (or IDLE fallback)
  {
    const double hold = was_air_ ? kLandingHold : 0.0;
    const double shrink = was_air_ ? params_.landing_shrink_time : kAbortSettleTime;
    const double a = smoothStep(std::max(0.0, phase_time_ - hold) / shrink), w = was_air_ ? (1.0 - a) : 0.0;
    Lref = (1.0 - a) * land_length_ + a * Eigen::Vector2d::Constant(cmd.ordinary_length);
    const double kp_eff = cmd.normal_leg_kp + w * (params_.landing_kp_init - cmd.normal_leg_kp);
    const double kd_eff = cmd.normal_leg_kd + (1.0 - a) * (params_.landing_kd - cmd.normal_leg_kd);
    const double support = cmd.normal_gravity + (1.0 - a) * (JumpParams::kSupportBias - cmd.normal_gravity);
    integral_ = bound(integral_ + cmd.normal_leg_ki * (Lref.mean() - L.mean()) * dt, 0.0, cmd.normal_leg_imax);
    for (int side = 0; side < 2; ++side)
    {
      F[side] = support / std::max(0.6, std::cos(mech[side])) + kp_eff * (Lref.mean() - L.mean()) + a * integral_ -
                kd_eff * dL[side];
      tp[side] = bound(lqr_u[2 + side] + w * params_.landing_pitch_kd * dp, -JumpParams::kSwingTorqueLimit,
                       JumpParams::kSwingTorqueLimit);
    }
  }

  if (phase_ != JumpPhase::AIRBORNE)
  {
    F[0] += cmd.roll_force - cmd.turning_force[0];
    F[1] -= cmd.roll_force - cmd.turning_force[1];
  }
  if (phase_ == JumpPhase::DRIVE)
    F = F.cwiseMin(cone);
  F[0] = bound(F[0], JumpParams::kAxialForceMin, JumpParams::kAxialForceMax);
  F[1] = bound(F[1], JumpParams::kAxialForceMin, JumpParams::kAxialForceMax);

  const double slew = (phase_ == JumpPhase::AIRBORNE ? kAirTpSlew : kGroundTpSlew) * dt;
  if (phase_ != JumpPhase::PRELOAD)
    for (int side = 0; side < 2; ++side)
      tp[side] = prev_tp_[side] + bound(tp[side] - prev_tp_[side], -slew, slew);

  prev_tp_ = tp;
  prev_F_ = F;
  prev_length_ref_ = Lref;

  Output out;
  out.tw = tw;
  out.length_ref = Lref;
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
