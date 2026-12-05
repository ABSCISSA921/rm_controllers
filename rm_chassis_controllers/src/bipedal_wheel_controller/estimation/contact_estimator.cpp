#include "bipedal_wheel_controller/estimation/contact_estimator.h"
#include "bipedal_wheel_controller/vmc/VMC.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace rm_chassis_controllers
{
bool ContactEstimator::configure(const Params& params)
{
  const double positive[] = { params.length_scale, params.length_min, params.length_max, params.min_jacobian_rcond,
                              params.filter_tau, params.max_sample_gap, params.alignment_tolerance,
                              params.contact_force, params.airborne_dwell, params.contact_dwell };
  configured_ = params.effective_inertia_mass.allFinite() && (params.effective_inertia_mass.array() > 0.).all() &&
                params.link_gravity_mass.allFinite() && (params.link_gravity_mass.array() >= 0.).all() &&
                params.imu_position_base.allFinite() && params.virtual_hip_base[0].allFinite() &&
                params.virtual_hip_base[1].allFinite() && params.length_max > params.length_min &&
                params.min_jacobian_rcond <= 1. && std::isfinite(params.warmup_time) && params.warmup_time >= 0. &&
                std::isfinite(params.airborne_force) && params.airborne_force >= 0. &&
                params.contact_force > params.airborne_force;
  for (double value : positive)
    configured_ = configured_ && std::isfinite(value) && value > 0.;
  params_ = params;
  reset();
  return configured_;
}

void ContactEstimator::reset()
{
  samples_ = 0;
  legs_history_ = {};
}

ContactEstimate ContactEstimator::update(const Input& input)
{
  ContactEstimate output;
  output.available_time = input.time;
  if (!configured_ || !std::isfinite(input.time))
  {
    reset();
    return output;
  }
  if (samples_ > 0)
  {
    const double dt = input.time - samples_history_[samples_ - 1].time;
    if (!(dt > 0. && dt <= params_.max_sample_gap))
      reset();
  }
  if (samples_ == 3)
  {
    samples_history_[0] = samples_history_[1];
    samples_history_[1] = samples_history_[2];
    samples_ = 2;
  }
  samples_history_[samples_++] = input;
  if (samples_ < 3)
    return output;

  const auto& a = samples_history_[0];
  const auto& b = samples_history_[1];
  const auto& c = samples_history_[2];
  output.sample_time = b.time;
  const Input* effort = nullptr;
  const Input* acceleration = nullptr;
  for (const auto& sample : samples_history_)
  {
    if (std::abs(sample.effort_time - b.time) <= params_.alignment_tolerance &&
        (!effort || std::abs(sample.effort_time - b.time) < std::abs(effort->effort_time - b.time)))
      effort = &sample;
    if (std::abs(sample.acceleration_time - b.time) <= params_.alignment_tolerance &&
        (!acceleration || std::abs(sample.acceleration_time - b.time) <
                              std::abs(acceleration->acceleration_time - b.time)))
      acceleration = &sample;
  }
  const double h1 = b.time - a.time, h2 = c.time - b.time;
  // Derivative of the quadratic interpolant at b.time, also correct for unequal intervals.
  const double wa = -h2 / (h1 * (h1 + h2));
  const double wb = (h2 - h1) / (h1 * h2);
  const double wc = h1 / (h2 * (h1 + h2));
  const Eigen::Vector3d alpha = wa * a.angular_velocity_base + wb * b.angular_velocity_base +
                                 wc * c.angular_velocity_base;
  const auto& omega = b.angular_velocity_base;
  const bool common_valid = effort && acceleration && b.rotation_world_base.allFinite() &&
                            omega.allFinite() && alpha.allFinite() && acceleration->specific_force_base.allFinite();
  const double beta = -std::expm1(-h1 / params_.filter_tau);
  for (int side = 0; side < 2; ++side)
  {
    auto& result = output.legs[side];
    auto& history = legs_history_[side];
    const auto& leg = b.legs[side];
    LegForce force;
    const double length_acc = wa * a.legs[side].length_rate + wb * leg.length_rate + wc * c.legs[side].length_rate;
    const double angle_acc = wa * a.legs[side].angle_rate + wb * leg.angle_rate + wc * c.legs[side].angle_rate;
    const bool valid = common_valid && a.legs[side].valid && leg.valid && c.legs[side].valid &&
                       effort->legs[side].valid && leg.length >= params_.length_min && leg.length <= params_.length_max &&
                       std::isfinite(leg.angle) && std::isfinite(leg.length_rate) && std::isfinite(leg.angle_rate) &&
                       std::isfinite(leg.spring_force) && std::isfinite(length_acc) && std::isfinite(angle_acc) &&
                       VMC::solveVirtualForce(leg.jacobian, params_.length_scale, effort->legs[side].effort,
                                              force, params_.min_jacobian_rcond);
    if (!valid)
    {
      history = {};
      continue;
    }
    const double s = std::sin(leg.angle), co = std::cos(leg.angle), length = leg.length;
    const Eigen::Vector3d radial(-s, 0., -co), tangent(-co, 0., s);
    const Eigen::Vector3d imu_to_hip = params_.virtual_hip_base[side] - params_.imu_position_base;
    const Eigen::Vector3d imu_to_wheel = imu_to_hip + length * radial;
    const Eigen::Vector3d relative_rate = leg.length_rate * radial + length * leg.angle_rate * tangent;
    const Eigen::Vector3d relative_acc = (length_acc - length * leg.angle_rate * leg.angle_rate) * radial +
        (2. * leg.length_rate * leg.angle_rate + length * angle_acc) * tangent;
    const Eigen::Vector3d wheel_specific_acc = b.rotation_world_base *
        (acceleration->specific_force_base + alpha.cross(imu_to_wheel) +
         omega.cross(omega.cross(imu_to_wheel)) + 2. * omega.cross(relative_rate) + relative_acc);
    const Eigen::Vector3d hip_specific_acc = b.rotation_world_base *
        (acceleration->specific_force_base + alpha.cross(imu_to_hip) +
         omega.cross(omega.cross(imu_to_hip)));
    // Separate distal inertia from the equivalent link static load. Both terms
    // vanish in nonrotating free fall without relative leg motion; a constant
    // link weight would instead invent support.
    const double inertia = params_.effective_inertia_mass[side] * wheel_specific_acc.z() +
                           params_.link_gravity_mass[side] * hip_specific_acc.z();
    const double load = -(b.rotation_world_base *
        ((force.F + leg.spring_force) * radial + force.Tp / length * tangent)).z();
    if (!std::isfinite(load) || !std::isfinite(inertia))
    {
      history = {};
      continue;
    }
    result.force_raw = load + inertia;
    result.inertial_force_raw = inertia;
    result.wheel_specific_force_z = wheel_specific_acc.z();
    result.hip_specific_force_z = hip_specific_acc.z();
    result.filter_reset = !history.initialized;
    if (!history.initialized)
    {
      history.load = load;
      history.inertia = inertia;
      history.initialized = true;
    }
    else
    {
      // Match complete world-z terms, not differently filtered components before a moving rotation.
      history.load += beta * (load - history.load);
      history.inertia += beta * (inertia - history.inertia);
      history.age += h1;
    }
    result.force = history.load + history.inertia;
    result.valid = history.age + 1e-12 >= params_.warmup_time;
    if (!result.valid)
      continue;
    result.airborne_candidate = result.force <= params_.airborne_force;
    result.contact_candidate = result.force >= params_.contact_force;
    history.air_time = result.airborne_candidate
        ? std::min(params_.airborne_dwell, history.air_candidate ? history.air_time + h1 : history.air_time)
        : std::max(0., history.air_time - 3. * h1);
    history.contact_time = result.contact_candidate
        ? std::min(params_.contact_dwell, history.contact_candidate ? history.contact_time + h1 : history.contact_time)
        : std::max(0., history.contact_time - 3. * h1);
    history.air_candidate = result.airborne_candidate;
    history.contact_candidate = result.contact_candidate;
    if (history.air_time + 1e-12 >= params_.airborne_dwell)
    {
      history.state = ContactState::AIRBORNE;
      history.contact_time = 0.;
    }
    else if (history.contact_time + 1e-12 >= params_.contact_dwell)
    {
      history.state = ContactState::CONTACT;
      history.air_time = 0.;
    }
    result.state = history.state;
  }
  return output;
}
}  // namespace rm_chassis_controllers
