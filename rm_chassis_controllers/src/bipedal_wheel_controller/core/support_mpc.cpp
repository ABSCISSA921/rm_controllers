#include "bipedal_wheel_controller/core/support_mpc.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace rm_chassis_controllers
{
void SupportMpc::configure(const SupportMpcSettings& settings, double track)
{
  settings_ = settings;
  height_observer_.configure(settings.height_observer);
  const double dt = settings.prediction_dt;
  transition_.setIdentity();
  transition_(0, 1) = transition_(2, 3) = dt;
  Eigen::Matrix<double, 4, 2> input = Eigen::Matrix<double, 4, 2>::Zero();
  for (int side = 0; side < 2; ++side)
  {
    const double roll = (side == 0 ? 1. : -1.) * track / (2. * settings.roll_inertia);
    input(0, side) = .5 * dt * dt / settings.mass;
    input(1, side) = dt / settings.mass;
    input(2, side) = .5 * dt * dt * roll;
    input(3, side) = dt * roll;
  }
  const Eigen::Matrix4d cost = settings.weights.asDiagonal();
  const Eigen::Matrix2d effort = settings.force_weight * Eigen::Matrix2d::Identity();
  const double common = settings.common_force_change_weight, difference = settings.difference_force_change_weight;
  force_change_cost_ << common + difference, common - difference, common - difference, common + difference;
  force_change_cost_ *= .5;
  // Unconstrained infinite-horizon terminal cost; all work is outside update().
  terminal_ = cost;
  for (int i = 0; i < 2000; ++i)
  {
    const Eigen::Matrix<double, 2, 4> gain =
        (effort + input.transpose() * terminal_ * input).ldlt().solve(input.transpose() * terminal_ * transition_);
    const Eigen::Matrix4d next = cost + transition_.transpose() * terminal_ * (transition_ - input * gain);
    const double difference = (next - terminal_).norm() / next.norm();
    terminal_ = .5 * (next + next.transpose()).eval();
    if (difference < 1e-12) break;
  }
  Prediction prediction = Prediction::Zero();
  hessian_ = settings.force_weight * Hessian::Identity();
  for (int k = 0; k < HORIZON; ++k)
  {
    prediction = (transition_ * prediction).eval();
    prediction.block<4, 2>(0, 2 * k) += input;
    prediction_[k] = prediction;
    const Eigen::Matrix4d& weight = k == HORIZON - 1 ? terminal_ : cost;
    hessian_ += prediction.transpose() * weight * prediction;
    hessian_.block<2, 2>(2 * k, 2 * k) += force_change_cost_;
    if (k > 0)
    {
      hessian_.block<2, 2>(2 * k - 2, 2 * k - 2) += force_change_cost_;
      hessian_.block<2, 2>(2 * k, 2 * k - 2) -= force_change_cost_;
      hessian_.block<2, 2>(2 * k - 2, 2 * k) -= force_change_cost_;
    }
  }
  factor_.compute(hessian_);
  reset();
}

void SupportMpc::resetControl()
{
  initialized_ = false;
  previous_.setZero();
  height_observer_.reset();
}

void SupportMpc::reset()
{
  resetControl();
  stats_ = Stats{};
}

void SupportMpc::recordUpdateTime(double microseconds)
{
  ++stats_.update_calls;
  stats_.update_over_1ms += microseconds > 1000.;
  stats_.update_total_us += microseconds;
  stats_.update_max_us = std::max(stats_.update_max_us, microseconds);
}

SupportMpc::Result SupportMpc::solve(const Input& in)
{
  const auto start = std::chrono::steady_clock::now();
  Result result;
  const double dt = settings_.prediction_dt;
  Eigen::Vector4d affine = dt * in.affine;
  affine[0] += .5 * dt * dt * in.affine[1];
  affine[2] += .5 * dt * dt * in.affine[3];
  Eigen::Vector4d state = in.state;
  const Eigen::Matrix4d cost = settings_.weights.asDiagonal();
  gradient_.setZero();
  for (int k = 0; k < HORIZON; ++k)
  {
    state = transition_ * state + affine;
    gradient_ += prediction_[k].transpose() * (k == HORIZON - 1 ? terminal_ : cost) *
                 (state - in.reference[k]);
  }
  if (initialized_)
    gradient_.head<2>() -= force_change_cost_ * (previous_ - in.nominal);
  Vector lower, upper;
  for (int k = 0; k < HORIZON; ++k)
  {
    lower.segment<2>(2 * k) = in.lower - in.nominal;
    upper.segment<2>(2 * k) = in.upper - in.nominal;
  }
  result.feasible = gradient_.allFinite() && lower.allFinite() && upper.allFinite() &&
                    (lower.array() <= upper.array()).all();
  result.converged = result.feasible;
  if (result.feasible)
  {
    solution_ = factor_.solve(-gradient_);
    std::array<int, VARIABLES> active{};
    bool constrained = false;
    for (int i = 0; i < VARIABLES; ++i)
    {
      if (solution_[i] < lower[i]) { solution_[i] = lower[i]; active[i] = -1; constrained = true; }
      if (solution_[i] > upper[i]) { solution_[i] = upper[i]; active[i] = 1; constrained = true; }
    }
    if (constrained)
    {
      ++stats_.constrained;
      result.converged = false;
      // Feasible primal active-set iterations, not clipping an LQR solution.
      for (int iteration = 0; iteration < 100; ++iteration)
      {
        result.iterations = iteration + 1;
        const Vector gradient = hessian_ * solution_ + gradient_;
        Hessian reduced = hessian_;
        Vector rhs = -gradient;
        for (int i = 0; i < VARIABLES; ++i)
          if (active[i])
          {
            reduced.row(i).setZero(); reduced.col(i).setZero();
            reduced(i, i) = 1.; rhs[i] = 0.;
          }
        const Vector direction = reduced.llt().solve(rhs);
        if (direction.lpNorm<Eigen::Infinity>() < 1e-8)
        {
          int release = -1;
          double worst = 1e-7;
          for (int i = 0; i < VARIABLES; ++i)
            if (active[i] && active[i] * gradient[i] > worst)
            { worst = active[i] * gradient[i]; release = i; }
          if (release == -1) { result.converged = true; break; }
          active[release] = 0;
        }
        else
        {
          double alpha = 1.;
          int hit = -1, sign = 0;
          for (int i = 0; i < VARIABLES; ++i)
          {
            if (active[i] || std::abs(direction[i]) < 1e-12) continue;
            const double a = (direction[i] > 0. ? upper[i] - solution_[i] : lower[i] - solution_[i]) / direction[i];
            if (a < alpha) { alpha = std::max(0., a); hit = i; sign = direction[i] > 0. ? 1 : -1; }
          }
          solution_ += alpha * direction;
          if (hit != -1) { active[hit] = sign; solution_[hit] = sign > 0 ? upper[hit] : lower[hit]; }
        }
      }
    }
    const Vector gradient = hessian_ * solution_ + gradient_;
    for (int i = 0; i < VARIABLES; ++i)
    {
      double residual = std::abs(gradient[i]);
      if (solution_[i] <= lower[i] + 1e-7) residual = std::max(0., -gradient[i]);
      if (solution_[i] >= upper[i] - 1e-7) residual = std::max(0., gradient[i]);
      if (upper[i] == lower[i]) residual = 0.; // Fixed variable has no free direction.
      result.kkt = std::max(result.kkt, residual);
    }
    result.force = in.nominal + solution_.head<2>();
    previous_ = result.force;
    initialized_ = true;
  }
  const double elapsed = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
  ++stats_.calls;
  stats_.failures += !result.converged;
  stats_.over_1ms += elapsed > 1000.;
  stats_.total_us += elapsed;
  stats_.max_us = std::max(stats_.max_us, elapsed);
  stats_.max_kkt = std::max(stats_.max_kkt, result.kkt);
  stats_.max_iterations = std::max(stats_.max_iterations, result.iterations);
  return result;
}
}  // namespace rm_chassis_controllers
