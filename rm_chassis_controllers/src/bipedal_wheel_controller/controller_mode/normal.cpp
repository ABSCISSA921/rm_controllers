#include "bipedal_wheel_controller/controller_mode/normal.h"
#include "bipedal_wheel_controller/controller.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace rm_chassis_controllers
{
namespace
{
int postureMode(const ChassisState& state, double reference_length)
{
  if (std::abs(state.x[THETA_L]) > 1. || std::abs(state.x[THETA_R]) > 1. ||
      std::abs(state.x[BODY_PITCH]) > .6 || std::abs(state.roll) > .8)
    return SIT_DOWN;
  if (reference_length < .22 && (std::abs(state.x[BODY_PITCH]) > .4 || std::abs(state.roll) > .4))
    return PROTECT;
  return NORMAL;
}
}  // namespace

Normal::Normal(BipedalControllerInterface* controller, const std::vector<hardware_interface::JointHandle*>& joints,
               const std::vector<control_toolbox::Pid*>& legs, control_toolbox::Pid* roll)
  : ModeBase(controller), jump_(controller->getActionParams().jump), joints_(joints), legs_(legs), roll_(roll)
{
}

void Normal::reset()
{
  auto* controller = static_cast<BipedalController*>(ModeBase::controller);
  jump_.reset(controller->jumpCmd_);
  decision_ = JumpStateMachine::Decision{};
  controller->jump_active_.store(false, std::memory_order_release);
}

void Normal::execute(const ros::Time& time, const ros::Duration& period)
{
  auto* controller = static_cast<BipedalController*>(ModeBase::controller);
  auto& feedback = controller->normal_feedback_;
  auto& state = controller->chassis_state_;
  const auto& action = controller->action_params_;

  if (!controller->getStateChange())
  {
    reset();
    jump_.configure(action.jump);
    controller->velocity_kf_.reset();
    roll_->reset();
    for (auto* pid : legs_)
      pid->reset();
    feedback.active = feedback.reference_valid = false;
    length_reference_.setConstant(controller->complete_stand_ ? controller->legCmd_ : controller->default_leg_length_);
    controller->setStateChange(true);
    ROS_INFO("[balance] Enter NORMAL with ten-state feedback");
  }

  // Update velocity KF once before routing and control.
  controller->updateNormalVelocity(time.toSec());
  const bool was_active = jump_.active();
  const auto command = controller->getVelCmd();

  int requested_mode = controller->getOverturn() ? RECOVER : NORMAL;
  if (was_active)
    controller->down_5cm_stair_flag_.store(false, std::memory_order_release);
  const bool down_stair = controller->down_5cm_stair_flag_.load(std::memory_order_acquire);
  const bool automatic_stair = !was_active && controller->complete_stand_ &&
      std::abs((state.x[THETA_L] + state.x[THETA_R]) / 2.) > .50 && std::abs(command.x) > .1 &&
      std::abs(state.x[V]) > .1 && state.length.mean() > .30 && controller->legCmd_ > .30;
  if (requested_mode == NORMAL && down_stair &&
      (std::abs(state.x[BODY_PITCH]) > action.down5cmStairPitchThreshold ||
       std::abs(state.x[THETA_L]) > action.down5cmStairThetaThreshold ||
       std::abs(state.x[THETA_R]) > action.down5cmStairThetaThreshold))
  {
    controller->down_5cm_stair_flag_.store(false, std::memory_order_release);
    requested_mode = SIT_DOWN;
  }
  if (requested_mode == NORMAL && automatic_stair)
  {
    controller->pubLegLenStatus(false);
    requested_mode = UPSTAIRS;
  }
  if (!was_active && !controller->complete_stand_ && std::abs(state.x[BODY_PITCH]) < .2 &&
      std::abs(state.x[THETA_L] + state.x[THETA_R]) / 2. < .2)
    controller->complete_stand_ = true;

  const double ordinary_length = controller->complete_stand_ ? controller->legCmd_ : controller->default_leg_length_;
  const bool initialize_reference = !feedback.reference_valid;
  if (initialize_reference)
  {
    feedback.reference.setZero();
    state.x[S] = 0.;
    feedback.reference[YAW] = state.x[YAW];
    feedback.reference_valid = true;
  }

  // Single LQR evaluation per cycle.
  Gain10 gain;
  Input4 feedforward;
  State10 equilibrium;
  evaluate(controller->lqr_config_, state.length, gain, feedforward, &equilibrium);

  const auto& model = controller->getModelParams();
  const double track = controller->getChassisGeometryParams()->wheel_track;
  const auto leg_gains = legs_[0]->getGains();

  JumpStateMachine::Command cmd;
  cmd.time = time.toSec();
  cmd.request = controller->jumpCmd_;
  cmd.ready = controller->complete_stand_;
  cmd.blocked = down_stair || automatic_stair || requested_mode != NORMAL;
  cmd.ground_allowed = postureMode(state, ordinary_length) == NORMAL;
  cmd.velocity = command.x;
  cmd.yaw_rate = command.z;
  cmd.ordinary_length = ordinary_length;
  cmd.wheel_radius = controller->lqr_config_.wheel_radius;
  cmd.normal_gravity = model->f_gravity;
  cmd.normal_leg_kp = leg_gains.p_gain_;
  cmd.normal_leg_ki = leg_gains.i_gain_;
  cmd.normal_leg_kd = leg_gains.d_gain_;
  cmd.normal_leg_imax = leg_gains.i_max_;
  cmd.equilibrium = equilibrium;
  for (int side = 0; side < 2; ++side)
  {
    const auto& vmc = *controller->getLegState(static_cast<Side>(side)).vmc;
    cmd.mech_angle[side] = vmc.getPos().theta;
    cmd.filtered_world_rate[side] = vmc.getSpd().dTheta + state.x[BODY_RATE];
    cmd.leg_dq[2 * side] = joints_[2 * side]->getVelocity();
    cmd.leg_dq[2 * side + 1] = joints_[2 * side + 1]->getVelocity();
  }

  const auto previous_phase = decision_.phase;
  decision_ = jump_.stepPhase(state, cmd);
  controller->jump_active_.store(decision_.active, std::memory_order_release);

  if (previous_phase != decision_.phase)
  {
    ROS_INFO("[jump] phase %s -> %s", JumpStateMachine::phaseName(previous_phase),
             JumpStateMachine::phaseName(decision_.phase));
  }
  if (decision_.entered_landing)
  {
    state.x[S] = 0.;
    feedback.reference[S] = 0.;
    feedback.reference[YAW] = state.x[YAW];
  }
  if (decision_.returned_idle)
  {
    state.x[S] = 0.;
    feedback.reference[S] = 0.;
    roll_->reset();
    for (int side = 0; side < 2; ++side)
    {
      const auto gains = legs_[side]->getGains();
      legs_[side]->reset(-state.dlength.mean(), gains.i_gain_ != 0. ? decision_.integral / gains.i_gain_ : 0.);
    }
  }

  length_reference_ = decision_.length_ref;
  if (requested_mode == NORMAL)
  {
    if (!decision_.active || decision_.ground_control)
      requested_mode = postureMode(state, decision_.active ? decision_.length_ref.minCoeff() : ordinary_length);
    else if (std::abs(state.x[THETA_L]) > 1. || std::abs(state.x[THETA_R]) > 1. ||
             std::abs(state.x[BODY_PITCH]) > .6 || std::abs(state.roll) > .8)
      requested_mode = SIT_DOWN;
  }

  if (decision_.active && !decision_.integrate_position)
  {
    state.x[S] = 0.;
    feedback.reference[S] = 0.;
    state.x_vel = state.x[V];
  }
  else
  {
    controller->integrateVelocity();
    if (initialize_reference && !decision_.active)
      state.x[S] = 0.;
  }

  if (requested_mode != NORMAL)
  {
    requestMode(requested_mode);
    setJointCommands(joints_, { 0., 0., { 0., 0. } }, { 0., 0., { 0., 0. } });
    return;
  }

  if (decision_.active)
  {
    feedback.reference[V] = decision_.v_ref;
    feedback.reference[YAW_RATE] = command.z;
    feedback.reference[YAW] += command.z * state.dt;
    for (int i : { THETA_L, DTHETA_L, THETA_R, DTHETA_R, BODY_PITCH, BODY_RATE })
      feedback.reference[i] = equilibrium[i];
    const Input4 lqr_u = feedforward - gain * (state.x - feedback.reference);

    if (decision_.phase == JumpPhase::PRELOAD)
    {
      for (int side = 0; side < 2; ++side)
      {
        cmd.preload_pid_force[side] =
            legs_[side]->computeCommand(decision_.length_ref[side] - state.length[side], -state.dlength[side], period);
        clamp(cmd.preload_pid_force[side], -150., 150.);
      }
    }

    if (decision_.phase == JumpPhase::AIRBORNE)
    {
      roll_->reset();
      cmd.roll_force = 0.;
      cmd.turning_force.setZero();
    }
    else
    {
      cmd.roll_force = roll_->computeCommand(-state.roll, -state.roll_rate, period);
      const double circle = state.x[V] * command.z;
      for (int side = 0; side < 2; ++side)
        cmd.turning_force[side] = model->M * circle * state.length[side] / track;
    }

    std::array<Eigen::Matrix2d, 2> jacobians;
    Eigen::Vector2d spring_forces;
    for (int side = 0; side < 2; ++side)
    {
      jacobians[side] = controller->getLegState(static_cast<Side>(side)).vmc->jacobian();
      spring_forces[side] = controller->f_spring_force(state.length[side]);
    }

    const JumpStateMachine::Output out = jump_.computeCommand(state, cmd, decision_, lqr_u, jacobians, spring_forces);
    joints_[0]->setCommand(out.leg_tau[0]);
    joints_[1]->setCommand(out.leg_tau[1]);
    joints_[2]->setCommand(out.leg_tau[2]);
    joints_[3]->setCommand(out.leg_tau[3]);
    joints_[4]->setCommand(out.tw[0]);
    joints_[5]->setCommand(out.tw[1]);

    feedback.output << out.tw[0], out.tw[1], out.tp[0], out.tp[1];
    feedback.axial_force = out.motor_force;
    feedback.active = true;
    return;
  }

  // Ordinary Normal ten-state control (unrelated to jump).
  const double circle = state.x[V] * state.x[YAW_RATE];
  constexpr double turning_acc_limit = 9.;
  const double alpha = std::abs(circle) > turning_acc_limit ? turning_acc_limit / std::abs(circle) : 1.;
  feedback.reference[V] = controller->complete_stand_ ? alpha * command.x : 0.;
  feedback.reference[YAW_RATE] = alpha * command.z;
  feedback.reference[YAW] += feedback.reference[YAW_RATE] * state.dt;
  for (int i : { THETA_L, DTHETA_L, THETA_R, DTHETA_R, BODY_PITCH, BODY_RATE })
    feedback.reference[i] = equilibrium[i];
  const Input4 input = feedforward - gain * (state.x - feedback.reference);

  const double roll_force = roll_->computeCommand(-state.roll, -state.roll_rate, period);
  Eigen::Vector2d force = Eigen::Vector2d::Zero();
  for (int side = 0; side < 2; ++side)
  {
    const auto& pos = controller->getLegState(static_cast<Side>(side)).vmc->getPos();
    double pid = legs_[side]->computeCommand(length_reference_.mean() - state.length.mean(), -state.dlength.mean(), period);
    clamp(pid, -150., 150.);
    const double turning = model->M * circle * pos.L0 / track;
    const double spring = controller->f_spring_force(pos.L0);
    force[side] = pid + (side == LEFT ? -turning + roll_force : turning - roll_force) +
                  model->f_gravity / std::cos(pos.theta) - spring;
  }

  double lt[2], rt[2];
  controller->getLegState(LEFT).vmc->leg_conv(force[0], input[2], lt);
  controller->getLegState(RIGHT).vmc->leg_conv(force[1], input[3], rt);
  joints_[0]->setCommand(lt[0]);
  joints_[1]->setCommand(lt[1]);
  joints_[2]->setCommand(rt[0]);
  joints_[3]->setCommand(rt[1]);
  joints_[4]->setCommand(input[0]);
  joints_[5]->setCommand(input[1]);

  feedback.output = input;
  feedback.axial_force = force;
  feedback.active = true;
}

void Normal::requestMode(int mode)
{
  auto* controller = static_cast<BipedalController*>(ModeBase::controller);
  if (mode == PROTECT || mode == SIT_DOWN)
    controller->chassis_state_.x[S] = 0.;
  controller->normal_feedback_.active = controller->normal_feedback_.reference_valid = false;
  controller->setMode(mode);
  controller->setStateChange(false);
  controller->setCompleteStand(false);
  reset();
}
}  // namespace rm_chassis_controllers
