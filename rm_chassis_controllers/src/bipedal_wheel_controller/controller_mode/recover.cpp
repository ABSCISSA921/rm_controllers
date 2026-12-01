//
// Created by guanlin on 25-9-3.
//

#include "bipedal_wheel_controller/controller_mode/recover.h"
#include "bipedal_wheel_controller/controller.h"

namespace rm_chassis_controllers
{
Recover::Recover(BipedalController* controller_, const std::vector<control_toolbox::Pid*>& pid_legs,
                 const std::vector<control_toolbox::Pid*>& pid_thetas, control_toolbox::Pid* pid_theta_diff)
  : ModeBase(controller_), pid_legs_(pid_legs), pid_thetas_(pid_thetas), pid_theta_diff_(pid_theta_diff)
{
}

Joint6 Recover::execute(const ros::Time& time, const ros::Duration& period)
{
  if (!controller->getStateChange())
  {
    ROS_INFO("[balance] Enter RECOVER");
    detectd_flag = false;
    left_recovery_leg = right_recovery_leg = NotReady;
    for (auto* pid : pid_legs_)
      pid->reset();
    for (auto* pid : pid_thetas_)
      pid->reset();
    pid_theta_diff_->reset();
    controller->setStateChange(true);
  }
  const auto& chassis_state = controller->getChassisState();
  auto& left_leg_state = controller->getLegState(LEFT);
  auto& right_leg_state = controller->getLegState(RIGHT);
  const auto& left_pos = left_leg_state.vmc->getPos();
  const auto& right_pos = right_leg_state.vmc->getPos();
  const auto& left_spd = left_leg_state.vmc->getSpd();
  const auto& right_spd = right_leg_state.vmc->getSpd();

  // until chassis
  if (!detectd_flag && abs(left_leg_state.posture.rate) < 0.2 && abs(chassis_state.angular_vel.y) < 0.1)
  {
    detectChassisStateToRecover(chassis_state);
    detectLegRecoveryState(left_recovery_leg, left_pos.theta);
    detectLegRecoveryState(right_recovery_leg, right_pos.theta);
    detectd_flag = true;
    controller->setRecoveryLegSpdTurnback(false);
    leg_recovery_velocity_ = recovery_chassis_state_ == BackwardSlip ?
                                 -controller->getActionParams().recovery_leg_speed :
                                 controller->getActionParams().recovery_leg_speed;
  }

  LegCommand left_cmd = { 0, 0, { 0., 0. } }, right_cmd = { 0, 0, { 0., 0. } };
  leg_theta_diff_ = angles::shortest_angular_distance(left_pos.theta, right_pos.theta);
  auto command_velocity = [&](double left_velocity, double right_velocity, double theta_diff) {
    left_cmd.torque = pid_thetas_[2]->computeCommand(left_velocity - left_spd.dTheta, period);
    right_cmd.torque = pid_thetas_[3]->computeCommand(right_velocity - right_spd.dTheta, period);
    left_leg_state.vmc->legConv(left_cmd.force, 3 * left_velocity + left_cmd.torque + theta_diff, left_cmd.input);
    right_leg_state.vmc->legConv(right_cmd.force, 3 * right_velocity + right_cmd.torque - theta_diff, right_cmd.input);
  };
  if (controller->getBaseState() != 4 && detectd_flag)
  {
    left_cmd.force =
        pid_legs_[0]->computeCommand(desired_leg_length_ - left_pos.L0, period) - controller->springForce(left_pos.L0);
    right_cmd.force = pid_legs_[1]->computeCommand(desired_leg_length_ - right_pos.L0, period) -
                      controller->springForce(right_pos.L0);

    if (controller->getRecoveryLegSpdTurnback())
    {
      controller->setRecoveryLegSpdTurnback(false);
      leg_recovery_velocity_ = -leg_recovery_velocity_;
    }
    if (chassis_state.recovery_roll < -0.5)
    {
      command_velocity(leg_recovery_velocity_, 0., 0.);
    }
    else if (chassis_state.recovery_roll > 0.5)
    {
      command_velocity(0., leg_recovery_velocity_, 0.);
    }
    else
    {
      if (left_recovery_leg == NotReady && right_recovery_leg == Ready)
      {
        detectLegRecoveryState(left_recovery_leg, left_pos.theta);
        detectLegRecoveryState(right_recovery_leg, right_pos.theta);
        command_velocity(leg_recovery_velocity_, 0., 0.);
      }
      if (left_recovery_leg == Ready && right_recovery_leg == NotReady)
      {
        detectLegRecoveryState(left_recovery_leg, left_pos.theta);
        detectLegRecoveryState(right_recovery_leg, right_pos.theta);
        command_velocity(0., leg_recovery_velocity_, 0.);
      }
      if (abs(leg_theta_diff_) < 0.4)
      {
        if ((left_recovery_leg == Ready && right_recovery_leg == Ready) ||
            (left_recovery_leg == NotReady && right_recovery_leg == NotReady))
        {
          const double theta_diff = pid_theta_diff_->computeCommand(leg_theta_diff_, period);
          detectLegRecoveryState(left_recovery_leg, left_pos.theta);
          detectLegRecoveryState(right_recovery_leg, right_pos.theta);
          command_velocity(leg_recovery_velocity_, leg_recovery_velocity_, theta_diff);
        }
      }
    }
  }

  // Exit
  if (abs(chassis_state.pitch) < 0.2 && chassis_state.linear_acc.z > 5.0 && !controller->getOverturn())
  {
    controller->setMode(BalanceMode::SIT_DOWN);
    controller->setStateChange(false);
    controller->clearRecoveryFlag();
    ROS_INFO("[balance] Exit RECOVER");
  }
  return jointCommands(left_cmd, right_cmd);
}

void Recover::detectChassisStateToRecover(const ChassisState& chassis_state)
{
  // pitch_ is base_link pitch not model pitch
  if (chassis_state.recovery_pitch > 0.45 && chassis_state.recovery_pitch <= M_PI)
  {
    ROS_INFO("forward");
    recovery_chassis_state_ = RecoveryChassisState::ForwardSlip;
  }
  else if (chassis_state.recovery_pitch < -0.45 && chassis_state.recovery_pitch >= -M_PI)
  {
    ROS_INFO("back");
    recovery_chassis_state_ = RecoveryChassisState::BackwardSlip;
  }
}

inline void Recover::detectLegRecoveryState(LegRecoveryState& leg_recovery_state, const double& leg_pos)
{
  if (recovery_chassis_state_ == RecoveryChassisState::ForwardSlip)
  {
    if ((leg_pos < M_PI && leg_pos > M_PI - 0.3) || (leg_pos < (-M_PI_2 + 0.4) && leg_pos > -M_PI))
    {
      leg_recovery_state = Ready;
    }
    else
    {
      leg_recovery_state = NotReady;
    }
  }
  else
  {
    if ((leg_pos > 0.5 && leg_pos < M_PI) || (leg_pos < (-M_PI_2 + 1.0) && leg_pos > -M_PI))
    {
      leg_recovery_state = Ready;
    }
    else
    {
      leg_recovery_state = NotReady;
    }
  }
  ROS_DEBUG("%d", leg_recovery_state);
}
}  // namespace rm_chassis_controllers
