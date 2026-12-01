//
// Created by wk on 2026/5/13.
//
#include "bipedal_wheel_controller/controller_mode/protect.h"
#include "bipedal_wheel_controller/controller.h"
#include "bipedal_wheel_controller/helper_functions.h"

namespace rm_chassis_controllers
{
Protect::Protect(BipedalController* controller_, const std::vector<control_toolbox::Pid*>& pid_legs,
                 const std::vector<control_toolbox::Pid*>& pid_thetas,
                 const std::vector<control_toolbox::Pid*>& pid_wheels, control_toolbox::Pid* pid_theta_diff,
                 control_toolbox::Pid* pid_yaw_vel)
  : ModeBase(controller_)
  , pid_legs_(pid_legs)
  , pid_thetas_(pid_thetas)
  , pid_wheels_(pid_wheels)
  , pid_theta_diff_(pid_theta_diff)
  , pid_yaw_vel_(pid_yaw_vel)
{
  double leg_len_acc = 20, leg_theta_acc = 10;
  ramp_length_des_l_ = std::make_shared<RampFilter<double>>(leg_len_acc, 0.001);
  ramp_length_des_r_ = std::make_shared<RampFilter<double>>(leg_len_acc, 0.001);
  ramp_angle_des_l_ = std::make_shared<RampFilter<double>>(leg_theta_acc, 0.001);
  ramp_angle_des_r_ = std::make_shared<RampFilter<double>>(leg_theta_acc, 0.001);
}

Joint6 Protect::execute(const ros::Time& time, const ros::Duration& period)
{
  if (!controller->getStateChange())
  {
    ROS_INFO("[balance] Enter PROTECT");
    controller->setStateChange(true);
    for (auto* pid : pid_legs_)
      pid->reset();
    for (auto* pid : pid_thetas_)
      pid->reset();
    for (auto* pid : pid_wheels_)
      pid->reset();
    pid_theta_diff_->reset();
    pid_yaw_vel_->reset();
    ramp_length_des_l_->clear(controller->getLegState(LEFT).vmc->getPos().L0);
    ramp_length_des_r_->clear(controller->getLegState(RIGHT).vmc->getPos().L0);
    ramp_angle_des_l_->clear(controller->getLegState(LEFT).vmc->getPos().theta);
    ramp_angle_des_r_->clear(controller->getLegState(RIGHT).vmc->getPos().theta);
  }
  auto& left_leg_state = controller->getLegState(LEFT);
  auto& right_leg_state = controller->getLegState(RIGHT);
  const auto& left_pos = left_leg_state.vmc->getPos();
  const auto& right_pos = right_leg_state.vmc->getPos();
  const auto& chassis_geometry_params = controller->getChassisGeometryParams();
  const auto& chassis_state = controller->getChassisState();

  double left_wheel_desired_vel{}, right_wheel_desired_vel{};

  auto vel_cmd = controller->getVelCmd();
  left_wheel_desired_vel =
      (vel_cmd.x - vel_cmd.z * chassis_geometry_params->wheel_track / 2.) / controller->getLqrConfig().wheel_radius;
  right_wheel_desired_vel =
      (vel_cmd.x + vel_cmd.z * chassis_geometry_params->wheel_track / 2.) / controller->getLqrConfig().wheel_radius;

  length_des_l = length_des_r = 0.12f;
  theta_des_l = theta_des_r = 0.0f;
  ramp_length_des_l_->input(length_des_l);
  ramp_angle_des_l_->input(theta_des_l);
  ramp_length_des_r_->input(length_des_r);
  ramp_angle_des_r_->input(theta_des_r);
  length_des_l = ramp_length_des_l_->output();
  theta_des_l = ramp_angle_des_l_->output();
  length_des_r = ramp_length_des_r_->output();
  theta_des_r = ramp_angle_des_r_->output();

  LegCommand left_cmd{}, right_cmd{};
  double left_pid_force{}, right_pid_force{};
  left_pid_force = pid_legs_[LEFT]->computeCommand(length_des_l - left_pos.L0, period);
  right_pid_force = pid_legs_[RIGHT]->computeCommand(length_des_r - right_pos.L0, period);
  left_pid_force = abs(left_pid_force) > 75 ? std::copysign(1, left_pid_force) * 75 : left_pid_force;
  right_pid_force = abs(right_pid_force) > 75 ? std::copysign(1, right_pid_force) * 75 : right_pid_force;
  left_cmd.force = left_pid_force - controller->springForce(left_pos.L0);
  right_cmd.force = right_pid_force - controller->springForce(right_pos.L0);
  double theta_diff_torque = pid_theta_diff_->computeCommand(right_pos.theta - left_pos.theta, period);
  left_cmd.torque = pid_thetas_[0]->computeCommand(theta_des_l - left_pos.theta, period) + theta_diff_torque;
  right_cmd.torque = pid_thetas_[1]->computeCommand(theta_des_r - right_pos.theta, period) - theta_diff_torque;
  double yaw_torque = pid_yaw_vel_->computeCommand(vel_cmd.z - chassis_state.angular_vel.z, period);
  double left_wheel_cmd =
      pid_wheels_[0]->computeCommand(left_wheel_desired_vel - controller->getWheelVelocity(LEFT), period) - yaw_torque;
  double right_wheel_cmd =
      pid_wheels_[1]->computeCommand(right_wheel_desired_vel - controller->getWheelVelocity(RIGHT), period) +
      yaw_torque;

  left_leg_state.vmc->legConv(left_cmd.force, left_cmd.torque, left_cmd.input);
  right_leg_state.vmc->legConv(right_cmd.force, right_cmd.torque, right_cmd.input);

  // Exit
  if (abs(chassis_state.pitch) < 0.3f && abs(chassis_state.angular_vel.y) < 0.2f &&
      abs(left_pos.theta + right_pos.theta) / 2.0f < 0.2f)
  {
    controller->setMode(BalanceMode::NORMAL);
    controller->setStateChange(false);
    ROS_INFO("[balance] Exit PROTECT");
  }
  else if (controller->getOverturn() && controller->getBaseState() != rm_msgs::ChassisCmd::FALLEN)
  {
    controller->setStateChange(false);
    controller->setMode(BalanceMode::RECOVER);
    ROS_INFO("[balance] Exit PROTECT");
  }
  return jointCommands(left_cmd, right_cmd, left_wheel_cmd, right_wheel_cmd);
}

}  // namespace rm_chassis_controllers
