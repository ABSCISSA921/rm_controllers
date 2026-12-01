//
// Created by wk on 2025/11/1.
//
#pragma once

#include <control_toolbox/pid.h>

#include "rm_common/filters/filters.h"

#include "bipedal_wheel_controller/controller_mode/mode_base.h"
#include "bipedal_wheel_controller/definitions.h"
#include "bipedal_wheel_controller/vmc/VMC.h"

namespace rm_chassis_controllers
{
class Upstairs : public ModeBase
{
public:
  Upstairs(BipedalController* controller_, const std::vector<control_toolbox::Pid*>& pid_legs,
           const std::vector<control_toolbox::Pid*>& pid_thetas);
  Joint6 execute(const ros::Time& time, const ros::Duration& period) override;
  const char* name() const override
  {
    return "Upstairs";
  }

private:
  LegCommand computePidLegCommand(double desired_length, double desired_angle, const VMCPtr& vmc_,
                                  control_toolbox::Pid& length_pid, control_toolbox::Pid& angle_pid,
                                  control_toolbox::Pid& angle_vel_pid, const LegOrientation& leg_state,
                                  const ros::Duration& period, double& feedforward_force);

  std::vector<control_toolbox::Pid*> pid_legs_, pid_thetas_;
  LegOrientation left_leg_orientation{ BEHIND }, right_leg_orientation{ BEHIND };
  std::shared_ptr<LegStateThresholdParams> leg_state_threshold_;
};
}  // namespace rm_chassis_controllers
