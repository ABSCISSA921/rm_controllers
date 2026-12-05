//
// Created by guanlin on 25-9-3.
//

#pragma once

#include "bipedal_wheel_controller/controller_mode/mode_base.h"

namespace rm_chassis_controllers
{
class SitDown : public ModeBase
{
public:
  using ModeBase::ModeBase;
  Joint6 execute(const ros::Time &time, const ros::Duration &period) override;
  const char *name() const override { return "SIT_DOWN"; }
};
} // namespace rm_chassis_controllers
