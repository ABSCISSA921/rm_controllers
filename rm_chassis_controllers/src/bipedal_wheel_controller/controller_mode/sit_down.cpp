//
// Created by guanlin on 25-9-3.
//

#include "bipedal_wheel_controller/controller_mode/sit_down.h"
#include "bipedal_wheel_controller/controller.h"

namespace rm_chassis_controllers
{
Joint6 SitDown::execute(const ros::Time &time, const ros::Duration &period)
{
  if (!controller->getStateChange())
  {
    ROS_INFO("[balance] Enter SIT_DOWN");
    controller->setStateChange(true);
  }

  const auto &chassis_state = controller->getChassisState();

  // Exit
  if (abs(chassis_state.angular_vel.y) < 0.1 && controller->getBaseState() != rm_msgs::ChassisCmd::FALLEN)
  {
    controller->setStateChange(false);
    if (controller->getOverturn())
    {
      controller->setMode(BalanceMode::RECOVER);
    }
    else
    {
      controller->setMode(BalanceMode::STAND_UP);
    }
    ROS_INFO("[balance] Exit SIT_DOWN");
  }
  return Joint6::Zero();
}
} // namespace rm_chassis_controllers
