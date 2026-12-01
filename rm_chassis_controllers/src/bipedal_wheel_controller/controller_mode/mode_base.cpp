//
// Created by guanlin on 25-9-4.
//

#include "bipedal_wheel_controller/controller_mode/mode_base.h"
#include "bipedal_wheel_controller/controller.h"

namespace rm_chassis_controllers
{
void ModeBase::detectLegState(const LegPosture& posture, LegOrientation& leg_orientation) const
{
  const auto& leg_state_threshold = controller->getLegThresholdParams();
  if (!leg_state_threshold)
  {
    ROS_ERROR_THROTTLE(1.0, "LegUtils threshold params not initialized!");
    return;
  }
  if (posture.theta > leg_state_threshold->under_lower && posture.theta < leg_state_threshold->under_upper)
    leg_orientation = LegOrientation::UNDER;
  else if ((posture.theta < leg_state_threshold->front_lower && posture.theta > -M_PI) ||
           (posture.theta < M_PI && posture.theta > leg_state_threshold->front_upper))
    leg_orientation = LegOrientation::FRONT;
  else if (posture.theta > leg_state_threshold->behind_lower && posture.theta < leg_state_threshold->behind_upper)
    leg_orientation = LegOrientation::BEHIND;
  switch (leg_orientation)
  {
    case LegOrientation::UNDER:
      ROS_INFO("[balance] posture.theta: %.3f Leg state: UNDER", posture.theta);
      break;
    case LegOrientation::FRONT:
      ROS_INFO("[balance] posture.theta: %.3f Leg state: FRONT", posture.theta);
      break;
    case LegOrientation::BEHIND:
      ROS_INFO("[balance] posture.theta: %.3f Leg state: BEHIND", posture.theta);
      break;
  }
}

double ModeBase::computeSwingTorque(const VMC& vmc, LegOrientation orientation, double desired_angle,
                                    double desired_rate, control_toolbox::Pid& angle_pid,
                                    control_toolbox::Pid& rate_pid, const ros::Duration& period)
{
  if (orientation == BEHIND || orientation == UNDER)
    return angle_pid.computeCommand(-angles::shortest_angular_distance(desired_angle, vmc.getPos().theta), period);
  return rate_pid.computeCommand(desired_rate - vmc.getSpd().dTheta, period);
}

void ModeBase::updateUnstick(const bool& left_unstick, const bool& right_unstick)
{
  left_unstick_ = left_unstick;
  right_unstick_ = right_unstick;
}

}  // namespace rm_chassis_controllers
