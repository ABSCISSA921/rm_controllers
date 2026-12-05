//
// Created by guanlin on 25-9-3.
//

#pragma once

#include <ros/time.h>
#include <Eigen/Dense>
#include <geometry_msgs/Vector3.h>
#include <angles/angles.h>
#include <control_toolbox/pid.h>

#include "bipedal_wheel_controller/definitions.h"

namespace rm_chassis_controllers
{
class BipedalController;

class ModeBase
{
public:
  explicit ModeBase(BipedalController *controller_) : controller(controller_) {}
  // Return this cycle's torques in hip/knee left, hip/knee right, wheel left/right order.
  // The controller owns the hardware handles and applies the result.
  virtual Joint6 execute(const ros::Time &time, const ros::Duration &period) = 0;
  virtual void reset() {}
  virtual const char *name() const = 0;
  virtual ~ModeBase() = default;
  void updateUnstick(const bool &left_unstick, const bool &right_unstick);

  inline bool getUnstick() { return (left_unstick_ && right_unstick_); }

protected:
  void detectLegState(const LegPosture &posture, LegOrientation &orientation) const;
  static double computeSwingTorque(const VMC &vmc, LegOrientation orientation, double desired_angle,
                                   double desired_rate, control_toolbox::Pid &angle_pid,
                                   control_toolbox::Pid &rate_pid, const ros::Duration &period);
  bool left_unstick_{false}, right_unstick_{false};
  BipedalController *controller{nullptr};
};

} // namespace rm_chassis_controllers
