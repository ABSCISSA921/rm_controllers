#pragma once
#include <control_toolbox/pid.h>
#include "mode_base.h"

namespace rm_chassis_controllers
{
class Normal : public ModeBase
{
public:
  Normal(BipedalController* controller, const std::vector<control_toolbox::Pid*>& legs, control_toolbox::Pid* roll,
         const std::vector<control_toolbox::Pid*>& thetas);
  Joint6 execute(const ros::Time& time, const ros::Duration& period) override;
  const char* name() const override
  {
    return "NORMAL";
  }

private:
  friend class BipedalObservationTest;  // Offline regression of the real reference generator.
  void updateTaskReference(double velocity_reference, double yaw_rate, double requested_length);
  void computeFeedback(double velocity_reference, double yaw_rate, double requested_length);
  Joint6 computeGroundTorques(double velocity_reference, double yaw_rate, double requested_length);
  void requestMode(int mode);
  Joint6 executeJump(const ros::Time& time, const ros::Duration& period);
  std::vector<control_toolbox::Pid*> thetas_;
  JumpPhase jump_phase_{ IDLE };
  double last_jump_time_{ -1e9 }, jump_dwell_{ 0. };
  std::vector<control_toolbox::Pid*> legs_;
  control_toolbox::Pid* roll_;
};
}  // namespace rm_chassis_controllers
