#pragma once

#include <control_toolbox/pid.h>
#include <hardware_interface/joint_command_interface.h>
#include "mode_base.h"
#include "jump.h"

namespace rm_chassis_controllers
{
class Normal : public ModeBase
{
public:
  Normal(BipedalControllerInterface* controller, const std::vector<hardware_interface::JointHandle*>& joints,
         const std::vector<control_toolbox::Pid*>& legs, control_toolbox::Pid* roll);

  void execute(const ros::Time& time, const ros::Duration& period) override;
  void reset() override;
  const char* name() const override { return "NORMAL"; }
  const JumpStateMachine::Decision& jumpDecision() const { return decision_; }

private:
  friend class BipedalObservationTest;
  void requestMode(int mode);

  JumpStateMachine jump_;
  JumpStateMachine::Decision decision_;
  std::vector<hardware_interface::JointHandle*> joints_;
  std::vector<control_toolbox::Pid*> legs_;
  control_toolbox::Pid* roll_;

  Eigen::Vector2d length_reference_{ Eigen::Vector2d::Zero() };
};
}  // namespace rm_chassis_controllers
