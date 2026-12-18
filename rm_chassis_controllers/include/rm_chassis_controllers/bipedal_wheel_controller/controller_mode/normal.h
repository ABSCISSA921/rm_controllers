#pragma once

#include <control_toolbox/pid.h>
#include "mode_base.h"
#include "jump.h"

namespace rm_chassis_controllers
{
class Normal : public ModeBase
{
public:
  Normal(BipedalController* controller, const std::vector<control_toolbox::Pid*>& legs, control_toolbox::Pid* roll);

  Joint6 execute(const ros::Time& time, const ros::Duration& period) override;
  void reset() override;
  const char* name() const override { return "NORMAL"; }
  const JumpStateMachine::Decision& jumpDecision() const { return decision_; }

private:
  friend class BipedalObservationTest;
  struct JumpInputs
  {
    JumpStateMachine::CommonInput common;
    JumpStateMachine::StepInput step;
  };
  void requestMode(int mode);
  JumpInputs buildJumpInputs(double time, bool trigger, double velocity, double ordinary_length,
                             const Eigen::Vector2d& eq_theta) const;
  Joint6 executeJumpControl(const ros::Duration& period, const geometry_msgs::Vector3& command,
                            const State10& equilibrium, const Gain10& gain, const Input4& feedforward,
                            const JumpStateMachine::CommonInput& common);
  Joint6 executeGroundControl(const ros::Duration& period, const geometry_msgs::Vector3& command,
                              const State10& equilibrium, const Gain10& gain, const Input4& feedforward);

  JumpStateMachine jump_;
  JumpStateMachine::Decision decision_;
  bool previous_jump_cmd_{ false };
  double next_jump_time_{ -1e9 };
  std::vector<control_toolbox::Pid*> legs_;
  control_toolbox::Pid* roll_;

  Eigen::Vector2d length_reference_{ Eigen::Vector2d::Zero() };
};
}  // namespace rm_chassis_controllers
