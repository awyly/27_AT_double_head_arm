#include "move_control/states/initial.hpp"

namespace move_control
{

InitialState::InitialState()
: SettlingState("initial")
{
}

bool InitialState::enter(MoveControlContext * context, const std::string & last_state)
{
  (void)last_state;
  context->set_joint_targets({0.0, 0.0}, {0.0, 0.0});
  context->set_gimbal_target(0.0);
  context->set_additional_effort({0.0, 0.0});
  begin();
  RCLCPP_INFO(context->logger(), "机械臂初始化完成");
  return true;
}

std::string InitialState::update(MoveControlContext * context)
{
  return ready_to_transition(context, 0.0, kPositionTolerance) ? "pregrasp" : name();
}

}  // namespace move_control
