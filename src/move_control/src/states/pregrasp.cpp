#include "move_control/states/pregrasp.hpp"

#include <algorithm>
#include <array>

namespace move_control
{

PreGraspState::PreGraspState()
: SettlingState("pregrasp")
{
}

bool PreGraspState::enter(MoveControlContext * context, const std::string & last_state)
{
  (void)last_state;
  context->capture_start();
  context->set_gimbal_target(0.0);
  context->set_additional_effort({0.0, 0.0});
  begin();
  RCLCPP_INFO(context->logger(), "进入预抓取状态");
  return true;
}

std::string PreGraspState::update(MoveControlContext * context)
{
  const auto parameters = context->parameters();
  const double pregrasp_joint1 = std::clamp(parameters.pregrasp_joints[0], 0.0, 1.3);
  const std::array<double, 2> pregrasp_joints = {
    pregrasp_joint1, parameters.pregrasp_joints[1]
  };
  context->move_joints_to(
    pregrasp_joints, pregrasp_joints, elapsed(), parameters.move_duration);
  return ready_to_transition(context, parameters.move_duration, kPositionTolerance) ?
         "grasp" : name();
}

}  // namespace move_control
