#include "move_control/states/grasp.hpp"

namespace move_control
{

GraspState::GraspState()
: SettlingState("grasp")
{
}

bool GraspState::enter(MoveControlContext * context, const std::string & last_state)
{
  (void)last_state;
  context->capture_start();
  context->set_additional_effort(context->parameters().grasp_feedforward);
  begin();
  RCLCPP_INFO(context->logger(), "Entered GRASP state");
  return true;
}

std::string GraspState::update(MoveControlContext * context)
{
  const auto parameters = context->parameters();
  const auto left_target = context->to_link0(parameters.grasp_target, parameters.tool_offset);
  const auto right_target = context->to_link0(
    context->mirror(parameters.grasp_target), parameters.tool_offset);
  context->move_to(left_target, right_target, elapsed(), parameters.lift_duration);
  return ready_to_transition(context, parameters.lift_duration, kPositionTolerance) ?
         "lift" : name();
}

}  // namespace move_control
