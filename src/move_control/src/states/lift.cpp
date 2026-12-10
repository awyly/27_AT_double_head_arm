#include "move_control/states/lift.hpp"

#include <algorithm>

namespace move_control
{
namespace
{

double transfer_height(const MoveControlContext::Parameters & parameters)
{
  return std::max(parameters.grasp_target[2], parameters.place_target[2]) + parameters.lift_height;
}

}  // namespace

LiftState::LiftState()
: SettlingState("lift")
{
}

bool LiftState::enter(MoveControlContext * context, const std::string & last_state)
{
  (void)last_state;
  context->capture_start();
  context->set_additional_effort(context->parameters().grasp_feedforward);
  begin();
  RCLCPP_INFO(context->logger(), "Entered LIFT state");
  return true;
}

std::string LiftState::update(MoveControlContext * context)
{
  const auto parameters = context->parameters();
  const double lift_offset = transfer_height(parameters) - parameters.grasp_target[2];
  const auto left_target = context->to_link0(
    parameters.grasp_target, parameters.tool_offset + lift_offset);
  const auto right_target = context->to_link0(
    context->mirror(parameters.grasp_target), parameters.tool_offset + lift_offset);
  context->move_to(left_target, right_target, elapsed(), parameters.lift_duration);
  return ready_to_transition(context, parameters.lift_duration, kPositionTolerance) ?
         "place" : name();
}

}  // namespace move_control
