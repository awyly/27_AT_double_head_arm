#include "move_control/states/lift.hpp"

#include <algorithm>

namespace move_control
{
namespace
{

double transfer_height(
  const std::array<double, 3> & target, const MoveControlContext::Parameters & parameters)
{
  return std::max(target[2], parameters.place_target[2]) + parameters.lift_height;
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
  RCLCPP_INFO(context->logger(), "进入抬升阶段");
  return true;
}

std::string LiftState::update(MoveControlContext * context)
{
  const auto parameters = context->parameters();
  const auto target = context->grasp_target();
  const double lift_offset = transfer_height(target, parameters) - target[2];
  const double gimbal = context->gimbal_target();
  const auto left_target = context->to_link0(
    target, parameters.tool_offset + lift_offset, gimbal);
  const auto right_target = context->to_link0(
    context->mirror(target), parameters.tool_offset + lift_offset, gimbal);
  context->move_to(left_target, right_target, elapsed(), parameters.lift_duration);
  return ready_to_transition(context, parameters.lift_duration, kPositionTolerance) ?
         "place" : name();
}

}  // namespace move_control
