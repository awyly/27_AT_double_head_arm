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
  suction_request_sent_ = false;
  last_suction_request_ = std::chrono::steady_clock::now();
  RCLCPP_INFO(context->logger(), "吸盘启动，开始抓取物块");
  return true;
}

std::string GraspState::update(MoveControlContext * context)
{
  const auto parameters = context->parameters();
  const auto left_target = context->to_link0(parameters.grasp_target, parameters.tool_offset);
  const auto right_target = context->to_link0(
    context->mirror(parameters.grasp_target), parameters.tool_offset);
  context->move_to(left_target, right_target, elapsed(), parameters.lift_duration);
  const bool reached_grasp_position =
    ready_to_transition(context, parameters.lift_duration, kGraspPositionTolerance);
  if (elapsed() >= parameters.lift_duration) {
    const auto now = std::chrono::steady_clock::now();
    const double since_last_request =
      std::chrono::duration<double>(now - last_suction_request_).count();
    if (!suction_request_sent_ || since_last_request >= 0.5) {
      context->set_suction_attached(true);
      suction_request_sent_ = true;
      last_suction_request_ = now;
    }
  }
  return reached_grasp_position ? "lift" : name();
}

}  // namespace move_control
