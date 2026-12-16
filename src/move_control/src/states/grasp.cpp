#include "move_control/states/grasp.hpp"

#include <algorithm>
#include <chrono>

namespace move_control
{
namespace
{

std::array<double, 2> blend(
  const std::array<double, 2> & start, const std::array<double, 2> & target, double progress)
{
  return {
    start[0] + (target[0] - start[0]) * progress,
    start[1] + (target[1] - start[1]) * progress
  };
}

}  // namespace

GraspState::GraspState()
: SettlingState("grasp")
{
}

bool GraspState::enter(MoveControlContext * context, const std::string & last_state)
{
  (void)last_state;
  context->latch_grasp_target();
  context->capture_start();
  context->set_additional_effort(context->parameters().grasp_feedforward);

  const auto target = context->grasp_target();
  gimbal_goals_ = context->gimbal_angles_for(target);
  phase_ = ArmSide::Left;
  phase_gimbal_start_ = context->gimbal_state();
  suction_request_sent_ = false;
  completion_logged_ = false;
  last_suction_request_ = std::chrono::steady_clock::now();
  begin();

  RCLCPP_INFO(
    context->logger(),
    "Grasp target (%.3f, %.3f, %.3f); gimbal left %.3f rad, right %.3f rad",
    target[0], target[1], target[2], gimbal_goals_[0], gimbal_goals_[1]);
  RCLCPP_INFO(context->logger(), "Phase 1/2: left arm grasp with gimbal assistance");
  return true;
}

bool GraspState::current_phase_done(MoveControlContext * context, double duration) const
{
  return settle_ready(
    context->arm_reached(phase_, kGraspPositionTolerance) &&
    context->gimbal_reached(kGimbalAngleTolerance) &&
    context->suction_attached(phase_), duration);
}

void GraspState::request_suction(MoveControlContext * context, ArmSide side)
{
  const auto now = std::chrono::steady_clock::now();
  const double since_last =
    std::chrono::duration<double>(now - last_suction_request_).count();
  if (!suction_request_sent_ || since_last >= 0.5) {
    context->set_suction_attached(true, side);
    suction_request_sent_ = true;
    last_suction_request_ = now;
  }
}

std::string GraspState::update(MoveControlContext * context)
{
  const auto parameters = context->parameters();
  const double duration = parameters.lift_duration;
  const double time_ratio = std::clamp(elapsed() / duration, 0.0, 1.0);
  const double progress = time_ratio * time_ratio * (3.0 - 2.0 * time_ratio);

  const double gimbal_goal = gimbal_goals_[phase_ == ArmSide::Left ? 0 : 1];
  const double gimbal_now = phase_gimbal_start_ + (gimbal_goal - phase_gimbal_start_) * progress;
  context->set_gimbal_target(gimbal_now);

  const auto target_world = phase_ == ArmSide::Left ?
    context->grasp_target() : context->mirror(context->grasp_target());
  const auto target_link =
    context->to_link0(target_world, parameters.tool_offset, gimbal_now);
  const auto solved = context->solve_arm(phase_, target_link);
  context->set_arm_joint_targets(phase_, blend(context->arm_joint_start(phase_), solved, progress));

  if (elapsed() >= duration) {
    request_suction(context, phase_);
  }

  if (!current_phase_done(context, duration)) {
    return name();
  }

  if (phase_ == ArmSide::Left) {
    RCLCPP_INFO(context->logger(), "Left arm grasped; gimbal turns to assist right arm");
    phase_ = ArmSide::Right;
    phase_gimbal_start_ = gimbal_now;
    suction_request_sent_ = false;
    last_suction_request_ = std::chrono::steady_clock::now();
    begin();
    return name();
  }

  if (!completion_logged_) {
    RCLCPP_INFO(context->logger(), "Right arm grasped; both blocks attached");
    completion_logged_ = true;
  }
  return "lift";
}

}  // namespace move_control
