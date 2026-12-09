#include "move_control/states.hpp"

#include <algorithm>
#include <array>

namespace move_control
{
namespace
{

constexpr double kPositionTolerance = 0.005;
constexpr double kSettleTime = 0.3;

std::array<double, 3> mirror(const std::array<double, 3> & point)
{
  return {point[0], -point[1], point[2]};
}

double transfer_height(const MoveControlContext::Parameters & parameters)
{
  return std::max(parameters.grasp_target[2], parameters.place_target[2]) + parameters.lift_height;
}

}  // namespace

SettlingState::SettlingState(const std::string & name, double settle_time)
: BaseState<MoveControlContext>(name), settle_time_(settle_time)
{
}

void SettlingState::begin()
{
  enter_time_ = std::chrono::steady_clock::now();
  settled_since_.reset();
}

double SettlingState::elapsed() const
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - enter_time_).count();
}

bool SettlingState::ready_to_transition(
  MoveControlContext * context, double trajectory_duration, double position_tolerance) const
{
  const auto now = std::chrono::steady_clock::now();
  if (elapsed() < trajectory_duration) {
    return false;
  }
  if (!context->target_reached(position_tolerance)) {
    settled_since_.reset();
    return false;
  }
  if (!settled_since_.has_value()) {
    settled_since_ = now;
  }
  return std::chrono::duration<double>(now - settled_since_.value()).count() >= settle_time_;
}

InitialState::InitialState()
: SettlingState("initial", kSettleTime)
{
}

bool InitialState::enter(MoveControlContext * context, const std::string & last_state)
{
  (void)last_state;
  context->set_joint_targets({0.0, 0.0}, {0.0, 0.0});
  context->set_additional_effort({0.0, 0.0});
  begin();
  RCLCPP_INFO(context->logger(), "Entered INITIAL state");
  return true;
}

std::string InitialState::update(MoveControlContext * context)
{
  return ready_to_transition(context, 0.0, kPositionTolerance) ? "pregrasp" : name();
}

PreGraspState::PreGraspState()
: SettlingState("pregrasp", kSettleTime)
{
}

bool PreGraspState::enter(MoveControlContext * context, const std::string & last_state)
{
  (void)last_state;
  context->capture_start();
  context->set_additional_effort({0.0, 0.0});
  begin();
  RCLCPP_INFO(context->logger(), "Entered PREGRASP state");
  return true;
}

std::string PreGraspState::update(MoveControlContext * context)
{
  const auto parameters = context->parameters();
  const auto left_target = context->to_link0(
    parameters.grasp_target, parameters.tool_offset + parameters.pregrasp_height);
  const auto right_target = context->to_link0(
    mirror(parameters.grasp_target), parameters.tool_offset + parameters.pregrasp_height);
  context->move_to(left_target, right_target, elapsed(), parameters.move_duration);
  return ready_to_transition(context, parameters.move_duration, kPositionTolerance) ?
         "grasp" : name();
}

GraspState::GraspState()
: SettlingState("grasp", kSettleTime)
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
    mirror(parameters.grasp_target), parameters.tool_offset);
  context->move_to(left_target, right_target, elapsed(), parameters.lift_duration);
  return ready_to_transition(context, parameters.lift_duration, kPositionTolerance) ?
         "lift" : name();
}

LiftState::LiftState()
: SettlingState("lift", kSettleTime)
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
    mirror(parameters.grasp_target), parameters.tool_offset + lift_offset);
  context->move_to(left_target, right_target, elapsed(), parameters.lift_duration);
  return ready_to_transition(context, parameters.lift_duration, kPositionTolerance) ?
         "place" : name();
}

PlaceState::PlaceState()
: SettlingState("place", kSettleTime)
{
}

bool PlaceState::enter(MoveControlContext * context, const std::string & last_state)
{
  (void)last_state;
  context->capture_start();
  context->set_additional_effort(context->parameters().grasp_feedforward);
  begin();
  RCLCPP_INFO(context->logger(), "Entered PLACE state");
  return true;
}

std::string PlaceState::update(MoveControlContext * context)
{
  const auto parameters = context->parameters();
  const double above_offset = transfer_height(parameters) - parameters.place_target[2];
  const auto left_above = context->to_link0(
    parameters.place_target, parameters.tool_offset + above_offset);
  const auto right_above = context->to_link0(
    mirror(parameters.place_target), parameters.tool_offset + above_offset);
  const auto left_place = context->to_link0(parameters.place_target, parameters.tool_offset);
  const auto right_place = context->to_link0(
    mirror(parameters.place_target), parameters.tool_offset);

  const double state_elapsed = elapsed();
  if (state_elapsed <= parameters.move_duration) {
    context->move_to(left_above, right_above, state_elapsed, parameters.move_duration);
  } else {
    context->set_cartesian_targets(
      context->interpolate(
        left_above, left_place, state_elapsed - parameters.move_duration,
        parameters.lift_duration),
      context->interpolate(
        right_above, right_place, state_elapsed - parameters.move_duration,
        parameters.lift_duration));
  }
  const double duration = parameters.move_duration + parameters.lift_duration;
  return ready_to_transition(context, duration, kPositionTolerance) ? "return" : name();
}

ReturnState::ReturnState()
: SettlingState("return", kSettleTime)
{
}

bool ReturnState::enter(MoveControlContext * context, const std::string & last_state)
{
  (void)last_state;
  context->capture_start();
  context->set_additional_effort(context->parameters().grasp_feedforward);
  begin();
  RCLCPP_INFO(context->logger(), "Entered RETURN state");
  return true;
}

std::string ReturnState::update(MoveControlContext * context)
{
  const auto parameters = context->parameters();
  const double above_offset = transfer_height(parameters) - parameters.place_target[2];
  const auto left_above = context->to_link0(
    parameters.place_target, parameters.tool_offset + above_offset);
  const auto right_above = context->to_link0(
    mirror(parameters.place_target), parameters.tool_offset + above_offset);
  const auto left_pregrasp = context->to_link0(
    parameters.grasp_target, parameters.tool_offset + parameters.pregrasp_height);
  const auto right_pregrasp = context->to_link0(
    mirror(parameters.grasp_target), parameters.tool_offset + parameters.pregrasp_height);

  const double state_elapsed = elapsed();
  if (state_elapsed <= parameters.lift_duration) {
    context->move_to(left_above, right_above, state_elapsed, parameters.lift_duration);
  } else {
    context->set_cartesian_targets(
      context->interpolate(
        left_above, left_pregrasp, state_elapsed - parameters.lift_duration,
        parameters.move_duration),
      context->interpolate(
        right_above, right_pregrasp, state_elapsed - parameters.lift_duration,
        parameters.move_duration));
  }
  const double duration = parameters.lift_duration + parameters.move_duration;
  return ready_to_transition(context, duration, kPositionTolerance) ? "pregrasp" : name();
}

}  // namespace move_control
