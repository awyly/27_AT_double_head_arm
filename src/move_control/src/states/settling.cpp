#include "move_control/states/settling.hpp"

namespace move_control
{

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

bool SettlingState::settle_ready(bool condition, double trajectory_duration) const
{
  const auto now = std::chrono::steady_clock::now();
  if (elapsed() < trajectory_duration || !condition) {
    settled_since_.reset();
    return false;
  }
  if (!settled_since_.has_value()) {
    settled_since_ = now;
  }
  return std::chrono::duration<double>(now - settled_since_.value()).count() >= settle_time_;
}

}  // namespace move_control
