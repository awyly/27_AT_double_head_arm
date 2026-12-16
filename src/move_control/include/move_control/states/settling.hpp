#ifndef MOVE_CONTROL__STATES__SETTLING_HPP_
#define MOVE_CONTROL__STATES__SETTLING_HPP_

#include <chrono>
#include <optional>
#include <string>

#include "move_control/move_control.hpp"

namespace move_control
{

inline constexpr double kPositionTolerance = 0.005;

class SettlingState : public BaseState<MoveControlContext>
{
public:
  explicit SettlingState(const std::string & name, double settle_time = 0.3);

protected:
  void begin();
  double elapsed() const;
  bool ready_to_transition(
    MoveControlContext * context, double trajectory_duration, double position_tolerance) const;
  bool settle_ready(bool condition, double trajectory_duration) const;

private:
  double settle_time_;
  std::chrono::steady_clock::time_point enter_time_;
  mutable std::optional<std::chrono::steady_clock::time_point> settled_since_;
};

}  // namespace move_control

#endif  // MOVE_CONTROL__STATES__SETTLING_HPP_
