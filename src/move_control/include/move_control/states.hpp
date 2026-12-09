#ifndef MOVE_CONTROL__STATES_HPP_
#define MOVE_CONTROL__STATES_HPP_

#include <chrono>
#include <optional>
#include <string>

#include "move_control/move_control.hpp"

namespace move_control
{

class SettlingState : public BaseState<MoveControlContext>
{
public:
  SettlingState(const std::string & name, double settle_time);

protected:
  void begin();
  double elapsed() const;
  bool ready_to_transition(
    MoveControlContext * context, double trajectory_duration, double position_tolerance) const;

private:
  double settle_time_;
  std::chrono::steady_clock::time_point enter_time_;
  mutable std::optional<std::chrono::steady_clock::time_point> settled_since_;
};

class InitialState : public SettlingState
{
public:
  InitialState();
  bool enter(MoveControlContext * context, const std::string & last_state) override;
  std::string update(MoveControlContext * context) override;
};

class PreGraspState : public SettlingState
{
public:
  PreGraspState();
  bool enter(MoveControlContext * context, const std::string & last_state) override;
  std::string update(MoveControlContext * context) override;
};

class GraspState : public SettlingState
{
public:
  GraspState();
  bool enter(MoveControlContext * context, const std::string & last_state) override;
  std::string update(MoveControlContext * context) override;
};

class LiftState : public SettlingState
{
public:
  LiftState();
  bool enter(MoveControlContext * context, const std::string & last_state) override;
  std::string update(MoveControlContext * context) override;
};

class PlaceState : public SettlingState
{
public:
  PlaceState();
  bool enter(MoveControlContext * context, const std::string & last_state) override;
  std::string update(MoveControlContext * context) override;
};

class ReturnState : public SettlingState
{
public:
  ReturnState();
  bool enter(MoveControlContext * context, const std::string & last_state) override;
  std::string update(MoveControlContext * context) override;
};

}  // namespace move_control

#endif  // MOVE_CONTROL__STATES_HPP_
