#ifndef MOVE_CONTROL__FSM_HPP_
#define MOVE_CONTROL__FSM_HPP_

#include <memory>
#include <string>
#include <unordered_map>
#include <utility>

namespace move_control
{

template<typename Context>
class BaseState
{
public:
  explicit BaseState(const std::string & name)
  : name_(name)
  {
  }

  virtual ~BaseState() = default;

  virtual bool enter(Context * context, const std::string & last_state) = 0;
  virtual std::string update(Context * context) = 0;

  const std::string & name() const
  {
    return name_;
  }

private:
  std::string name_;
};

template<typename Context>
class FSM
{
public:
  FSM(Context * context, const std::string & initial_state)
  : context_(context), current_state_(initial_state), first_run_(true)
  {
  }

  bool register_state(std::unique_ptr<BaseState<Context>> state)
  {
    const auto name = state->name();
    return states_.emplace(name, std::move(state)).second;
  }

  bool switch_state(const std::string & state_name)
  {
    const auto state = states_.find(state_name);
    if (state == states_.end()) {
      return false;
    }
    const std::string last_state = first_run_ ? "" : current_state_;
    current_state_ = state_name;
    first_run_ = false;
    state->second->enter(context_, last_state);
    return true;
  }

  void run()
  {
    if (first_run_) {
      switch_state(current_state_);
    }
    states_.at(current_state_)->update(context_);
  }

  const std::string & current_state() const
  {
    return current_state_;
  }

private:
  Context * context_;
  std::string current_state_;
  bool first_run_;
  std::unordered_map<std::string, std::unique_ptr<BaseState<Context>>> states_;
};

}  // namespace move_control

#endif  // MOVE_CONTROL__FSM_HPP_
