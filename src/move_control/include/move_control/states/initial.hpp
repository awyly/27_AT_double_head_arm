#ifndef MOVE_CONTROL__STATES__INITIAL_HPP_
#define MOVE_CONTROL__STATES__INITIAL_HPP_

#include "move_control/states/settling.hpp"

namespace move_control
{

class InitialState : public SettlingState
{
public:
  InitialState();
  bool enter(MoveControlContext * context, const std::string & last_state) override;
  std::string update(MoveControlContext * context) override;
};

}  // namespace move_control

#endif  // MOVE_CONTROL__STATES__INITIAL_HPP_
