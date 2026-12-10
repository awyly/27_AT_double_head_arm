#ifndef MOVE_CONTROL__STATES__PREGRASP_HPP_
#define MOVE_CONTROL__STATES__PREGRASP_HPP_

#include "move_control/states/settling.hpp"

namespace move_control
{

class PreGraspState : public SettlingState
{
public:
  PreGraspState();
  bool enter(MoveControlContext * context, const std::string & last_state) override;
  std::string update(MoveControlContext * context) override;
};

}  // namespace move_control

#endif  // MOVE_CONTROL__STATES__PREGRASP_HPP_
