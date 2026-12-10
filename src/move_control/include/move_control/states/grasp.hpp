#ifndef MOVE_CONTROL__STATES__GRASP_HPP_
#define MOVE_CONTROL__STATES__GRASP_HPP_

#include "move_control/states/settling.hpp"

namespace move_control
{

class GraspState : public SettlingState
{
public:
  GraspState();
  bool enter(MoveControlContext * context, const std::string & last_state) override;
  std::string update(MoveControlContext * context) override;

private:
  bool suction_request_sent_{false};
};

}  // namespace move_control

#endif  // MOVE_CONTROL__STATES__GRASP_HPP_
