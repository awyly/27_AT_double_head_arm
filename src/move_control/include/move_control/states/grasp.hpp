#ifndef MOVE_CONTROL__STATES__GRASP_HPP_
#define MOVE_CONTROL__STATES__GRASP_HPP_

#include "move_control/states/settling.hpp"

namespace move_control
{

inline constexpr double kGraspPositionTolerance = 0.02;

class GraspState : public SettlingState
{
public:
  GraspState();
  bool enter(MoveControlContext * context, const std::string & last_state) override;
  std::string update(MoveControlContext * context) override;

private:
  bool suction_request_sent_{false};
  std::chrono::steady_clock::time_point last_suction_request_{};
};

}  // namespace move_control

#endif  // MOVE_CONTROL__STATES__GRASP_HPP_
