#ifndef MOVE_CONTROL__STATES__GRASP_HPP_
#define MOVE_CONTROL__STATES__GRASP_HPP_

#include <array>
#include <chrono>

#include "move_control/states/settling.hpp"

namespace move_control
{

inline constexpr double kGraspPositionTolerance = 0.06;
inline constexpr double kGimbalAngleTolerance = 0.03;

class GraspState : public SettlingState
{
public:
  GraspState();
  bool enter(MoveControlContext * context, const std::string & last_state) override;
  std::string update(MoveControlContext * context) override;

private:
  bool current_phase_done(MoveControlContext * context, double duration) const;
  void request_suction(MoveControlContext * context, ArmSide side);

  ArmSide phase_{ArmSide::Left};
  double phase_gimbal_start_{0.0};
  std::array<double, 2> gimbal_goals_{0.0, 0.0};
  bool suction_request_sent_{false};
  bool completion_logged_{false};
  std::chrono::steady_clock::time_point last_suction_request_{};
};

}  // namespace move_control

#endif  // MOVE_CONTROL__STATES__GRASP_HPP_
