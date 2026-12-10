#include "move_control/states/place.hpp"

#include <algorithm>
#include <array>

namespace move_control
{

PlaceState::PlaceState()
: SettlingState("place")
{
}

bool PlaceState::enter(MoveControlContext * context, const std::string & last_state)
{
  (void)last_state;
  context->set_suction_attached(false);
  context->capture_start();
  context->set_additional_effort({0.0, 0.0});
  begin();
  RCLCPP_INFO(context->logger(), "Entered PLACE state");
  return true;
}

std::string PlaceState::update(MoveControlContext * context)
{
  const auto parameters = context->parameters();
  const double pregrasp_joint1 = std::clamp(parameters.pregrasp_joints[0], 0.0, 1.22173);
  const std::array<double, 2> pregrasp_joints = {
    pregrasp_joint1, parameters.pregrasp_joints[1]
  };
  context->move_joints_to(
    pregrasp_joints, pregrasp_joints, elapsed(), parameters.move_duration);
  return name();
}

}  // namespace move_control
