#ifndef MOVE_CONTROL__MOVE_CONTROL_HPP_
#define MOVE_CONTROL__MOVE_CONTROL_HPP_

#include <array>
#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/robot.hpp>

namespace move_control
{

class MoveControl : public rclcpp::Node
{
public:
  explicit MoveControl(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void status_callback(const robot_interfaces::msg::Robot::SharedPtr msg);
  void publish_target();

  rclcpp::Publisher<robot_interfaces::msg::Robot>::SharedPtr target_pub_;
  rclcpp::Subscription<robot_interfaces::msg::Robot>::SharedPtr status_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;

  std::mutex mutex_;
  std::array<double, 5> joint_target_{};
  robot_interfaces::msg::Robot joints_state_{};
  bool has_state_{false};

  double publish_rate_{100.0};
};

}  // namespace move_control

#endif  // MOVE_CONTROL__MOVE_CONTROL_HPP_
