#include "move_control/move_control_test.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <exception>
#include <stdexcept>

#include <rcl_interfaces/msg/floating_point_range.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

namespace move_control
{

MoveControl::MoveControl(const rclcpp::NodeOptions & options)
: Node("move_control", options)
{
  publish_rate_ = declare_parameter<double>("publish_rate", 100.0);
  const auto target_topic = declare_parameter<std::string>("target_topic", "/arm_target");

  auto declare_target = [this](
                          const std::string & name, double min, double max,
                          const std::string & description) {
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.description = description;
      rcl_interfaces::msg::FloatingPointRange range;
      range.from_value = min;
      range.to_value = max;
      range.step = 0.01;
      descriptor.floating_point_range.push_back(range);
      return declare_parameter<double>(name, 0.0, descriptor);
    };

  joint_target_[0] = declare_target(
    "joint_0_target", -1.57, 1.57, "云台 joint_0 目标角 (rad)");
  joint_target_[1] = declare_target(
    "left_joint1_target", 0.0, 3.14, "左大臂 left_joint1 目标角 (rad)");
  joint_target_[2] = declare_target(
    "left_joint2_target", -0.36, 3.0, "左小臂 left_joint2 目标角 (rad)");
  joint_target_[3] = declare_target(
    "right_joint1_target", 0.0, 3.14, "右大臂 right_joint1 目标角 (rad)");
  joint_target_[4] = declare_target(
    "right_joint2_target", -0.36, 3.0, "右小臂 right_joint2 目标角 (rad)");

  target_pub_ = create_publisher<robot_interfaces::msg::Robot>(target_topic, 10);
  status_sub_ = create_subscription<robot_interfaces::msg::Robot>(
    "/arm_status", 10,
    [this](const robot_interfaces::msg::Robot::SharedPtr msg) { status_callback(msg); });

  param_cb_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      auto value_of = [](const rclcpp::Parameter & param) -> double {
          if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
            return param.as_double();
          }
          if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
            return static_cast<double>(param.as_int());
          }
          throw std::runtime_error("expected double or integer parameter");
        };
      try {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto & param : params) {
          const auto & name = param.get_name();
          if (name == "joint_0_target") {
            joint_target_[0] = value_of(param);
          } else if (name == "left_joint1_target") {
            joint_target_[1] = value_of(param);
          } else if (name == "left_joint2_target") {
            joint_target_[2] = value_of(param);
          } else if (name == "right_joint1_target") {
            joint_target_[3] = value_of(param);
          } else if (name == "right_joint2_target") {
            joint_target_[4] = value_of(param);
          }
        }
      } catch (const std::exception & e) {
        result.successful = false;
        result.reason = e.what();
      }
      return result;
    });

  const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, publish_rate_));
  timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    [this]() { publish_target(); });

  RCLCPP_INFO(
    get_logger(),
    "Publishing %s at %.1f Hz; use rqt_reconfigure parameters joint_0_target, "
    "left_joint1_target, left_joint2_target, right_joint1_target, right_joint2_target",
    target_topic.c_str(), publish_rate_);
}

void MoveControl::status_callback(const robot_interfaces::msg::Robot::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  joints_state_ = *msg;
  has_state_ = true;
}

void MoveControl::publish_target()
{
  std::array<double, 5> target{};
  robot_interfaces::msg::Robot state;
  bool has_state = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    target = joint_target_;
    state = joints_state_;
    has_state = has_state_;
  }

  robot_interfaces::msg::Robot msg;
  msg.gimbal.rad = static_cast<float>(target[0]);
  msg.gimbal.omega = 0.0f;
  msg.gimbal.torque = 0.0f;

  const auto fill_arm = [&msg](size_t arm, double joint1, double joint2, double joint3) {
      auto & joints = msg.arms[arm].joints;
      joints[0].rad = static_cast<float>(joint1);
      joints[1].rad = static_cast<float>(joint2);
      joints[2].rad = static_cast<float>(joint3);
      for (auto & joint : joints) {
        joint.omega = 0.0f;
        joint.torque = 0.0f;
      }
    };

  // joint3 用实测 joint1-joint2，保证吸盘与 URDF 静态显示一致竖直向下。
  const double left_joint3 = has_state
    ? static_cast<double>(state.arms[0].joints[0].rad - state.arms[0].joints[1].rad)
    : target[1] - target[2];
  const double right_joint3 = has_state
    ? static_cast<double>(state.arms[1].joints[0].rad - state.arms[1].joints[1].rad)
    : target[3] - target[4];

  fill_arm(0, target[1], target[2], left_joint3);
  fill_arm(1, target[3], target[4], right_joint3);

  target_pub_->publish(msg);
}

}  // namespace move_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<move_control::MoveControl>());
  rclcpp::shutdown();
  return 0;
}
