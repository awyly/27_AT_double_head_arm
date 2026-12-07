#include "arm_controller/arm_controller.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <pluginlib/class_list_macros.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <utility>

#include <robot_interfaces/msg/joint.hpp>

namespace arm_controller
{
  namespace
  {
    constexpr std::array<const char *, 7> kJointNames = {
      "joint_0", "left_joint1", "left_joint2", "left_joint3", "right_joint1", "right_joint2", "right_joint3"
    };

    constexpr std::array<size_t, 5> kStateJointIndex = {0, 1, 2, 4, 5};

    double clamp(double value, double min, double max)
    {
      return std::clamp(value, min, max);
    }

    bool valid_position_limits(const std::vector<double> & min, const std::vector<double> & max)
    {
      if (min.size() != kJointNames.size() || max.size() != kJointNames.size()) {
        return false;
      }
      for (size_t i = 0; i < min.size(); ++i) {
        if (min[i] > max[i]) {
          return false;
        }
      }
      return true;
    }

    using RobotMsg = robot_interfaces::msg::Robot;
    using JointMsg = robot_interfaces::msg::Joint;

    JointMsg & joint_at(RobotMsg & robot, size_t index)
    {
      return index == 0 ? robot.gimbal
                        : robot.arms[(index - 1) / 3].joints[(index - 1) % 3];
    }

  }  

ArmController::ArmController()
{
  joints_name_.assign(kJointNames.begin(), kJointNames.end());
}

controller_interface::CallbackReturn ArmController::on_init()
{
  auto node = get_node();

  state_publisher_ = node->create_publisher<robot_interfaces::msg::Robot>("arm_status", 10);
  target_subscriber_ = node->create_subscription<robot_interfaces::msg::Robot>(
    "arm_target", 10, [this](const robot_interfaces::msg::Robot & msg) { joints_target_ = msg; });

  auto declare_if_needed = [node](const std::string & name, const auto & value) {
    if (!node->has_parameter(name)) {
      node->declare_parameter(name, value);
    }
  };
  declare_if_needed("base_kp", base_kp_);
  declare_if_needed("base_kd", base_kd_);
  declare_if_needed("base_effort_limit", base_effort_limit_);
  declare_if_needed("base_motor_effort_limit", base_motor_effort_limit_);
  declare_if_needed("base_belt_ratio", base_belt_ratio_);
  declare_if_needed("base_torque_to_motor", base_torque_to_motor_);
  declare_if_needed("arm_kp", arm_kp_);
  declare_if_needed("arm_kd", arm_kd_);
  declare_if_needed("left_joint1_ff", left_joint1_ff_);
  declare_if_needed("left_joint2_ff", left_joint2_ff_);
  declare_if_needed("right_joint1_ff", right_joint1_ff_);
  declare_if_needed("right_joint2_ff", right_joint2_ff_);
  declare_if_needed("arm_effort_limit", arm_effort_limit_);
  declare_if_needed("joint_position_min", position_min_);
  declare_if_needed("joint_position_max", position_max_);
  declare_if_needed("torque_filter_gate", torque_filter_gate_);
  declare_if_needed("omega_filter_gate", omega_filter_gate_);
  declare_if_needed("left_joint3_gain", left_joint3_gain_);
  declare_if_needed("right_joint3_gain", right_joint3_gain_);
  declare_if_needed("left_joint3_offset", left_joint3_offset_);
  declare_if_needed("right_joint3_offset", right_joint3_offset_);
  declare_if_needed("joint3_follow_kinematics", joint3_follow_kinematics_);
  declare_if_needed("initial_gimbal_rad", initial_gimbal_rad_);
  declare_if_needed("initial_joint1_rad", initial_joint1_rad_);
  declare_if_needed("initial_joint2_rad", initial_joint2_rad_);
  declare_if_needed("initial_joint3_rad", initial_joint3_rad_);

  param_cb_ = node->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      try {
        for (const auto & param : params) {
          const auto & name = param.get_name();
          if (name == "base_kp") {
          base_kp_ = param.as_double();
        } else if (name == "base_kd") {
          base_kd_ = param.as_double();
        } else if (name == "base_effort_limit") {
          base_effort_limit_ = std::max(0.0, param.as_double());
        } else if (name == "base_motor_effort_limit") {
          base_motor_effort_limit_ = std::max(0.0, param.as_double());
        } else if (name == "base_belt_ratio") {
          base_belt_ratio_ = std::max(1e-6, param.as_double());
        } else if (name == "base_torque_to_motor") {
          base_torque_to_motor_ = param.as_bool();
        } else if (name == "arm_kp") {
          arm_kp_ = param.as_double();
        } else if (name == "arm_kd") {
          arm_kd_ = param.as_double();
        } else if (name == "left_joint1_ff") {
          left_joint1_ff_ = param.as_double();
        } else if (name == "left_joint2_ff") {
          left_joint2_ff_ = param.as_double();
        } else if (name == "right_joint1_ff") {
          right_joint1_ff_ = param.as_double();
        } else if (name == "right_joint2_ff") {
          right_joint2_ff_ = param.as_double();
        } else if (name == "arm_effort_limit") {
          arm_effort_limit_ = std::max(0.0, param.as_double());
        } else if (name == "joint_position_min" || name == "joint_position_max") {
          auto values = param.as_double_array();
          auto & target = (name == "joint_position_min") ? position_min_ : position_max_;
          auto & other = (name == "joint_position_min") ? position_max_ : position_min_;
          const auto min = (name == "joint_position_min") ? values : other;
          const auto max = (name == "joint_position_min") ? other : values;
          if (!valid_position_limits(min, max)) {
            result.successful = false;
            result.reason = "joint_position_min/max must have 7 ordered entries";
          } else {
            target = std::move(values);
          }
        } else if (name == "torque_filter_gate") {
          torque_filter_gate_ = clamp(param.as_double(), 0.0, 1.0);
        } else if (name == "omega_filter_gate") {
          omega_filter_gate_ = clamp(param.as_double(), 0.0, 1.0);
        } else if (name == "left_joint3_gain") {
          left_joint3_gain_ = param.as_double();
        } else if (name == "right_joint3_gain") {
          right_joint3_gain_ = param.as_double();
        } else if (name == "left_joint3_offset") {
          left_joint3_offset_ = param.as_double();
        } else if (name == "right_joint3_offset") {
          right_joint3_offset_ = param.as_double();
        } else if (name == "joint3_follow_kinematics") {
          joint3_follow_kinematics_ = param.as_bool();
        } else if (name == "initial_gimbal_rad") {
          initial_gimbal_rad_ = param.as_double();
        } else if (name == "initial_joint1_rad") {
          initial_joint1_rad_ = param.as_double();
        } else if (name == "initial_joint2_rad") {
          initial_joint2_rad_ = param.as_double();
        } else if (name == "initial_joint3_rad") {
          initial_joint3_rad_ = param.as_double();
        }
        }
      } catch (const std::exception & e) {
        result.successful = false;
        result.reason = e.what();
      }
      return result;
    });

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn ArmController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  base_kp_ = node->get_parameter("base_kp").as_double();
  base_kd_ = node->get_parameter("base_kd").as_double();
  base_effort_limit_ = std::max(0.0, node->get_parameter("base_effort_limit").as_double());
  base_motor_effort_limit_ = std::max(0.0, node->get_parameter("base_motor_effort_limit").as_double());
  base_belt_ratio_ = std::max(1e-6, node->get_parameter("base_belt_ratio").as_double());
  base_torque_to_motor_ = node->get_parameter("base_torque_to_motor").as_bool();
  arm_kp_ = node->get_parameter("arm_kp").as_double();
  arm_kd_ = node->get_parameter("arm_kd").as_double();
  left_joint1_ff_ = node->get_parameter("left_joint1_ff").as_double();
  left_joint2_ff_ = node->get_parameter("left_joint2_ff").as_double();
  right_joint1_ff_ = node->get_parameter("right_joint1_ff").as_double();
  right_joint2_ff_ = node->get_parameter("right_joint2_ff").as_double();
  arm_effort_limit_ = std::max(0.0, node->get_parameter("arm_effort_limit").as_double());
  position_min_ = node->get_parameter("joint_position_min").as_double_array();
  position_max_ = node->get_parameter("joint_position_max").as_double_array();
  if (!valid_position_limits(position_min_, position_max_)) {
    RCLCPP_ERROR(node->get_logger(), "joint_position_min/max must have 7 ordered entries");
    return controller_interface::CallbackReturn::ERROR;
  }
  torque_filter_gate_ = clamp(node->get_parameter("torque_filter_gate").as_double(), 0.0, 1.0);
  omega_filter_gate_ = clamp(node->get_parameter("omega_filter_gate").as_double(), 0.0, 1.0);
  left_joint3_gain_ = node->get_parameter("left_joint3_gain").as_double();
  right_joint3_gain_ = node->get_parameter("right_joint3_gain").as_double();
  left_joint3_offset_ = node->get_parameter("left_joint3_offset").as_double();
  right_joint3_offset_ = node->get_parameter("right_joint3_offset").as_double();
  joint3_follow_kinematics_ = node->get_parameter("joint3_follow_kinematics").as_bool();
  initial_gimbal_rad_ = node->get_parameter("initial_gimbal_rad").as_double();
  initial_joint1_rad_ = node->get_parameter("initial_joint1_rad").as_double();
  initial_joint2_rad_ = node->get_parameter("initial_joint2_rad").as_double();
  initial_joint3_rad_ = node->get_parameter("initial_joint3_rad").as_double();

  joints_target_ = robot_interfaces::msg::Robot();
  joints_state_ = robot_interfaces::msg::Robot();
  const std::array<double, 7> initial_targets = {
    initial_gimbal_rad_, initial_joint1_rad_, initial_joint2_rad_, initial_joint3_rad_,
    initial_joint1_rad_, initial_joint2_rad_, initial_joint3_rad_
  };
  for (size_t i = 0; i < kJointNames.size(); ++i) {
    auto & target_joint = joint_at(joints_target_, i);
    target_joint.rad = static_cast<float>(clamp(initial_targets[i], position_min_[i], position_max_[i]));
    target_joint.omega = 0.0;
    target_joint.torque = 0.0;
  }

  RCLCPP_INFO(node->get_logger(), "ArmController configured for %zu joints", joints_name_.size());
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn ArmController::on_activate(const rclcpp_lifecycle::State &)
{
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn ArmController::on_deactivate(const rclcpp_lifecycle::State &)
{
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type ArmController::update(const rclcpp::Time &, const rclcpp::Duration &)
{
  // joint1/joint2 and the gimbal provide feedback; joint3 is a virtual joint with no feedback.
  for (size_t s = 0; s < kStateJointIndex.size(); ++s) {
    auto & state = joint_at(joints_state_, kStateJointIndex[s]);
    state.rad = static_cast<float>(state_interfaces_[s * 3 + 0].get_value());
    state.omega = static_cast<float>(
      omega_filter_gate_ * state.omega + (1.0 - omega_filter_gate_) * state_interfaces_[s * 3 + 1].get_value());
    state.torque = static_cast<float>(
      torque_filter_gate_ * state.torque + (1.0 - torque_filter_gate_) * state_interfaces_[s * 3 + 2].get_value());
  }

  std::array<double, 7> command{};
  const auto & base_target = joints_target_.gimbal;
  const auto & base_state = joints_state_.gimbal;
  const double base_target_rad = clamp(base_target.rad, position_min_[0], position_max_[0]);
  double base_effort = base_kp_ * (base_target_rad - base_state.rad)
    + base_kd_ * (base_target.omega - base_state.omega) + base_target.torque;
  const double gimbal_joint_limit = std::min(base_effort_limit_, base_belt_ratio_ * base_motor_effort_limit_);
  base_effort = clamp(base_effort, -gimbal_joint_limit, gimbal_joint_limit);
  command[0] = base_torque_to_motor_
    ? clamp(base_effort / base_belt_ratio_, -base_motor_effort_limit_, base_motor_effort_limit_)
    : base_effort;

  for (size_t arm : {LEFT, RIGHT}) {
    const size_t offset = 1 + arm * JOINTS_PER_ARM;
    const auto & targets = joints_target_.arms[arm].joints;
    const auto & states = joints_state_.arms[arm].joints;
    const double arm_gain = (arm == LEFT) ? left_joint3_gain_ : right_joint3_gain_;
    const double arm_offset = (arm == LEFT) ? left_joint3_offset_ : right_joint3_offset_;
    const double joint3_target = joint3_follow_kinematics_
      ? arm_gain * (targets[0].rad + targets[1].rad) + arm_offset
      : targets[2].rad;

    for (size_t j = 0; j < 2; ++j) {
      const double target_rad = clamp(targets[j].rad, position_min_[offset + j], position_max_[offset + j]);
      const double feedforward = (arm == LEFT)
        ? ((j == 0) ? left_joint1_ff_ : left_joint2_ff_)
        : ((j == 0) ? right_joint1_ff_ : right_joint2_ff_);
      const double effort = arm_kp_ * (target_rad - states[j].rad)
        + arm_kd_ * (targets[j].omega - states[j].omega) + feedforward + targets[j].torque;
      command[offset + j] = clamp(effort, -arm_effort_limit_, arm_effort_limit_);
    }

    command[offset + 2] = clamp(joint3_target, position_min_[offset + 2], position_max_[offset + 2]);
    auto & joint3_state = joint_at(joints_state_, offset + 2);
    joint3_state.rad = static_cast<float>(command[offset + 2]);
    joint3_state.omega = 0.0f;
    joint3_state.torque = 0.0f;
  }

  state_publisher_->publish(joints_state_);

  for (size_t i = 0; i < command.size(); ++i) {
    command_interfaces_[i].set_value(command[i]);
  }

  return controller_interface::return_type::OK;
}

controller_interface::InterfaceConfiguration ArmController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  cfg.names.push_back("joint_0/effort");
  for (size_t i = 1; i < joints_name_.size(); ++i) {
    const char * interface = (i == 3 || i == 6) ? "position" : "effort";
    cfg.names.push_back(joints_name_[i] + "/" + interface);
  }
  return cfg;
}

controller_interface::InterfaceConfiguration ArmController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (size_t index : kStateJointIndex) {
    const auto & name = joints_name_[index];
    cfg.names.push_back(name + "/position");
    cfg.names.push_back(name + "/velocity");
    cfg.names.push_back(name + "/effort");
  }
  return cfg;
}
} 

PLUGINLIB_EXPORT_CLASS(arm_controller::ArmController, controller_interface::ControllerInterface)
