#ifndef ARM_CONTROLLER__ARM_CONTROLLER_HPP_
#define ARM_CONTROLLER__ARM_CONTROLLER_HPP_

#include <array>
#include <chrono>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <robot_interfaces/msg/robot.hpp>

namespace arm_controller
{
  class ArmController : public controller_interface::ControllerInterface
  {
  public:
    ArmController();

    controller_interface::CallbackReturn on_init() override;
    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

    controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  private:
    static constexpr size_t LEFT = 0;
    static constexpr size_t RIGHT = 1;
    static constexpr size_t JOINTS_PER_ARM = 3;

    rclcpp::Publisher<robot_interfaces::msg::Robot>::SharedPtr state_publisher_;
    rclcpp::Subscription<robot_interfaces::msg::Robot>::SharedPtr target_subscriber_;
    rclcpp_lifecycle::LifecycleNode::OnSetParametersCallbackHandle::SharedPtr param_cb_;

    robot_interfaces::msg::Robot joints_target_;
    robot_interfaces::msg::Robot joints_state_;

    std::vector<std::string> joints_name_;

  
    double base_kp_{50.0};
    double base_kd_{3.0};
    double base_effort_limit_{4.0};
    double base_motor_effort_limit_{1.0};
    double base_belt_ratio_{4.0};
    bool base_torque_to_motor_{false};

  
    double arm_kp_{30.0};
    double arm_kd_{3.0};
    double left_joint1_ff_{0.0};
    double left_joint2_ff_{0.0};
    double right_joint1_ff_{0.0};
    double right_joint2_ff_{0.0};
    double arm_effort_limit_{1.8};

    std::vector<double> position_min_;
    std::vector<double> position_max_;

    double initial_gimbal_rad_{0.0};
    double initial_joint1_rad_{0.0};
    double initial_joint2_rad_{0.0};
    double initial_joint3_rad_{0.0};

    double torque_filter_gate_{0.8};
    double omega_filter_gate_{0.8};
    double left_joint3_gain_{-1.0};
    double right_joint3_gain_{-1.0};
    double left_joint3_offset_{0.0};
    double right_joint3_offset_{0.0};
    bool joint3_follow_kinematics_{true};
    double joint3_position_kp_{30.0};
  };
}  

#endif  // ARM_CONTROLLER__ARM_CONTROLLER_HPP_
