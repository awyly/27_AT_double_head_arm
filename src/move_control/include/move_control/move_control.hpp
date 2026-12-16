#ifndef MOVE_CONTROL__MOVE_CONTROL_HPP_
#define MOVE_CONTROL__MOVE_CONTROL_HPP_

#include <array>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/chainidsolver_recursive_newton_euler.hpp>
#include <kdl/frames.hpp>
#include <kdl/jntarray.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/robot.hpp>
#include <std_msgs/msg/string.hpp>

#include "move_control/fsm.hpp"

namespace move_control
{

enum class ArmSide { Left, Right };

class MoveControlContext
{
public:
  struct Parameters
  {
    double pregrasp_height{0.03};
    double lift_height{0.03};
    double move_duration{2.0};
    double lift_duration{1.0};
    double tool_offset{0.0595};
    double gimbal_assist_left{0.0};
    double gimbal_assist_right{0.0};
    std::array<double, 2> pregrasp_joints{1.3, 1.2};
    std::array<double, 3> grasp_target{-0.46, -0.7, 0.2};
    std::array<double, 3> place_target{0.030752, 0.25, 0.2};
    std::array<double, 2> grasp_feedforward{0.0, 0.0};
  };

  class ArmSolver
  {
public:
    ArmSolver(
      const KDL::Chain & chain,
      double joint1_min, double joint1_max,
      double joint2_min, double joint2_max,
      double joint3_min, double joint3_max);
    std::array<double, 2> solve(const KDL::Vector & target);
    KDL::Vector forward(double joint1, double joint2, double joint3);
    std::array<double, 2> gravity_feedforward(const std::array<double, 2> & joint12);

private:
    KDL::Chain chain_;
    KDL::ChainFkSolverPos_recursive fk_;
    KDL::ChainIkSolverVel_pinv velocity_solver_;
    KDL::ChainIdSolver_RNE gravity_solver_;
    KDL::JntArray lower_;
    KDL::JntArray upper_;
    KDL::JntArray seed_;
  };

  explicit MoveControlContext(rclcpp::Node & node);

  Parameters parameters() const;
  robot_interfaces::msg::Robot joints_state() const;
  rclcpp::Logger logger() const;

  KDL::Vector to_link0(const std::array<double, 3> & point, double z_offset) const;
  KDL::Vector to_link0(
    const std::array<double, 3> & point, double z_offset, double gimbal) const;
  std::array<double, 3> mirror(const std::array<double, 3> & point) const;
  std::array<double, 2> gimbal_angles_for(const std::array<double, 3> & point) const;
  KDL::Vector interpolate(
    const KDL::Vector & start, const KDL::Vector & target, double elapsed, double duration) const;

  void latch_grasp_target();
  std::array<double, 3> grasp_target() const;
  void capture_start();
  void set_joint_targets(
    const std::array<double, 2> & left, const std::array<double, 2> & right);
  void set_cartesian_targets(const KDL::Vector & left, const KDL::Vector & right);
  void move_to(
    const KDL::Vector & left, const KDL::Vector & right, double elapsed, double duration);
  void move_joints_to(
    const std::array<double, 2> & left, const std::array<double, 2> & right,
    double elapsed, double duration);
  void set_additional_effort(const std::array<double, 2> & effort);
  bool target_reached(double tolerance) const;
  void set_gimbal_target(double rad);
  double gimbal_target() const;
  double gimbal_state() const;
  bool gimbal_reached(double tolerance) const;
  std::array<double, 2> solve_arm(ArmSide side, const KDL::Vector & target);
  void set_arm_joint_targets(ArmSide side, const std::array<double, 2> & joints);
  std::array<double, 2> arm_joint_start(ArmSide side) const;
  bool arm_reached(ArmSide side, double tolerance) const;
  void publish_target();
  bool suction_attached(ArmSide side) const;
  void set_suction_attached(bool attached);
  void set_suction_attached(bool attached, ArmSide side);

  std::array<double, 2> left_joint12_{0.0, 0.0};
  std::array<double, 2> right_joint12_{0.0, 0.0};

private:
  rclcpp::Node & node_;
  rclcpp::Publisher<robot_interfaces::msg::Robot>::SharedPtr target_pub_;
  rclcpp::Subscription<robot_interfaces::msg::Robot>::SharedPtr status_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr grasp_target_sub_;
  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr suction_parameter_client_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  std::unique_ptr<ArmSolver> left_solver_;
  std::unique_ptr<ArmSolver> right_solver_;

  mutable std::mutex mutex_;
  Parameters parameters_;
  robot_interfaces::msg::Robot joints_state_;
  std::array<double, 3> base_origin_{0.0, -0.69997825, 0.0203};
  std::array<double, 6> joint_limits_{0.0, 3.14, -0.36, 3.0, -3.1416, 3.1416};
  std::array<double, 2> additional_effort_{0.0, 0.0};
  double gimbal_target_{0.0};
  double gimbal_limit_{1.57};
  std::array<double, 3> received_target_{-0.46, -0.7, 0.2};
  bool received_target_valid_{false};
  std::array<double, 3> latched_target_{-0.46, -0.7, 0.2};
  std::array<bool, 2> suction_attached_{false, false};
  KDL::Vector left_start_{};
  KDL::Vector right_start_{};
  std::array<double, 2> left_joint_start_{0.0, 0.0};
  std::array<double, 2> right_joint_start_{0.0, 0.0};
};

class MoveControl : public rclcpp::Node
{
public:
  explicit MoveControl(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void register_states();
  void update();
  void publish_state(const std::string & state_name);
  static std::string state_name(int state);

  MoveControlContext context_;
  FSM<MoveControlContext> fsm_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  std::mutex mutex_;
  int requested_state_{0};
};

}  // namespace move_control

#endif  // MOVE_CONTROL__MOVE_CONTROL_HPP_
