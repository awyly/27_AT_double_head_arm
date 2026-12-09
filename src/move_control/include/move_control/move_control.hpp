#ifndef MOVE_CONTROL__MOVE_CONTROL_HPP_
#define MOVE_CONTROL__MOVE_CONTROL_HPP_

#include <array>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolverpos_nr_jl.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/chainidsolver_recursive_newton_euler.hpp>
#include <kdl/frames.hpp>
#include <kdl/jntarray.hpp>
#include <rclcpp/rclcpp.hpp>
#include <robot_interfaces/msg/robot.hpp>

namespace move_control
{

class MoveControl : public rclcpp::Node
{
public:
  explicit MoveControl(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  class ArmIKSolver
  {
  public:
    ArmIKSolver(
      const KDL::Chain & chain,
      double joint1_min, double joint1_max,
      double joint2_min, double joint2_max,
      double joint3_min, double joint3_max);
    std::array<double, 2> solve(const KDL::Vector & target);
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

  void publish_target();
  KDL::Vector to_link0(const std::array<double, 3> & point, double z_offset) const;

  rclcpp::Publisher<robot_interfaces::msg::Robot>::SharedPtr target_pub_;
  rclcpp::Subscription<robot_interfaces::msg::Robot>::SharedPtr status_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  std::unique_ptr<ArmIKSolver> left_solver_;
  std::unique_ptr<ArmIKSolver> right_solver_;

  std::mutex mutex_;
  robot_interfaces::msg::Robot joints_state_{};
  int state_{1};
  int active_state_{1};
  std::chrono::steady_clock::time_point lift_start_time_{};
  double publish_rate_{100.0};
  double pregrasp_joint1_{0.25};
  double pregrasp_joint2_{0.15};
  double lift_height_{0.03};
  double lift_duration_{1.0};
  double tool_offset_{0.0595};
  std::array<double, 3> grasp_target_{0.030752, 0.46, 0.2};
  std::array<double, 3> base_origin_{0.020252, 0.0, 0.0203};
  std::array<double, 6> joint_limits_{0.0, 3.14, -0.36, 3.0, -3.1416, 3.1416};
  std::array<double, 2> grasp_feedforward_{0.0, 0.0};
};

}  // namespace move_control

#endif  // MOVE_CONTROL__MOVE_CONTROL_HPP_
