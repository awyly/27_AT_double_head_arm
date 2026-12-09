#include "move_control/move_control.hpp"

#include <algorithm>
#include <chrono>

#include <kdl_parser/kdl_parser.hpp>
#include <rcl_interfaces/msg/integer_range.hpp>

namespace move_control
{

MoveControl::ArmIKSolver::ArmIKSolver(
  const KDL::Chain & chain,
  double joint1_min, double joint1_max,
  double joint2_min, double joint2_max,
  double joint3_min, double joint3_max)
: chain_(chain),
  fk_(chain_),
  velocity_solver_(chain_),
  gravity_solver_(chain_, KDL::Vector(0.0, 0.0, -9.81)),
  lower_(chain_.getNrOfJoints()),
  upper_(chain_.getNrOfJoints()),
  seed_(chain_.getNrOfJoints())
{
  lower_(0) = joint1_min;
  upper_(0) = joint1_max;
  lower_(1) = joint2_min;
  upper_(1) = joint2_max;
  lower_(2) = joint3_min;
  upper_(2) = joint3_max;
  // 固定低力矩分支，保证左右臂及状态3/4始终选择一致的逆解。
  seed_(0) = 2.4;
  seed_(1) = 2.1;
  seed_(2) = 0.6;
}

std::array<double, 2> MoveControl::ArmIKSolver::solve(const KDL::Vector & target)
{
  KDL::JntArray q = seed_;
  KDL::JntArray qdot(chain_.getNrOfJoints());
  KDL::Frame current;

  for (int iteration = 0; iteration < 200; ++iteration) {
    fk_.JntToCart(q, current);
    KDL::Twist error;
    error.vel = target - current.p;
    error.rot = KDL::Vector(0.0, 0.0, 0.0);
    velocity_solver_.CartToJnt(q, error, qdot);
    for (unsigned int i = 0; i < chain_.getNrOfJoints(); ++i) {
      q(i) = std::min(upper_(i), std::max(lower_(i), q(i) + 0.2 * qdot(i)));
    }
    if (error.vel.Norm() < 1e-5) {
      break;
    }
  }

  return {q(0), q(1)};
}

std::array<double, 2> MoveControl::ArmIKSolver::gravity_feedforward(
  const std::array<double, 2> & joint12)
{
  KDL::JntArray q(chain_.getNrOfJoints());
  KDL::JntArray qdot(chain_.getNrOfJoints());
  KDL::JntArray qddot(chain_.getNrOfJoints());
  KDL::JntArray torque(chain_.getNrOfJoints());
  q(0) = joint12[0];
  q(1) = joint12[1];
  q(2) = joint12[0] - joint12[1];
  std::vector<KDL::Wrench> wrenches(chain_.getNrOfSegments());
  gravity_solver_.CartToJnt(q, qdot, qddot, wrenches, torque);
  return {torque(0), torque(1)};
}

MoveControl::MoveControl(const rclcpp::NodeOptions & options)
: Node("move_control", options)
{
  publish_rate_ = declare_parameter<double>("publish_rate", 100.0);
  const auto target_topic = declare_parameter<std::string>("target_topic", "/arm_target");
  const auto urdf_file = declare_parameter<std::string>(
    "robot_description_file",
    "/home/yzy/PROJECT/27_AT_double_head_arm/install/double_head_arm/share/double_head_arm/model/double_head_arm.urdf");

  rcl_interfaces::msg::ParameterDescriptor state_descriptor;
  rcl_interfaces::msg::IntegerRange state_range;
  state_range.from_value = 1;
  state_range.to_value = 4;
  state_range.step = 1;
  state_descriptor.integer_range.push_back(state_range);
  state_ = declare_parameter<int>("state", 1, state_descriptor);

  pregrasp_joint1_ = declare_parameter<double>("pregrasp_joint1", 0.25);
  pregrasp_joint2_ = declare_parameter<double>("pregrasp_joint2", 0.15);
  lift_height_ = declare_parameter<double>("lift_height", 0.03);
  lift_duration_ = declare_parameter<double>("lift_duration", 1.0);
  tool_offset_ = declare_parameter<double>("tool_offset", 0.0595);

  const auto grasp_ff = declare_parameter<std::vector<double>>(
    "grasp_feedforward", std::vector<double>{0.0, 0.0});
  grasp_feedforward_ = {grasp_ff[0], grasp_ff[1]};

  const auto target = declare_parameter<std::vector<double>>(
    "grasp_target", std::vector<double>{0.030752, 0.46, 0.2});
  grasp_target_ = {target[0], target[1], target[2]};

  const auto origin = declare_parameter<std::vector<double>>(
    "base_origin", std::vector<double>{0.020252, 0.0, 0.0203});
  base_origin_ = {origin[0], origin[1], origin[2]};

  const auto limits = declare_parameter<std::vector<double>>(
    "joint_limits", std::vector<double>{0.0, 3.14, -0.36, 3.0, -3.1416, 3.1416});
  joint_limits_ = {limits[0], limits[1], limits[2], limits[3], limits[4], limits[5]};

  KDL::Tree tree;
  kdl_parser::treeFromFile(urdf_file, tree);
  KDL::Chain left_chain;
  KDL::Chain right_chain;
  tree.getChain("link_0", "left_link3", left_chain);
  tree.getChain("link_0", "right_link3", right_chain);
  left_solver_ = std::make_unique<ArmIKSolver>(
    left_chain, joint_limits_[0], joint_limits_[1], joint_limits_[2], joint_limits_[3],
    joint_limits_[4], joint_limits_[5]);
  right_solver_ = std::make_unique<ArmIKSolver>(
    right_chain, joint_limits_[0], joint_limits_[1], joint_limits_[2], joint_limits_[3],
    joint_limits_[4], joint_limits_[5]);

  target_pub_ = create_publisher<robot_interfaces::msg::Robot>(target_topic, 10);
  status_sub_ = create_subscription<robot_interfaces::msg::Robot>(
    "/arm_status", 10,
    [this](const robot_interfaces::msg::Robot::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      joints_state_ = *msg;
    });

  param_cb_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto & param : params) {
        const auto & name = param.get_name();
        if (name == "state") {
          state_ = param.as_int();
        } else if (name == "grasp_target") {
          const auto value = param.as_double_array();
          grasp_target_ = {value[0], value[1], value[2]};
        } else if (name == "pregrasp_joint1") {
          pregrasp_joint1_ = param.as_double();
        } else if (name == "pregrasp_joint2") {
          pregrasp_joint2_ = param.as_double();
        } else if (name == "lift_height") {
          lift_height_ = param.as_double();
        } else if (name == "lift_duration") {
          lift_duration_ = param.as_double();
        } else if (name == "tool_offset") {
          tool_offset_ = param.as_double();
        } else if (name == "grasp_feedforward") {
          const auto value = param.as_double_array();
          grasp_feedforward_ = {value[0], value[1]};
        }
      }
      return result;
    });

  const auto period = std::chrono::duration<double>(1.0 / publish_rate_);
  timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    [this]() { publish_target(); });

  RCLCPP_INFO(
    get_logger(),
    "State machine ready. Set /move_control parameter state to 1/2/3/4; "
    "grasp_target=[%.3f, %.3f, %.3f]",
    grasp_target_[0], grasp_target_[1], grasp_target_[2]);
}

KDL::Vector MoveControl::to_link0(
  const std::array<double, 3> & point, double z_offset) const
{
  return KDL::Vector(
    -(point[0] - base_origin_[0]),
    -(point[1] - base_origin_[1]),
    point[2] + z_offset - base_origin_[2]);
}

void MoveControl::publish_target()
{
  const auto now = std::chrono::steady_clock::now();
  int state;
  double pregrasp_joint1;
  double pregrasp_joint2;
  double lift_height;
  double lift_duration;
  double lift_progress{0.0};
  double tool_offset;
  std::array<double, 3> grasp_target;
  std::array<double, 2> grasp_feedforward;
  robot_interfaces::msg::Robot joints_state;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (state_ != active_state_) {
      if (state_ == 4) {
        lift_start_time_ = now;
      }
      active_state_ = state_;
    }
    state = state_;
    pregrasp_joint1 = pregrasp_joint1_;
    pregrasp_joint2 = pregrasp_joint2_;
    lift_height = lift_height_;
    lift_duration = lift_duration_;
    tool_offset = tool_offset_;
    grasp_target = grasp_target_;
    grasp_feedforward = grasp_feedforward_;
    joints_state = joints_state_;
    if (state == 4) {
      const double elapsed = std::chrono::duration<double>(now - lift_start_time_).count();
      const double time_ratio = std::min(1.0, elapsed / lift_duration);
      lift_progress = time_ratio * time_ratio * (3.0 - 2.0 * time_ratio);
    }
  }

  std::array<double, 2> left_joint12{};
  std::array<double, 2> right_joint12{};
  std::array<double, 2> feedforward{0.0, 0.0};

  switch (state) {
    case 1:
      left_joint12 = {0.0, 0.0};
      right_joint12 = {0.0, 0.0};
      break;
    case 2:
      left_joint12 = {pregrasp_joint1, pregrasp_joint2};
      right_joint12 = {pregrasp_joint1, pregrasp_joint2};
      break;
    case 3: {
      const auto right_target = std::array<double, 3>{
        grasp_target[0], -grasp_target[1], grasp_target[2]
      };
      left_joint12 = left_solver_->solve(to_link0(grasp_target, tool_offset));
      right_joint12 = right_solver_->solve(to_link0(right_target, tool_offset));
      feedforward = grasp_feedforward;
      break;
    }
    case 4: {
      const auto right_target = std::array<double, 3>{
        grasp_target[0], -grasp_target[1], grasp_target[2]
      };
      const double lift_offset = lift_height * lift_progress;
      left_joint12 = left_solver_->solve(to_link0(grasp_target, tool_offset + lift_offset));
      right_joint12 = right_solver_->solve(to_link0(right_target, tool_offset + lift_offset));
      feedforward = grasp_feedforward;
      break;
    }
  }

  auto left_effort = left_solver_->gravity_feedforward(left_joint12);
  auto right_effort = right_solver_->gravity_feedforward(right_joint12);
  for (size_t i = 0; i < feedforward.size(); ++i) {
    left_effort[i] += feedforward[i];
    right_effort[i] += feedforward[i];
  }

  robot_interfaces::msg::Robot msg;
  msg.gimbal.rad = 0.0f;
  msg.gimbal.omega = 0.0f;
  msg.gimbal.torque = 0.0f;

  const auto fill_arm = [&msg, &joints_state](
                          size_t arm, const std::array<double, 2> & joint12,
                          const std::array<double, 2> & effort) {
      auto & joints = msg.arms[arm].joints;
      const auto & measured = joints_state.arms[arm].joints;
      joints[0].rad = static_cast<float>(joint12[0]);
      joints[1].rad = static_cast<float>(joint12[1]);
      joints[2].rad = measured[0].rad - measured[1].rad;
      joints[0].omega = 0.0f;
      joints[1].omega = 0.0f;
      joints[2].omega = 0.0f;
      joints[0].torque = static_cast<float>(effort[0]);
      joints[1].torque = static_cast<float>(effort[1]);
      joints[2].torque = 0.0f;
    };

  fill_arm(0, left_joint12, left_effort);
  fill_arm(1, right_joint12, right_effort);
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
