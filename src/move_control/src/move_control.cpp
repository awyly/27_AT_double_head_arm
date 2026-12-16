#include "move_control/move_control.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <kdl_parser/kdl_parser.hpp>
#include <rcl_interfaces/msg/integer_range.hpp>

#include "move_control/states/grasp.hpp"
#include "move_control/states/initial.hpp"
#include "move_control/states/lift.hpp"
#include "move_control/states/place.hpp"
#include "move_control/states/pregrasp.hpp"

namespace move_control
{

MoveControlContext::ArmSolver::ArmSolver(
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
  seed_(0) = 2.0;
  seed_(1) = 1.4;
  seed_(2) = 0.6;
}

std::array<double, 2> MoveControlContext::ArmSolver::solve(const KDL::Vector & target)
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

KDL::Vector MoveControlContext::ArmSolver::forward(double joint1, double joint2, double joint3)
{
  KDL::JntArray q(chain_.getNrOfJoints());
  KDL::Frame current;
  q(0) = joint1;
  q(1) = joint2;
  q(2) = joint3;
  fk_.JntToCart(q, current);
  return current.p;
}

std::array<double, 2> MoveControlContext::ArmSolver::gravity_feedforward(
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

MoveControlContext::MoveControlContext(rclcpp::Node & node)
: node_(node)
{
  const auto urdf_file = node_.declare_parameter<std::string>(
    "robot_description_file",
    "/home/yzy/PROJECT/27_AT_double_head_arm/install/double_head_arm/share/double_head_arm/model/double_head_arm.urdf");
  const auto target_topic = node_.declare_parameter<std::string>("target_topic", "/arm_target");
  const auto grasp_target_topic = node_.declare_parameter<std::string>(
    "grasp_target_topic", "/grasp_target");
  gimbal_limit_ = node_.declare_parameter<double>("gimbal_limit", 1.57);

  parameters_.pregrasp_height = node_.declare_parameter<double>("pregrasp_height", 0.03);
  parameters_.lift_height = node_.declare_parameter<double>("lift_height", 0.03);
  parameters_.move_duration = node_.declare_parameter<double>("move_duration", 2.0);
  parameters_.lift_duration = node_.declare_parameter<double>("lift_duration", 1.0);
  parameters_.tool_offset = node_.declare_parameter<double>("tool_offset", 0.0595);
  parameters_.gimbal_assist_left =
    node_.declare_parameter<double>("gimbal_assist_left", 0.0);
  parameters_.gimbal_assist_right =
    node_.declare_parameter<double>("gimbal_assist_right", 0.0);
  parameters_.pregrasp_joints[0] =
    node_.declare_parameter<double>("pregrasp_joint1", 1.3);
  parameters_.pregrasp_joints[1] =
    node_.declare_parameter<double>("pregrasp_joint2", 1.2);

  const auto grasp_target = node_.declare_parameter<std::vector<double>>(
    "grasp_target", std::vector<double>{-0.46, -0.7, 0.2});
  parameters_.grasp_target = {grasp_target[0], grasp_target[1], grasp_target[2]};

  const auto place_target = node_.declare_parameter<std::vector<double>>(
    "place_target", std::vector<double>{0.030752, 0.25, 0.2});
  parameters_.place_target = {place_target[0], place_target[1], place_target[2]};

  const auto grasp_feedforward = node_.declare_parameter<std::vector<double>>(
    "grasp_feedforward", std::vector<double>{0.0, 0.0});
  parameters_.grasp_feedforward = {grasp_feedforward[0], grasp_feedforward[1]};

  const auto origin = node_.declare_parameter<std::vector<double>>(
    "base_origin", std::vector<double>{0.0, -0.69997825, 0.0203});
  base_origin_ = {origin[0], origin[1], origin[2]};

  const auto limits = node_.declare_parameter<std::vector<double>>(
    "joint_limits", std::vector<double>{0.0, 3.14, -0.36, 3.0, -3.1416, 3.1416});
  joint_limits_ = {limits[0], limits[1], limits[2], limits[3], limits[4], limits[5]};

  KDL::Tree tree;
  kdl_parser::treeFromFile(urdf_file, tree);
  KDL::Chain left_chain;
  KDL::Chain right_chain;
  tree.getChain("link_0", "left_link3", left_chain);
  tree.getChain("link_0", "right_link3", right_chain);
  left_solver_ = std::make_unique<ArmSolver>(
    left_chain, joint_limits_[0], joint_limits_[1], joint_limits_[2], joint_limits_[3],
    joint_limits_[4], joint_limits_[5]);
  right_solver_ = std::make_unique<ArmSolver>(
    right_chain, joint_limits_[0], joint_limits_[1], joint_limits_[2], joint_limits_[3],
    joint_limits_[4], joint_limits_[5]);

  target_pub_ = node_.create_publisher<robot_interfaces::msg::Robot>(target_topic, 10);
  suction_parameter_client_ =
    node_.create_client<rcl_interfaces::srv::SetParameters>(
    "/mujoco_ros2_control_node/set_parameters");
  status_sub_ = node_.create_subscription<robot_interfaces::msg::Robot>(
    "/arm_status", 10,
    [this](const robot_interfaces::msg::Robot::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      joints_state_ = *msg;
    });
  grasp_target_sub_ = node_.create_subscription<geometry_msgs::msg::Point>(
    grasp_target_topic, 10,
    [this](const geometry_msgs::msg::Point::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex_);
      received_target_ = {msg->x, msg->y, msg->z};
      received_target_valid_ = true;
      RCLCPP_INFO(
        node_.get_logger(), "Received grasp target: (%.3f, %.3f, %.3f)",
        msg->x, msg->y, msg->z);
    });
  param_cb_ = node_.add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto & param : params) {
        const auto & name = param.get_name();
        if (name == "pregrasp_height") {
          parameters_.pregrasp_height = param.as_double();
        } else if (name == "lift_height") {
          parameters_.lift_height = param.as_double();
        } else if (name == "move_duration") {
          parameters_.move_duration = param.as_double();
        } else if (name == "lift_duration") {
          parameters_.lift_duration = param.as_double();
        } else if (name == "tool_offset") {
          parameters_.tool_offset = param.as_double();
        } else if (name == "gimbal_assist_left") {
          parameters_.gimbal_assist_left = param.as_double();
        } else if (name == "gimbal_assist_right") {
          parameters_.gimbal_assist_right = param.as_double();
        } else if (name == "pregrasp_joint1") {
          const double value = param.as_double();
          if (value < 0.0 || value > 1.3) {
            result.successful = false;
            result.reason = "pregrasp_joint1 must be within 0..1.3 radians";
            continue;
          }
          parameters_.pregrasp_joints[0] = value;
        } else if (name == "pregrasp_joint2") {
          parameters_.pregrasp_joints[1] = param.as_double();
        } else if (name == "grasp_target") {
          const auto value = param.as_double_array();
          parameters_.grasp_target = {value[0], value[1], value[2]};
          received_target_ = parameters_.grasp_target;
          received_target_valid_ = true;
        } else if (name == "place_target") {
          const auto value = param.as_double_array();
          parameters_.place_target = {value[0], value[1], value[2]};
        } else if (name == "grasp_feedforward") {
          const auto value = param.as_double_array();
          parameters_.grasp_feedforward = {value[0], value[1]};
        }
      }
      return result;
    });
}

MoveControlContext::Parameters MoveControlContext::parameters() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return parameters_;
}

robot_interfaces::msg::Robot MoveControlContext::joints_state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return joints_state_;
}

rclcpp::Logger MoveControlContext::logger() const
{
  return node_.get_logger();
}

KDL::Vector MoveControlContext::to_link0(
  const std::array<double, 3> & point, double z_offset) const
{
  return to_link0(point, z_offset, 0.0);
}

KDL::Vector MoveControlContext::to_link0(
  const std::array<double, 3> & point, double z_offset, double gimbal) const
{
  const double dx = point[0] - base_origin_[0];
  const double dy = point[1] - base_origin_[1];
  const double sin_g = std::sin(gimbal);
  const double cos_g = std::cos(gimbal);
  return KDL::Vector(
    dx * sin_g - dy * cos_g,
    dx * cos_g + dy * sin_g,
    point[2] + z_offset - base_origin_[2]);
}

std::array<double, 3> MoveControlContext::mirror(const std::array<double, 3> & point) const
{
  return {
    2.0 * base_origin_[0] - point[0],
    2.0 * base_origin_[1] - point[1],
    point[2]
  };
}

std::array<double, 2> MoveControlContext::gimbal_angles_for(
  const std::array<double, 3> & point) const
{
  const auto left = to_link0(point, 0.0);
  const auto right = to_link0(mirror(point), 0.0);
  const double left_angle = std::atan2(left.x(), -left.y());
  const double right_angle = std::atan2(-right.x(), right.y());
  const double limit = std::abs(gimbal_limit_);
  const auto params = parameters();
  return {
    std::clamp(left_angle + params.gimbal_assist_left, -limit, limit),
    std::clamp(right_angle + params.gimbal_assist_right, -limit, limit)
  };
}

void MoveControlContext::latch_grasp_target()
{
  std::lock_guard<std::mutex> lock(mutex_);
  latched_target_ = received_target_valid_ ? received_target_ : parameters_.grasp_target;
}

std::array<double, 3> MoveControlContext::grasp_target() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return latched_target_;
}

KDL::Vector MoveControlContext::interpolate(
  const KDL::Vector & start, const KDL::Vector & target, double elapsed, double duration) const
{
  const double time_ratio = std::clamp(elapsed / duration, 0.0, 1.0);
  const double progress = time_ratio * time_ratio * (3.0 - 2.0 * time_ratio);
  return start * (1.0 - progress) + target * progress;
}

void MoveControlContext::capture_start()
{
  const auto state = joints_state();
  const auto & left = state.arms[0].joints;
  const auto & right = state.arms[1].joints;
  left_start_ = left_solver_->forward(left[0].rad, left[1].rad, left[2].rad);
  right_start_ = right_solver_->forward(right[0].rad, right[1].rad, right[2].rad);
  left_joint_start_ = {left[0].rad, left[1].rad};
  right_joint_start_ = {right[0].rad, right[1].rad};
}

void MoveControlContext::set_joint_targets(
  const std::array<double, 2> & left, const std::array<double, 2> & right)
{
  left_joint12_ = left;
  right_joint12_ = right;
}

void MoveControlContext::set_cartesian_targets(
  const KDL::Vector & left, const KDL::Vector & right)
{
  left_joint12_ = left_solver_->solve(left);
  right_joint12_ = right_solver_->solve(right);
}

void MoveControlContext::move_to(
  const KDL::Vector & left, const KDL::Vector & right, double elapsed, double duration)
{
  set_cartesian_targets(
    interpolate(left_start_, left, elapsed, duration),
    interpolate(right_start_, right, elapsed, duration));
}

void MoveControlContext::move_joints_to(
  const std::array<double, 2> & left, const std::array<double, 2> & right,
  double elapsed, double duration)
{
  const double time_ratio = std::clamp(elapsed / duration, 0.0, 1.0);
  const double progress = time_ratio * time_ratio * (3.0 - 2.0 * time_ratio);
  std::array<double, 2> left_target;
  std::array<double, 2> right_target;
  for (size_t i = 0; i < left_target.size(); ++i) {
    left_target[i] = left_joint_start_[i] * (1.0 - progress) + left[i] * progress;
    right_target[i] = right_joint_start_[i] * (1.0 - progress) + right[i] * progress;
  }
  set_joint_targets(left_target, right_target);
}

void MoveControlContext::set_additional_effort(const std::array<double, 2> & effort)
{
  additional_effort_ = effort;
}

bool MoveControlContext::target_reached(double tolerance) const
{
  const auto state = joints_state();
  const auto & left = state.arms[0].joints;
  const auto & right = state.arms[1].joints;
  const double left_error = std::hypot(
    left_joint12_[0] - left[0].rad, left_joint12_[1] - left[1].rad);
  const double right_error = std::hypot(
    right_joint12_[0] - right[0].rad, right_joint12_[1] - right[1].rad);
  return left_error <= tolerance && right_error <= tolerance;
}

void MoveControlContext::set_gimbal_target(double rad)
{
  std::lock_guard<std::mutex> lock(mutex_);
  gimbal_target_ = std::clamp(rad, -std::abs(gimbal_limit_), std::abs(gimbal_limit_));
}

double MoveControlContext::gimbal_target() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return gimbal_target_;
}

double MoveControlContext::gimbal_state() const
{
  return static_cast<double>(joints_state().gimbal.rad);
}

bool MoveControlContext::gimbal_reached(double tolerance) const
{
  return std::abs(gimbal_target() - gimbal_state()) <= tolerance;
}

std::array<double, 2> MoveControlContext::solve_arm(
  ArmSide side, const KDL::Vector & target)
{
  return side == ArmSide::Left ? left_solver_->solve(target) : right_solver_->solve(target);
}

void MoveControlContext::set_arm_joint_targets(
  ArmSide side, const std::array<double, 2> & joints)
{
  if (side == ArmSide::Left) {
    left_joint12_ = joints;
  } else {
    right_joint12_ = joints;
  }
}

std::array<double, 2> MoveControlContext::arm_joint_start(ArmSide side) const
{
  return side == ArmSide::Left ? left_joint_start_ : right_joint_start_;
}

bool MoveControlContext::arm_reached(ArmSide side, double tolerance) const
{
  const auto state = joints_state();
  const auto & measured = state.arms[side == ArmSide::Left ? 0 : 1].joints;
  const auto & target = side == ArmSide::Left ? left_joint12_ : right_joint12_;
  return std::hypot(target[0] - measured[0].rad, target[1] - measured[1].rad) <= tolerance;
}

void MoveControlContext::publish_target()
{
  auto left_effort = left_solver_->gravity_feedforward(left_joint12_);
  auto right_effort = right_solver_->gravity_feedforward(right_joint12_);
  for (size_t i = 0; i < additional_effort_.size(); ++i) {
    left_effort[i] += additional_effort_[i];
    right_effort[i] += additional_effort_[i];
  }

  const auto state = joints_state();
  robot_interfaces::msg::Robot msg;
  msg.gimbal.rad = static_cast<float>(gimbal_target());
  msg.gimbal.omega = 0.0f;
  msg.gimbal.torque = 0.0f;

  const auto fill_arm = [&msg, &state](
                          size_t arm, const std::array<double, 2> & joint12,
                          const std::array<double, 2> & effort) {
      auto & joints = msg.arms[arm].joints;
      const auto & measured = state.arms[arm].joints;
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

  fill_arm(0, left_joint12_, left_effort);
  fill_arm(1, right_joint12_, right_effort);
  target_pub_->publish(msg);
}

bool MoveControlContext::suction_attached(ArmSide side) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return suction_attached_[side == ArmSide::Left ? 0 : 1];
}

void MoveControlContext::set_suction_attached(bool attached)
{
  set_suction_attached(attached, ArmSide::Left);
  set_suction_attached(attached, ArmSide::Right);
}

void MoveControlContext::set_suction_attached(bool attached, ArmSide side)
{
  const auto logger = node_.get_logger();
  const size_t side_index = side == ArmSide::Left ? 0 : 1;
  if (!suction_parameter_client_->service_is_ready()) {
    RCLCPP_ERROR(
      logger, "MuJoCo parameter service is unavailable; cannot set suction to %s.",
      attached ? "attached" : "released");
    std::lock_guard<std::mutex> lock(mutex_);
    suction_attached_[side_index] = false;
    return;
  }

  const std::string side_name = side == ArmSide::Left ? "left" : "right";
  const std::string parameter_name = "mujoco_plugins." + side_name + "_suction.attached";
  auto request = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  request->parameters.push_back(rclcpp::Parameter(parameter_name, attached).to_parameter_msg());
  suction_parameter_client_->async_send_request(
    request,
    [this, logger, parameter_name, attached, side_index](
      rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedFuture future) {
      bool successful = false;
      try {
        const auto response = future.get();
        successful = response->results.size() == 1 && response->results.front().successful;
        if (!successful) {
          const std::string reason = response->results.empty() ?
          "MuJoCo returned no parameter result." : response->results.front().reason;
          RCLCPP_ERROR(
            logger, "Failed to set '%s' to %s: %s", parameter_name.c_str(),
            attached ? "true" : "false", reason.c_str());
        } else {
          RCLCPP_INFO(
            logger, "Set '%s' to %s: %s", parameter_name.c_str(),
            attached ? "true" : "false", response->results.front().reason.c_str());
        }
      } catch (const std::exception & exception) {
        RCLCPP_ERROR(
          logger, "Parameter request for '%s' failed: %s",
          parameter_name.c_str(), exception.what());
      }
      std::lock_guard<std::mutex> lock(mutex_);
      suction_attached_[side_index] = successful && attached;
    });
}

MoveControl::MoveControl(const rclcpp::NodeOptions & options)
: Node("move_control", options), context_(*this), fsm_(&context_, "initial")
{
  const double publish_rate = declare_parameter<double>("publish_rate", 100.0);

  rcl_interfaces::msg::ParameterDescriptor state_descriptor;
  rcl_interfaces::msg::IntegerRange state_range;
  state_range.from_value = 1;
  state_range.to_value = 5;
  state_range.step = 1;
  state_descriptor.integer_range.push_back(state_range);
  declare_parameter<int>("state", 1, state_descriptor);

  state_pub_ = create_publisher<std_msgs::msg::String>("state", 10);
  register_states();
  fsm_.run();
  publish_state(fsm_.current_state());

  param_cb_ = add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto & param : params) {
        if (param.get_name() == "state") {
          requested_state_ = param.as_int();
        }
      }
      return result;
    });

  const auto period = std::chrono::duration<double>(1.0 / publish_rate);
  timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    [this]() { update(); });
}

void MoveControl::register_states()
{
  fsm_.register_state(std::make_unique<InitialState>());
  fsm_.register_state(std::make_unique<PreGraspState>());
  fsm_.register_state(std::make_unique<GraspState>());
  fsm_.register_state(std::make_unique<LiftState>());
  fsm_.register_state(std::make_unique<PlaceState>());
}

std::string MoveControl::state_name(int state)
{
  switch (state) {
    case 1: return "initial";
    case 2: return "pregrasp";
    case 3: return "grasp";
    case 4: return "lift";
    case 5: return "place";
    default: return "";
  }
}

void MoveControl::publish_state(const std::string & state_name)
{
  std_msgs::msg::String msg;
  msg.data = state_name;
  state_pub_->publish(msg);
  RCLCPP_INFO(get_logger(), "Current state: %s", state_name.c_str());
}

void MoveControl::update()
{
  int requested_state;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    requested_state = requested_state_;
    requested_state_ = 0;
  }

  if (requested_state != 0 && fsm_.switch_state(state_name(requested_state))) {
    publish_state(fsm_.current_state());
  }

  fsm_.run();
  context_.publish_target();
}

}  // namespace move_control
