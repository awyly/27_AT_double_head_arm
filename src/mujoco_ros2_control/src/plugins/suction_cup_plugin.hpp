// Copyright 2026 PAL Robotics S.L.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef MUJOCO_ROS2_CONTROL_PLUGINS__SUCTION_CUP_PLUGIN_HPP_
#define MUJOCO_ROS2_CONTROL_PLUGINS__SUCTION_CUP_PLUGIN_HPP_

#include <atomic>
#include <chrono>
#include <future>
#include <mutex>
#include <queue>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>

#include "mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp"

namespace mujoco_ros2_control_plugins
{

/**
 * @brief Attaches one configured free body to a suction-cup geom while they are in contact.
 *
 * The boolean `mujoco_plugins.<instance>.attached` parameter enables or disables attachment.
 * Parameter updates are applied on the physics thread and rejected when no object is in contact.
 */
class SuctionCupPlugin : public MuJoCoROS2ControlPluginBase, public MuJoCoModelAccessPlugin
{
public:
  bool init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* data) override;
  void pre_step_with_model(mjModel* model, mjData* data) override;
  void on_reset(mjData* data) override;
  void cleanup() override;

private:
  struct TargetObject
  {
    int body_id{ -1 };
    int collision_geom_id{ -1 };
    int equality_id{ -1 };
    std::string name;
  };

  struct CommandResult
  {
    bool success{ false };
    std::string message;
  };

  struct PendingCommand
  {
    bool attach{ false };
    std::atomic_bool canceled{ false };
    std::promise<CommandResult> result;
  };

  rcl_interfaces::msg::SetParametersResult on_parameters_set(const std::vector<rclcpp::Parameter>& parameters);
  CommandResult execute_parameter_command(bool attach);
  CommandResult attach_to_contact(mjModel* model, mjData* data);
  CommandResult release(mjModel* model, mjData* data);
  void restore_cup_contact(mjModel* model);
  int contacted_object(const mjData* data) const;
  void set_relative_pose(mjModel* model, const mjData* data, int equality_id) const;

  rclcpp::Node::SharedPtr node_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_;
  std::string attached_parameter_name_;
  std::atomic_bool suppress_attached_callback_{ false };
  int cup_geom_id_{ -1 };
  int attached_equality_id_{ -1 };
  int original_contype_{ 0 };
  int original_conaffinity_{ 0 };
  bool cup_contact_disabled_{ false };
  std::atomic_bool restore_contact_pending_{ false };
  std::vector<TargetObject> target_objects_;

  std::mutex pending_mutex_;
  std::queue<std::shared_ptr<PendingCommand>> pending_commands_;
  std::atomic_bool has_pending_commands_{ false };
};

}  // namespace mujoco_ros2_control_plugins

#endif  // MUJOCO_ROS2_CONTROL_PLUGINS__SUCTION_CUP_PLUGIN_HPP_
