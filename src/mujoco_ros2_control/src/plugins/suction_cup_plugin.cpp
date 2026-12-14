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

#include "suction_cup_plugin.hpp"

#include <algorithm>
#include <chrono>
#include <string>
#include <unordered_set>
#include <utility>

#include <pluginlib/class_list_macros.hpp>

namespace mujoco_ros2_control_plugins
{

bool SuctionCupPlugin::init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* /*data*/)
{
  if (!model)
  {
    RCLCPP_ERROR(node->get_logger(), "SuctionCupPlugin received a null MuJoCo model.");
    return false;
  }

  node_ = std::move(node);
  const std::string param_prefix = "mujoco_plugins." + node_->get_sub_namespace() + ".";
  const std::string cup_geom_param = param_prefix + "cup_geom_name";
  const std::string object_bodies_param = param_prefix + "object_body_names";
  attached_parameter_name_ = param_prefix + "attached";

  if (!node_->has_parameter(cup_geom_param))
  {
    node_->declare_parameter(cup_geom_param, std::string{});
  }
  if (!node_->has_parameter(object_bodies_param))
  {
    node_->declare_parameter(object_bodies_param, std::vector<std::string>{});
  }
  if (!node_->has_parameter(attached_parameter_name_))
  {
    node_->declare_parameter(attached_parameter_name_, false);
  }

  const std::string cup_geom_name = node_->get_parameter(cup_geom_param).as_string();
  const auto object_body_names = node_->get_parameter(object_bodies_param).as_string_array();
  if (cup_geom_name.empty() || object_body_names.empty())
  {
    RCLCPP_ERROR(node_->get_logger(), "Suction cup geom and target object body names must be configured.");
    return false;
  }
  if (node_->get_parameter(attached_parameter_name_).as_bool())
  {
    RCLCPP_ERROR(node_->get_logger(), "Suction parameter '%s' must start false.", attached_parameter_name_.c_str());
    return false;
  }

  cup_geom_id_ = mj_name2id(model, mjOBJ_GEOM, cup_geom_name.c_str());
  if (cup_geom_id_ < 0)
  {
    RCLCPP_ERROR(node_->get_logger(), "Suction cup geom '%s' was not found in the MuJoCo model.",
                 cup_geom_name.c_str());
    return false;
  }
  original_contype_ = model->geom_contype[cup_geom_id_];
  original_conaffinity_ = model->geom_conaffinity[cup_geom_id_];

  const std::string plugin_name = node_->get_sub_namespace();
  std::unordered_set<std::string> unique_names;
  for (const auto& object_name : object_body_names)
  {
    if (!unique_names.insert(object_name).second)
    {
      RCLCPP_ERROR(node_->get_logger(), "Target body '%s' is configured more than once.", object_name.c_str());
      return false;
    }

    const int body_id = mj_name2id(model, mjOBJ_BODY, object_name.c_str());
    const std::string collision_name = object_name + "_collision";
    const int collision_geom_id = mj_name2id(model, mjOBJ_GEOM, collision_name.c_str());
    const std::string equality_name = plugin_name + "_" + object_name + "_weld";
    const int equality_id = mj_name2id(model, mjOBJ_EQUALITY, equality_name.c_str());

    if (body_id < 0 || collision_geom_id < 0 || equality_id < 0)
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "Missing target body, collision geom, or reserved weld for '%s' (expected equality '%s').",
                   object_name.c_str(), equality_name.c_str());
      return false;
    }
    bool has_free_joint = false;
    for (int joint = model->body_jntadr[body_id];
         joint < model->body_jntadr[body_id] + model->body_jntnum[body_id]; ++joint)
    {
      has_free_joint = has_free_joint || model->jnt_type[joint] == mjJNT_FREE;
    }

    int cup_body_ancestor = model->geom_bodyid[cup_geom_id_];
    while (cup_body_ancestor != 0 && cup_body_ancestor != model->eq_obj1id[equality_id])
    {
      cup_body_ancestor = model->body_parentid[cup_body_ancestor];
    }
    if (model->geom_bodyid[collision_geom_id] != body_id || !has_free_joint ||
        model->eq_type[equality_id] != mjEQ_WELD || cup_body_ancestor != model->eq_obj1id[equality_id] ||
        model->eq_obj2id[equality_id] != body_id || model->eq_active0[equality_id])
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "Target '%s' must be a free body with a matching collision geom and inactive weld.",
                   object_name.c_str());
      return false;
    }

    target_objects_.push_back({ body_id, collision_geom_id, equality_id, object_name });
  }

  parameter_callback_ = node_->add_on_set_parameters_callback(
      std::bind(&SuctionCupPlugin::on_parameters_set, this, std::placeholders::_1));
  RCLCPP_INFO(node_->get_logger(), "Suction control parameter: '%s'.", attached_parameter_name_.c_str());
  return true;
}

void SuctionCupPlugin::pre_step_with_model(mjModel* model, mjData* data)
{
  if (restore_contact_pending_.exchange(false))
  {
    restore_cup_contact(model);
  }

  if (!has_pending_commands_.load(std::memory_order_acquire))
  {
    return;
  }

  std::queue<std::shared_ptr<PendingCommand>> commands;
  if (!pending_mutex_.try_lock())
  {
    return;
  }
  commands.swap(pending_commands_);
  has_pending_commands_.store(!pending_commands_.empty(), std::memory_order_release);
  pending_mutex_.unlock();

  while (!commands.empty())
  {
    const auto command = std::move(commands.front());
    commands.pop();
    if (command->canceled.load(std::memory_order_acquire))
    {
      continue;
    }

    const CommandResult result = command->attach ? attach_to_contact(model, data) : release(model, data);
    command->result.set_value(result);
  }
}

void SuctionCupPlugin::on_reset(mjData* /*data*/)
{
  attached_equality_id_ = -1;
  restore_contact_pending_ = true;
  if (node_ && node_->get_parameter(attached_parameter_name_).as_bool())
  {
    suppress_attached_callback_.store(true, std::memory_order_release);
    const auto result = node_->set_parameter(rclcpp::Parameter(attached_parameter_name_, false));
    suppress_attached_callback_.store(false, std::memory_order_release);
    if (!result.successful)
    {
      RCLCPP_ERROR(node_->get_logger(), "Failed to reset suction parameter '%s': %s",
                   attached_parameter_name_.c_str(), result.reason.c_str());
    }
  }
}

void SuctionCupPlugin::cleanup()
{
  parameter_callback_.reset();
  node_.reset();
}

rcl_interfaces::msg::SetParametersResult
SuctionCupPlugin::on_parameters_set(const std::vector<rclcpp::Parameter>& parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto& parameter : parameters)
  {
    if (parameter.get_name() != attached_parameter_name_)
    {
      continue;
    }
    if (suppress_attached_callback_.load(std::memory_order_acquire))
    {
      return result;
    }
    if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_BOOL)
    {
      result.successful = false;
      result.reason = "Suction attached parameter must be boolean.";
      return result;
    }

    const auto command_result = execute_parameter_command(parameter.as_bool());
    result.successful = command_result.success;
    result.reason = command_result.message;
    return result;
  }

  return result;
}

SuctionCupPlugin::CommandResult SuctionCupPlugin::execute_parameter_command(bool attach)
{
  auto command = std::make_shared<PendingCommand>();
  command->attach = attach;
  auto result_future = command->result.get_future();
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending_commands_.push(command);
    has_pending_commands_.store(true, std::memory_order_release);
  }

  if (result_future.wait_for(std::chrono::seconds(2)) != std::future_status::ready)
  {
    command->canceled.store(true, std::memory_order_release);
    return { false, "No simulation step processed the suction parameter before timeout." };
  }

  return result_future.get();
}

SuctionCupPlugin::CommandResult SuctionCupPlugin::attach_to_contact(mjModel* model, mjData* data)
{
  if (attached_equality_id_ >= 0)
  {
    return { true, "Already attached." };
  }

  const int object_index = contacted_object(data);
  if (object_index < 0)
  {
    return { false, "Suction cup is not in contact with a configured object." };
  }

  const auto& object = target_objects_[static_cast<size_t>(object_index)];
  set_relative_pose(model, data, object.equality_id);
  data->eq_active[object.equality_id] = 1;
  attached_equality_id_ = object.equality_id;

  // While welded, the cup/box contact constraint would fight the weld and make the
  // carried box oscillate. Disable the cup's contacts until the weld is released.
  if (!cup_contact_disabled_)
  {
    model->geom_contype[cup_geom_id_] = 0;
    model->geom_conaffinity[cup_geom_id_] = 0;
    cup_contact_disabled_ = true;
  }
  return { true, "Attached to " + object.name + "." };
}

void SuctionCupPlugin::restore_cup_contact(mjModel* model)
{
  if (!cup_contact_disabled_ || cup_geom_id_ < 0)
  {
    return;
  }
  model->geom_contype[cup_geom_id_] = original_contype_;
  model->geom_conaffinity[cup_geom_id_] = original_conaffinity_;
  cup_contact_disabled_ = false;
}

SuctionCupPlugin::CommandResult SuctionCupPlugin::release(mjModel* model, mjData* data)
{
  if (attached_equality_id_ < 0)
  {
    restore_cup_contact(model);
    return { true, "Suction cup is already released." };
  }

  data->eq_active[attached_equality_id_] = 0;
  attached_equality_id_ = -1;
  restore_cup_contact(model);
  return { true, "Released." };
}

int SuctionCupPlugin::contacted_object(const mjData* data) const
{
  for (int contact_index = 0; contact_index < data->ncon; ++contact_index)
  {
    const auto& contact = data->contact[contact_index];
    for (size_t object_index = 0; object_index < target_objects_.size(); ++object_index)
    {
      const int object_geom = target_objects_[object_index].collision_geom_id;
      if ((contact.geom[0] == cup_geom_id_ && contact.geom[1] == object_geom) ||
          (contact.geom[1] == cup_geom_id_ && contact.geom[0] == object_geom))
      {
        return static_cast<int>(object_index);
      }
    }
  }
  return -1;
}

void SuctionCupPlugin::set_relative_pose(mjModel* model, const mjData* data, int equality_id) const
{
  const int body1_id = model->eq_obj1id[equality_id];
  const int body2_id = model->eq_obj2id[equality_id];
  const mjtNum* body1_pos = data->xpos + body1_id * 3;
  const mjtNum* body2_pos = data->xpos + body2_id * 3;
  const mjtNum* body1_mat = data->xmat + body1_id * 9;
  const mjtNum* body2_mat = data->xmat + body2_id * 9;
  const mjtNum delta[3] = { body2_pos[0] - body1_pos[0], body2_pos[1] - body1_pos[1],
                            body2_pos[2] - body1_pos[2] };
  mjtNum relative_quat1[4];
  mjtNum relative_quat2[4];
  mjtNum inverse_body1_quat[4];
  mjtNum relative_quat[4];
  mju_mat2Quat(relative_quat1, body1_mat);
  mju_mat2Quat(relative_quat2, body2_mat);
  mju_negQuat(inverse_body1_quat, relative_quat1);
  mju_mulQuat(relative_quat, inverse_body1_quat, relative_quat2);

  mjtNum* equality_data = model->eq_data + equality_id * mjNEQDATA;
  equality_data[3] = body1_mat[0] * delta[0] + body1_mat[3] * delta[1] + body1_mat[6] * delta[2];
  equality_data[4] = body1_mat[1] * delta[0] + body1_mat[4] * delta[1] + body1_mat[7] * delta[2];
  equality_data[5] = body1_mat[2] * delta[0] + body1_mat[5] * delta[1] + body1_mat[8] * delta[2];
  std::copy(relative_quat, relative_quat + 4, equality_data + 6);
}

PLUGINLIB_EXPORT_CLASS(mujoco_ros2_control_plugins::SuctionCupPlugin,
                       mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)

}  // namespace mujoco_ros2_control_plugins
