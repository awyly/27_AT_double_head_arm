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

#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <future>
#include <memory>
#include <thread>
#include <vector>

#include <mujoco/mujoco.h>
#include <pluginlib/class_loader.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/rclcpp.hpp>

#include "suction_cup_plugin.hpp"

namespace
{

constexpr const char* kTestModel = R"(
<mujoco model="suction_plugin_test">
  <option gravity="0 0 0" timestep="0.002"/>
  <worldbody>
    <body name="cup" pos="0 0 0">
      <freejoint name="cup_joint"/>
      <geom name="cup_collision" type="sphere" size="0.05" mass="1"/>
    </body>
    <body name="object" pos="1 0 0">
      <freejoint name="object_joint"/>
      <geom name="object_collision" type="sphere" size="0.05" mass="1"/>
    </body>
  </worldbody>
  <equality>
    <weld name="left_suction_object_weld" body1="cup" body2="object" active="false"/>
  </equality>
</mujoco>
)";

class SuctionCupPluginTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok())
    {
      rclcpp::init(0, nullptr);
      initialized_rclcpp_ = true;
    }

    model_path_ = std::filesystem::temp_directory_path() / "suction_cup_plugin_test.xml";
    std::ofstream model_file(model_path_);
    model_file << kTestModel;
    model_file.close();

    char error[1024]{};
    model_ = mj_loadXML(model_path_.c_str(), nullptr, error, sizeof(error));
    ASSERT_NE(model_, nullptr) << error;
    data_ = mj_makeData(model_);
    ASSERT_NE(data_, nullptr);
    mj_forward(model_, data_);

    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    options.parameter_overrides({
      rclcpp::Parameter("mujoco_plugins.left_suction.cup_geom_name", "cup_collision"),
      rclcpp::Parameter("mujoco_plugins.left_suction.object_body_names", std::vector<std::string>{ "object" }),
      rclcpp::Parameter("mujoco_plugins.left_suction.attached", false),
    });
    node_ = std::make_shared<rclcpp::Node>("suction_plugin_test", options);
    plugin_node_ = node_->create_sub_node("left_suction");

    ASSERT_TRUE(plugin_.init(plugin_node_, model_, data_));

    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    executor_thread_ = std::thread([this]() { executor_->spin(); });
    client_ = node_->create_client<rcl_interfaces::srv::SetParameters>(
      std::string(node_->get_fully_qualified_name()) + "/set_parameters");
    ASSERT_TRUE(client_->wait_for_service(std::chrono::seconds(2)));
  }

  void TearDown() override
  {
    plugin_.cleanup();
    if (executor_)
    {
      executor_->cancel();
    }
    if (executor_thread_.joinable())
    {
      executor_thread_.join();
    }
    if (executor_ && node_)
    {
      executor_->remove_node(node_);
    }
    if (data_)
    {
      mj_deleteData(data_);
    }
    if (model_)
    {
      mj_deleteModel(model_);
    }
    std::filesystem::remove(model_path_);
    if (initialized_rclcpp_)
    {
      rclcpp::shutdown();
    }
  }

  rcl_interfaces::msg::SetParametersResult set_attached(bool attached)
  {
    auto request = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
    request->parameters.push_back(
      rclcpp::Parameter("mujoco_plugins.left_suction.attached", attached).to_parameter_msg());
    auto future = client_->async_send_request(request);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (future.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready &&
           std::chrono::steady_clock::now() < deadline)
    {
      plugin_.pre_step_with_model(model_, data_);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (future.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready)
    {
      rcl_interfaces::msg::SetParametersResult timeout_result;
      timeout_result.successful = false;
      timeout_result.reason = "Timed out waiting for the parameter service.";
      return timeout_result;
    }
    const auto response = future.get();
    if (response->results.empty())
    {
      rcl_interfaces::msg::SetParametersResult empty_result;
      empty_result.successful = false;
      empty_result.reason = "Parameter service returned no result.";
      return empty_result;
    }
    return response->results.front();
  }

  int equality_id() const
  {
    return mj_name2id(model_, mjOBJ_EQUALITY, "left_suction_object_weld");
  }

  std::filesystem::path model_path_;
  mjModel* model_{ nullptr };
  mjData* data_{ nullptr };
  bool initialized_rclcpp_{ false };
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Node::SharedPtr plugin_node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread executor_thread_;
  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr client_;
  mujoco_ros2_control_plugins::SuctionCupPlugin plugin_;
};

TEST_F(SuctionCupPluginTest, RequiresContactAndPreservesPoseUntilRelease)
{
  auto response = set_attached(true);
  EXPECT_FALSE(response.successful);
  EXPECT_FALSE(node_->get_parameter("mujoco_plugins.left_suction.attached").as_bool());
  EXPECT_EQ(data_->eq_active[equality_id()], 0);

  const int object_joint_id = mj_name2id(model_, mjOBJ_JOINT, "object_joint");
  ASSERT_GE(object_joint_id, 0);
  const int object_qpos = model_->jnt_qposadr[object_joint_id];
  data_->qpos[object_qpos] = 0.099;
  mj_forward(model_, data_);
  ASSERT_GT(data_->ncon, 0);

  const int cup_body = mj_name2id(model_, mjOBJ_BODY, "cup");
  const int object_body = mj_name2id(model_, mjOBJ_BODY, "object");
  const mjtNum initial_relative_x = data_->xpos[object_body * 3] - data_->xpos[cup_body * 3];
  const mjtNum initial_relative_y = data_->xpos[object_body * 3 + 1] - data_->xpos[cup_body * 3 + 1];
  const mjtNum initial_relative_z = data_->xpos[object_body * 3 + 2] - data_->xpos[cup_body * 3 + 2];

  response = set_attached(true);
  ASSERT_TRUE(response.successful) << response.reason;
  const int equality_data = equality_id() * mjNEQDATA;
  EXPECT_NEAR(model_->eq_data[equality_data + 3], initial_relative_x, 1e-12);
  EXPECT_NEAR(model_->eq_data[equality_data + 4], initial_relative_y, 1e-12);
  EXPECT_NEAR(model_->eq_data[equality_data + 5], initial_relative_z, 1e-12);
  EXPECT_EQ(data_->eq_active[equality_id()], 1);
  EXPECT_NEAR(model_->eq_data[equality_data + 6], 1.0, 1e-12);
  EXPECT_NEAR(model_->eq_data[equality_data + 7], 0.0, 1e-12);
  EXPECT_NEAR(model_->eq_data[equality_data + 8], 0.0, 1e-12);
  EXPECT_NEAR(model_->eq_data[equality_data + 9], 0.0, 1e-12);

  mj_step(model_, data_);
  EXPECT_NEAR(data_->xpos[object_body * 3] - data_->xpos[cup_body * 3], initial_relative_x, 0.02);

  data_->eq_active[equality_id()] = 0;
  plugin_.on_reset(data_);
  EXPECT_FALSE(node_->get_parameter("mujoco_plugins.left_suction.attached").as_bool());
  response = set_attached(true);
  ASSERT_TRUE(response.successful) << response.reason;
  EXPECT_EQ(data_->eq_active[equality_id()], 1);

  const int cup_joint_id = mj_name2id(model_, mjOBJ_JOINT, "cup_joint");
  ASSERT_GE(cup_joint_id, 0);
  const int cup_qvel = model_->jnt_dofadr[cup_joint_id];
  data_->qvel[cup_qvel] = 1.0;
  for (int step = 0; step < 50; ++step)
  {
    mj_step(model_, data_);
  }

  EXPECT_GT(data_->xpos[object_body * 3], initial_relative_x);
  EXPECT_NEAR(data_->xpos[object_body * 3] - data_->xpos[cup_body * 3], initial_relative_x, 0.02);

  response = set_attached(false);
  EXPECT_TRUE(response.successful) << response.reason;
  EXPECT_EQ(data_->eq_active[equality_id()], 0);
}

TEST(SuctionCupModelTest, SceneLoadsWithInactiveWeldsForBothCups)
{
  if (!rclcpp::ok())
  {
    rclcpp::init(0, nullptr);
  }

  char error[1024]{};
  mjModel* model = mj_loadXML(DOUBLE_HEAD_ARM_SCENE_PATH, nullptr, error, sizeof(error));
  ASSERT_NE(model, nullptr) << error;
  mjData* data = mj_makeData(model);
  ASSERT_NE(data, nullptr);
  mj_forward(model, data);

  const std::vector<std::string> object_names = {
    "box_food_0", "box_tool_0", "box_instrument_0", "box_medicine_0",
    "box_instrument_1", "box_food_1", "box_medicine_1", "box_tool_1"
  };

  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  options.arguments({ "--ros-args", "--params-file", DOUBLE_HEAD_ARM_PLUGIN_CONFIG_PATH });
  auto node = std::make_shared<rclcpp::Node>("mujoco_ros2_control_node", options);
  auto left_plugin_node = node->create_sub_node("left_suction");
  auto right_plugin_node = node->create_sub_node("right_suction");
  pluginlib::ClassLoader<mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase> plugin_loader(
      "mujoco_ros2_control", "mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase");
  auto left_plugin = plugin_loader.createSharedInstance("mujoco_ros2_control_plugins/SuctionCupPlugin");
  auto right_plugin = plugin_loader.createSharedInstance("mujoco_ros2_control_plugins/SuctionCupPlugin");
  ASSERT_TRUE(left_plugin->init(left_plugin_node, model, data));
  ASSERT_TRUE(right_plugin->init(right_plugin_node, model, data));

  for (const std::string side : { "left", "right" })
  {
    const std::string tool_body_name = side + "_link3";
    const std::string cup_geom_name = side + "_suction_cup_collision";
    const int tool_body_id = mj_name2id(model, mjOBJ_BODY, tool_body_name.c_str());
    ASSERT_GE(tool_body_id, 0);
    const int cup_geom_id = mj_name2id(model, mjOBJ_GEOM, cup_geom_name.c_str());
    ASSERT_GE(cup_geom_id, 0);
    EXPECT_EQ(model->geom_type[cup_geom_id], mjGEOM_CYLINDER);
    EXPECT_GT(model->geom_contype[cup_geom_id], 0);
    EXPECT_GT(model->geom_conaffinity[cup_geom_id], 0);
    const std::string cup_body_name = side + "_suction_cup";
    const int cup_body_id = mj_name2id(model, mjOBJ_BODY, cup_body_name.c_str());
    ASSERT_GE(cup_body_id, 0);
    EXPECT_NEAR(model->body_pos[cup_body_id * 3], 0.0595, 1e-12);
    const mjtNum expected_y = side == "left" ? -0.052683 : 0.052683;
    EXPECT_NEAR(model->body_pos[cup_body_id * 3 + 1], expected_y, 1e-12);
    EXPECT_NEAR(model->body_pos[cup_body_id * 3 + 2], 0.0, 1e-12);
    EXPECT_NEAR(model->geom_pos[cup_geom_id * 3 + 2], -0.005, 1e-12);

    for (const auto& object_name : object_names)
    {
      const std::string equality_name = side + "_suction_" + object_name + "_weld";
      const int equality_id = mj_name2id(model, mjOBJ_EQUALITY, equality_name.c_str());
      ASSERT_GE(equality_id, 0) << equality_name;
      EXPECT_EQ(model->eq_type[equality_id], mjEQ_WELD);
      EXPECT_EQ(model->eq_obj1id[equality_id], tool_body_id);
      EXPECT_EQ(model->eq_obj2id[equality_id], mj_name2id(model, mjOBJ_BODY, object_name.c_str()));
      EXPECT_EQ(model->eq_active0[equality_id], 0);
    }
  }
  EXPECT_EQ(model->neq, 16);
  left_plugin->cleanup();
  right_plugin->cleanup();
  node.reset();
  mj_deleteData(data);
  mj_deleteModel(model);
  rclcpp::shutdown();
}

}  // namespace
