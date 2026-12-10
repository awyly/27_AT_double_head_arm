find_package(ament_cmake_gtest REQUIRED)
find_package(ament_cmake_pytest REQUIRED)

ament_add_gtest(test_mujoco_simulation test_mujoco_simulation.cpp)
target_link_libraries(test_mujoco_simulation
  mujoco_ros2_control
  rclcpp::rclcpp
)
target_include_directories(test_mujoco_simulation PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)

ament_add_gtest(test_mujoco_system_interface test_mujoco_system_interface.cpp)
target_link_libraries(test_mujoco_system_interface
  mujoco_ros2_control
  rclcpp::rclcpp
  hardware_interface::hardware_interface
)

ament_add_gtest(test_plugin test_plugin.cpp)
target_link_libraries(test_plugin
  mujoco_ros2_control
  rclcpp::rclcpp
)

ament_add_gtest(test_suction_cup_plugin test_suction_cup_plugin.cpp)
target_include_directories(test_suction_cup_plugin PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src/plugins)
target_link_libraries(test_suction_cup_plugin
  mujoco_ros2_control
  mujoco_ros2_control_plugins_impl
  rclcpp::rclcpp
)
target_compile_definitions(test_suction_cup_plugin PRIVATE
  DOUBLE_HEAD_ARM_SCENE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../double_head_arm/model/scene.xml"
  DOUBLE_HEAD_ARM_PLUGIN_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../double_head_arm/config/mujoco_plugins.yaml"
)

ament_add_gtest(test_headless_init test_headless_init.cpp)
target_link_libraries(test_headless_init
  mujoco_ros2_control
  rclcpp::rclcpp
  hardware_interface::hardware_interface
)

ament_add_pytest_test(test_urdf_to_mujoco_utils test_urdf_to_mujoco_utils.py)
