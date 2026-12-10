cmake_minimum_required(VERSION 3.16)

project(mujoco_ros2_control)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ros2_control_cmake REQUIRED)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(controller_manager REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(fmt REQUIRED)
find_package(glfw3 REQUIRED)

find_package(control_toolbox REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(OpenGL REQUIRED COMPONENTS EGL)
find_package(Threads REQUIRED)
find_package(transmission_interface REQUIRED)
find_package(backward_ros REQUIRED)
find_package(tinyxml2_vendor QUIET)
find_package(TinyXML2 REQUIRED)

# Interfaces used to live in mujoco_ros2_control_msgs. They are generated here so that
# a single mujoco_ros2_control package is enough for the MuJoCo integration.
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(mujoco_ros2_control_interfaces
  msg/ExternalWrench.msg
  msg/ExternalWrenchArray.msg
  msg/FreeJointState.msg
  msg/FreeJointStateArray.msg
  msg/SimulationState.msg
  srv/ResetWorld.srv
  srv/SetPause.srv
  srv/StepSimulation.srv
  srv/ApplyExternalWrench.srv
  srv/SetFreeJointState.srv
  LIBRARY_NAME mujoco_ros2_control
  DEPENDENCIES
    builtin_interfaces
    geometry_msgs
    sensor_msgs
    std_msgs
)
rosidl_get_typesupport_target(MUJOCO_ROS2_CONTROL_TYPESUPPORT
  mujoco_ros2_control_interfaces rosidl_typesupport_cpp)

# Link MuJoCo via the vendor package
find_package(mujoco_vendor REQUIRED)

# Conda and upstream MuJoCo export mujoco::libmujoco_simulate and a plain `lodepng` target.
# However, older versions of mujoco_vendor export mujoco::simulate and lodepng::lodepng.
# For now we have to accept either, depending on where we are building.
if(TARGET mujoco::libmujoco_simulate)
  set(MUJOCO_SIMULATE_LIB mujoco::libmujoco_simulate)
else()
  set(MUJOCO_SIMULATE_LIB mujoco::simulate)
endif()
if(TARGET lodepng::lodepng)
  set(LODEPNG_LIB lodepng::lodepng)
elseif(TARGET lodepng)
  set(LODEPNG_LIB lodepng)
else()
  find_package(lodepng REQUIRED)
  set(LODEPNG_LIB lodepng)
endif()

# MuJoCo ROS 2 control system interface (this package)
add_library(mujoco_ros2_control SHARED
    src/mujoco_simulation.cpp
    src/mujoco_system_interface.cpp
)
set_compiler_options()
export_windows_symbols()
# Ensure MuJoCo library can be found at runtime regardless of how it was installed above.
set_target_properties(mujoco_ros2_control PROPERTIES
  INSTALL_RPATH "\$ORIGIN/../lib;\$ORIGIN/../opt/mujoco_vendor/lib;${CMAKE_INSTALL_PREFIX}/lib"
)
# MuJoCo has TinyXML2 statically linked, which conflicts with the system TinyXML2
# used by FastDDS. Force tinyxml2 to appear first in the DT_NEEDED entries.
target_link_options(mujoco_ros2_control PUBLIC
  "LINKER:--push-state,--no-as-needed"
  "$<TARGET_LINKER_FILE:tinyxml2::tinyxml2>"
  "LINKER:--pop-state"
)
target_link_libraries(mujoco_ros2_control
PUBLIC
  ament_index_cpp::ament_index_cpp
  hardware_interface::hardware_interface
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${MUJOCO_ROS2_CONTROL_TYPESUPPORT}
  pluginlib::pluginlib
  fmt::fmt
  mujoco::mujoco
  ${MUJOCO_SIMULATE_LIB}
  control_toolbox::control_toolbox
  Eigen3::Eigen
  realtime_tools::realtime_tools
  ${rosgraph_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
PRIVATE
  Threads::Threads
  ${LODEPNG_LIB}
  glfw
  ${CMAKE_DL_LIBS}
  ${std_msgs_TARGETS}
)

# Note: the transmissions_interface must NOT be statically linked against the library, only headers
# should be used. Otherwise it will be loaded by the linker at process startup and its
# PLUGINLIB_EXPORT_CLASS static constructors will have run before the ClassLoaders exist.
target_include_directories(mujoco_ros2_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  $<INSTALL_INTERFACE:${MUJOCO_INCLUDE_DIR}>
  $<INSTALL_INTERFACE:${MUJOCO_SIMULATE_DIR}>
  $<TARGET_PROPERTY:transmission_interface::transmission_interface,INTERFACE_INCLUDE_DIRECTORIES>
)
# Mark MuJoCo source as system to avoid compiler warnings
target_include_directories(mujoco_ros2_control SYSTEM PUBLIC
  $<BUILD_INTERFACE:${MUJOCO_INCLUDE_DIR}>
  $<BUILD_INTERFACE:${MUJOCO_SIMULATE_DIR}>
)

# Simulation extension plugins (formerly mujoco_ros2_control_plugins), compiled into
# one shared library and loaded by the system interface at runtime.
add_library(mujoco_ros2_control_plugins_impl SHARED
  src/plugins/heartbeat_publisher_plugin.cpp
  src/plugins/external_wrench_plugin.cpp
  src/plugins/base_velocity_plugin.cpp
  src/plugins/free_joint_state_publisher_plugin.cpp
  src/plugins/fts_grav_comp_plugin.cpp
  src/plugins/camera_plugin.cpp
  src/plugins/mujoco_3d_lidar_plugin.cpp
  src/plugins/rangefinder_lidar_plugin.cpp
  src/plugins/suction_cup_plugin.cpp
)
target_include_directories(mujoco_ros2_control_plugins_impl PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/src/plugins
)
target_include_directories(mujoco_ros2_control_plugins_impl SYSTEM PRIVATE
  ${MUJOCO_INCLUDE_DIR}
)
target_link_libraries(mujoco_ros2_control_plugins_impl PUBLIC
  rclcpp::rclcpp
  pluginlib::pluginlib
  realtime_tools::realtime_tools
  ${geometry_msgs_TARGETS}
  ${rcl_interfaces_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${MUJOCO_ROS2_CONTROL_TYPESUPPORT}
  mujoco::mujoco
  glfw
  OpenGL::EGL
  OpenGL::OpenGL
)
target_compile_definitions(mujoco_ros2_control_plugins_impl PRIVATE
  REALTIME_TOOLS_VERSION_MAJOR=${realtime_tools_VERSION_MAJOR}
)

install(TARGETS mujoco_ros2_control
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/ DESTINATION include)

install(TARGETS mujoco_ros2_control_plugins_impl
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install the ROS 2 control node
add_executable(ros2_control_node src/mujoco_ros2_control_node.cpp)
target_link_libraries(ros2_control_node PUBLIC
  controller_manager::controller_manager
)
install(
  TARGETS ros2_control_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Install python tools
install(PROGRAMS
  scripts/find_missing_inertias.py
  scripts/make_mjcf_from_robot_description.py
  scripts/robot_description_to_mjcf.sh
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY resources scripts
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)

install(
  FILES scripts/requirements.txt
  DESTINATION share/${PROJECT_NAME}
)

pluginlib_export_plugin_description_file(hardware_interface mujoco_system_interface_plugin.xml)
pluginlib_export_plugin_description_file(mujoco_ros2_control mujoco_ros2_control_plugins.xml)

if(BUILD_TESTING)
  add_subdirectory(tests)
endif()

# rosidl_generator_py already installs a Python package named after this project,
# so the helper utilities are installed into that same package directly.
install(DIRECTORY mujoco_ros2_control/
  DESTINATION "${PYTHON_INSTALL_DIR}/mujoco_ros2_control"
  FILES_MATCHING PATTERN "*.py"
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  ament_index_cpp
  hardware_interface
  transmission_interface
  rclcpp
  rcl_interfaces
  rclcpp_lifecycle
  realtime_tools
  rosgraph_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  std_srvs
  visualization_msgs
  pluginlib
  control_toolbox
  Eigen3
  mujoco_vendor
  rosidl_default_runtime
)
ament_package()
