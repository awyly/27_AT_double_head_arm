import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    model_pack_path = get_package_share_directory("double_head_arm")
    launch_pack_path = get_package_share_directory("launch_pack")

    mjcf_file = os.path.join(model_pack_path, "model", "scene.xml")
    urdf_file = os.path.join(model_pack_path, "model", "double_head_arm.urdf")
    plugin_config_file = os.path.join(model_pack_path, "config", "mujoco_plugins.yaml")
    controller_config_file = os.path.join(
        launch_pack_path, "config", "arm_controllers.yaml"
    )

    with open(urdf_file, "r") as inf:
        robot_desc = inf.read()

    robot_desc = robot_desc.replace(
        "$(find double_head_arm)/model/scene.xml", mjcf_file
    )
    robot_desc = robot_desc.replace(
        "$(find double_head_arm)/config/mujoco_plugins.yaml", plugin_config_file
    )

    mujoco = Node(
        package="mujoco_ros2_control",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": robot_desc},
            controller_config_file,
        ],
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        output="screen",
    )

    joint_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_controller",
            "--controller-manager", "/controller_manager",
            "-p", controller_config_file,
        ],
        output="screen",
    )

    move_control_test = Node(
        package="move_control_test",
        executable="move_control_test_node",
        name="move_control_test",
        output="screen",
    )

    return LaunchDescription([
        mujoco,
        joint_controller,
        move_control_test,
    ])
