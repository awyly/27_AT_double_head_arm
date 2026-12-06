import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _prepare_robot_description(urdf_file, mjcf_file, headless):
    with open(urdf_file, "r") as inf:
        description = inf.read()

    # URDF 来自 SolidWorks 导出，使用 xacro 风格 $(find <pkg>)，纯 URDF 不会展开。
    description = re.sub(
        r"\$\(find\s+([A-Za-z0-9_]+)\)",
        lambda match: get_package_share_directory(match.group(1)),
        description,
    )
    # 允许复用方替换 MJCF 与 headless，默认值仍来自 URDF。
    description = re.sub(
        r'(<param\s+name="mujoco_model"\s*>)[^<]*(</param>)',
        lambda match: match.group(1) + mjcf_file + match.group(2),
        description,
        count=1,
    )
    description = re.sub(
        r'(<param\s+name="headless"\s*>)[^<]*(</param>)',
        lambda match: match.group(1) + headless + match.group(2),
        description,
        count=1,
    )
    return description


def launch_setup(context, *args, **kwargs):
    urdf_file = LaunchConfiguration("urdf_file").perform(context)
    mjcf_file = LaunchConfiguration("mjcf_file").perform(context)
    headless = LaunchConfiguration("headless").perform(context)
    controllers_file = LaunchConfiguration("controllers_file").perform(context)
    controller_name = LaunchConfiguration("controller_name").perform(context)

    robot_description = _prepare_robot_description(urdf_file, mjcf_file, headless)

    mujoco = Node(
        package="mujoco_ros2_control",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": robot_description},
            controllers_file,
        ],
        remappings=[
            ("~/robot_description", "/robot_description"),
        ],
        output="screen",
    )

    controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            controller_name,
            "--controller-manager", "/controller_manager",
            "--param-file", controllers_file,
        ],
        output="screen",
    )

    load_controller = RegisterEventHandler(
        OnProcessStart(
            target_action=mujoco,
            on_start=[
                LogInfo(msg="MuJoCo 仿真已启动，正在加载控制器: " + controller_name),
                controller_spawner,
            ],
        )
    )

    return [mujoco, load_controller]


def generate_launch_description():
    model_package = LaunchConfiguration("model_package")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "model_package",
                default_value="double_head_arm",
                description="包含机械臂 URDF/MJCF 的模型包",
            ),
            DeclareLaunchArgument(
                "urdf_file",
                default_value=PathJoinSubstitution(
                    [FindPackageShare(model_package), "model", "double_head_arm.urdf"]
                ),
                description="含 ros2_control 描述的 URDF 路径",
            ),
            DeclareLaunchArgument(
                "mjcf_file",
                default_value=PathJoinSubstitution(
                    [FindPackageShare(model_package), "model", "scene.xml"]
                ),
                description="MuJoCo 模型入口 scene.xml 路径",
            ),
            DeclareLaunchArgument(
                "controllers_file",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("launch_pack"), "config", "arm_controllers.yaml"]
                ),
                description="控制器配置文件（仅使用工程内 arm_controller）",
            ),
            DeclareLaunchArgument(
                "controller_name",
                default_value="arm_controller",
                description="仿真启动后要加载的控制器名字",
            ),
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                description="是否无界面运行 MuJoCo",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
