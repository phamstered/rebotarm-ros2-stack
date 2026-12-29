"""
moveit_rviz.launch.py — 启动带 MoveIt 插件的 RViz2

启动命令：
  ros2 launch rebotarm_moveit_config moveit_rviz.launch.py

用途：
  单独启动 RViz2，预加载 MoveIt 可视化配置。
  适用于 move_group 和仿真已单独运行，只需打开可视化界面的场景。

功能：
  - 加载 moveit.rviz 配置文件（包含 MoveIt 插件布局）
  - 传递规划管线和运动学参数给 RViz
"""

from moveit_configs_utils import MoveItConfigsBuilder
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from moveit_configs_utils.launch_utils import add_debuggable_node, DeclareBooleanLaunchArg


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("rebotarm", package_name="rebotarm_moveit_config")
        .to_moveit_configs()
    )
    # The remote hardware RSP has no planning-only table. Supply both local
    # descriptions together instead of mixing its URDF with our SRDF.
    ld = LaunchDescription()
    ld.add_action(DeclareBooleanLaunchArg("debug", default_value=False))
    ld.add_action(DeclareLaunchArgument(
        "rviz_config", default_value=str(moveit_config.package_path / "config/moveit.rviz")))
    add_debuggable_node(
        ld, package="rviz2", executable="rviz2", output="log", respawn=False,
        arguments=["-d", LaunchConfiguration("rviz_config")],
        parameters=[moveit_config.robot_description, moveit_config.robot_description_semantic,
                    moveit_config.planning_pipelines, moveit_config.robot_description_kinematics,
                    moveit_config.joint_limits],
    )
    return ld
