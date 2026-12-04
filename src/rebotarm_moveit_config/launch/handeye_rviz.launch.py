"""RViz-only manual hand-eye calibration: model, TF and measured joints; no motion."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    config = MoveItConfigsBuilder('rebotarm', package_name='rebotarm_moveit_config').to_moveit_configs()
    return LaunchDescription([
        DeclareLaunchArgument('rviz_config', default_value=str(config.package_path / 'config/moveit.rviz')),
        DeclareLaunchArgument('joint_states_topic', default_value='/robot_feedback/joint_states'),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', LaunchConfiguration('rviz_config')],
             parameters=[config.robot_description, config.robot_description_semantic,
                         config.robot_description_kinematics, config.planning_pipelines,
                         config.joint_limits, {'use_sim_time': False}],
             remappings=[('joint_states', LaunchConfiguration('joint_states_topic'))]),
    ])
