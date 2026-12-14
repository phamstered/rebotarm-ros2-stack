"""Independent perception only. Camera, clock and joint TF publishers are external."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = {
        name: PathJoinSubstitution([FindPackageShare('rebotarm_native_core'), 'config', filename])
        for name, filename in (
            ('object_detection_config', 'object_detection.json'),
            ('visual_pick_config', 'visual_pick.json'),
        )
    }
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=default) for name, default in params.items()),
        Node(package='rebotarm_perception', executable='perception_node', output='screen',
             parameters=[{name: LaunchConfiguration(name) for name in params}]),
    ])
