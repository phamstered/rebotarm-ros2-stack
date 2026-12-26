"""Start the /StartGravityID server. Launching alone sends no commands.

Use a supported arm, an available emergency stop and state_only:=true.
Check verified DISABLE, seven MIT readbacks and exclusive command access.
The supplied URDF and poses support joint_mask 30 (J2 through J5).
Mode 0 keeps the original path. Use mode 3 and an empty pose_set_id for the
same path above 10 Nm. Mode 2 needs a separately confirmed wide
preview matching the loaded model and a 0.001 to 0.15 rad/s peak speed.
The fit mask does not restrict motion. V1 commands address all seven drives.
Cancel requests HOLD. Verify physical stopping and arrange safe handover
before the firmware watchdog expires. See docs/gravity-identification.md.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare('microros_stm32h723_bridge')
    default_params = PathJoinSubstitution(
        [package_share, 'config', 'gravity_identification.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Parameter YAML for gravity_identification node.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
        ),
        Node(
            package='microros_stm32h723_bridge',
            executable='gravity_identification_node',
            name='gravity_identification',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
        ),
    ])
