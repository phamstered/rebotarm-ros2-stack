"""POS_VEL trajectory profile; configuration and drive readback are verified before motion."""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('microros_stm32h723_bridge'), 'launch', 'stm32h723_arm.launch.py'])),
        launch_arguments={
            'trajectory_profile': 'trajectory_pos_vel',
            'position_controller': 'trajectory',
            'trajectory_drive_mode': 'POS_VEL',
            'enable_gravity_controller': 'false',
            'enable_joint4_calibration': 'false',
        }.items(),
    )])
