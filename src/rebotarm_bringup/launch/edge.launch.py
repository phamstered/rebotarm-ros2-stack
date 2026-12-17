"""Launch a headless observer by default. Never activate a motion controller."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, Shutdown)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def include(package, filename, **arguments):
    # Scope the driver's own launch arguments to that include. Only resolve the
    # optional vendor/description packages when the operator opted in.
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    return GroupAction(scoped=True, actions=[
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                 launch_arguments=arguments.items())
    ])


def start(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    def enabled(name):
        return value(name) == 'true'

    def path_param(name):
        path = value(name)
        if not Path(path).is_absolute():
            raise ValueError(f'{name} must be an absolute path')
        return ParameterValue(path, value_type=str)

    options = {}
    if value('visual_pick_config'):
        options['visual_pick_config'] = path_param('visual_pick_config')
    runtime = dict(options, profile=value('profile'),
                   allow_remote_motion=enabled('allow_remote_motion'))
    if value('plans'):
        runtime['plans'] = path_param('plans')

    actions = []
    if enabled('state_only'):
        actions.append(include('microros_stm32h723_bridge', 'stm32h723_arm.launch.py',
                               state_only='true', position_controller='none',
                               enable_gravity_controller='false', enable_gripper='false',
                               enable_joint4_calibration='false'))
    if enabled('camera'):
        actions.append(include('rebotarm_gazebo', 'left_wrist_gemini305.launch.py',
                               serial_no=value('serial_no'), gemini_profile=value('gemini_profile'),
                               gemini_fps=value('gemini_fps')))
    if enabled('perception'):
        if value('object_detection_config'):
            options['object_detection_config'] = path_param('object_detection_config')
        actions.append(Node(package='rebotarm_perception', executable='perception_node',
                            output='screen', parameters=[options]))
    actions.append(Node(package='rebotarm_runtime', executable='runtime_node', output='screen',
                        parameters=[runtime], on_exit=Shutdown(reason='Runtime exited')))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='observe',
                              choices=['observe', 'motion', 'calibration']),
        DeclareLaunchArgument('plans', default_value=''),
        DeclareLaunchArgument('visual_pick_config', default_value=''),
        DeclareLaunchArgument('object_detection_config', default_value=''),
        DeclareLaunchArgument('allow_remote_motion', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('perception', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('state_only', default_value='false', choices=['true', 'false'],
                              description='Start read-only feedback and TF only if not already running.'),
        DeclareLaunchArgument('camera', default_value='false', choices=['true', 'false'],
                              description='Start Gemini 305 only if not already running.'),
        DeclareLaunchArgument('serial_no', default_value=''),
        DeclareLaunchArgument('gemini_profile', default_value='full',
                              choices=['full', 'preview', 'realtime']),
        DeclareLaunchArgument('gemini_fps', default_value='30', choices=['30', '15']),
        OpaqueFunction(function=start),
    ])
