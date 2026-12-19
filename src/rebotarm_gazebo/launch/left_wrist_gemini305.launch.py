"""Gemini 305 RGBD; calibrated body mounting is owned by robot_state_publisher."""

import atexit
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def low_latency_prefix(prefix, directory):
    """Scope the two SDK input queues to this driver. Never edit /opt/ros."""
    share = prefix / 'share/orbbec_camera'
    config = share / 'config/OrbbecSDKConfig_v2.0.xml'
    tree = ElementTree.parse(config)
    for key in ('PipelineFrameQueueSize', 'FrameProcessingBlockQueueSize'):
        elements = tree.findall('Memory/' + key)
        if len(elements) != 1:
            raise ValueError(f'Unsupported Orbbec SDK configuration, missing {key}')
        elements[0].text = '1'
    # The wrapper resolves both its SDK XML and extensions via the ament
    # package prefix. Keep its installed files available under the same paths.
    marker = directory / 'share/ament_index/resource_index/packages/orbbec_camera'
    marker.parent.mkdir(parents=True)
    marker.touch()
    (directory / 'lib').symlink_to(prefix / 'lib')
    target = directory / 'share/orbbec_camera'
    (target / 'config').mkdir(parents=True)
    for item in share.iterdir():
        if item.name != 'config':
            (target / item.name).symlink_to(item)
    for item in config.parent.iterdir():
        if item != config:
            (target / 'config' / item.name).symlink_to(item)
    tree.write(target / 'config' / config.name, encoding='utf-8', xml_declaration=True)


def driver_environment():
    directory = TemporaryDirectory(prefix='wrist-gemini-')
    try:
        low_latency_prefix(Path(get_package_prefix('orbbec_camera')), Path(directory.name))
    except (OSError, ElementTree.ParseError, ValueError) as error:
        directory.cleanup()
        print(f'Gemini 305 using installed SDK queues ({error})', flush=True)
        return {}
    atexit.register(directory.cleanup)
    return {'AMENT_PREFIX_PATH': os.pathsep.join([directory.name, os.environ['AMENT_PREFIX_PATH']])}


def launch_camera(context):
    fps = int(LaunchConfiguration('gemini_fps').perform(context))
    profile = LaunchConfiguration('gemini_profile').perform(context)
    width, height = {
        'full': (1280, 800),
        'preview': (848, 530),
        'realtime': (640, 480),
    }[profile]
    if profile != 'full' and fps != 30:
        raise ValueError(f'Gemini 305 {profile} uses {width}x{height} YUYV at 30 fps only. '
                         'Set gemini_fps:=30 or use gemini_profile:=full for 15 fps.')
    align_mode = LaunchConfiguration('gemini_align_mode').perform(context).upper()
    fast = LaunchConfiguration('gemini_low_latency').perform(context) == 'true'
    env = driver_environment() if fast else {}
    preview = fast and profile == 'full'
    env['REBOTARM_GEMINI_PREVIEW'] = '1' if preview else '0'
    transports = ['image_transport/raw']
    if preview:
        transports.append('image_transport/wrist_preview')
    return [
        LogInfo(msg=f'Gemini 305 requested D2C {align_mode} for {width}x{height} RGB '
                    f'and 640x480 depth at {fps} fps'),
        Node(
            package='orbbec_camera',
            executable='orbbec_camera_node',
            name='wrist',
            namespace='cameras/left_arm/wrist',
            output='screen',
            additional_env=env,
            parameters=[{
                'camera_name': 'gemini305_left_wrist',
                'serial_number': ParameterValue(LaunchConfiguration('serial_no'), value_type=str),
                'enable_color': True,
                'uvc_backend': 'v4l2',
                'enable_depth': True,
                'enable_left_ir': False,
                'enable_right_ir': False,
                'enable_point_cloud': False,
                'enable_colored_point_cloud': False,
                'depth_registration': True,
                # RGBD consumers use a pinhole model and a shared pixel grid.
                'enable_color_undistortion': True,
                'align_mode': align_mode,
                'align_target_stream': 'COLOR',
                **({'enable_depth_scale': True} if align_mode == 'HW' else {}),
                'enable_frame_sync': True,
                'frame_aggregate_mode': 'full_frame',
                'time_domain': 'global',
                'publish_tf': True,
                'color_qos': 'sensor_data',
                'depth_qos': 'sensor_data',
                'color_camera_info_qos': 'default',
                'depth_camera_info_qos': 'default',
                'color_frame_queue_max_frames': 1,
                'color_width': width,
                'color_height': height,
                'color_fps': fps,
                # USB transport only. The ROS color image is still decoded RGB.
                'color_format': 'YUYV' if fps == 30 else 'MJPG',
                'depth_width': 640,
                'depth_height': 480,
                'depth_fps': fps,
                'color.image_raw.enable_pub_plugins': transports,
                'depth.image_raw.enable_pub_plugins': transports,
            }],
            remappings=[
                ('depth/image_raw', 'aligned_depth_to_color/image_raw'),
                ('depth/camera_info', 'aligned_depth_to_color/camera_info'),
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('serial_no', default_value=''),
        DeclareLaunchArgument('gemini_low_latency', default_value='true', choices=['true', 'false'],
                              description='Bound SDK queues and enable in-driver full-profile preview'),
        DeclareLaunchArgument('gemini_fps', default_value='30', choices=['15', '30'],
                              description='Synchronized color and depth capture rate'),
        DeclareLaunchArgument('gemini_align_mode', default_value='sw', choices=['sw', 'hw', 'SW', 'HW'],
                              description='Gemini 305 depth-to-color alignment (sw: SDK, hw: camera)'),
        DeclareLaunchArgument('gemini_profile', default_value='full',
                              choices=['full', 'preview', 'realtime'],
                              description='Gemini 305 full 1280x800 (15/30 fps), preview 848x530 '
                                          'or realtime 640x480 (30 fps only)'),
        LogInfo(msg='Gemini 305: 2026-12-09 hand-eye mount is provided by the robot URDF. Driver publishes body-to-optical TF only. Recalibrate after remounting.'),
        OpaqueFunction(function=launch_camera),
    ])
