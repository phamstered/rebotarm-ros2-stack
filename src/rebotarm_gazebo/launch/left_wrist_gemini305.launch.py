"""Gemini 305 RGBD; calibrated body mounting is owned by robot_state_publisher."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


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
    return [
        Node(
            package='orbbec_camera',
            executable='orbbec_camera_node',
            name='wrist',
            namespace='cameras/left_arm/wrist',
            output='screen',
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
                # RGBD consumers use a pinhole model; rectify color before D2C.
                'enable_color_undistortion': True,
                'align_mode': 'SW',
                'align_target_stream': 'COLOR',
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
                'color.image_raw.enable_pub_plugins': ['image_transport/raw'],
                'depth.image_raw.enable_pub_plugins': ['image_transport/raw'],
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
        DeclareLaunchArgument('gemini_fps', default_value='30', choices=['15', '30'],
                              description='Synchronized color and depth capture rate'),
        DeclareLaunchArgument('gemini_profile', default_value='full',
                              choices=['full', 'preview', 'realtime'],
                              description='Gemini 305 full 1280x800 (15/30 fps), preview 848x530 '
                                          'or realtime 640x480 (30 fps only)'),
        LogInfo(msg='Gemini 305: 2026-12-09 hand-eye mount is provided by the robot URDF. Driver publishes body-to-optical TF only. Recalibrate after remounting.'),
        OpaqueFunction(function=launch_camera),
    ])
