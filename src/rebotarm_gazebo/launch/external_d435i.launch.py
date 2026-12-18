"""Eye-to-hand D435i. Its mounting pose must come from a separate calibration."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def driver_serial(serial, usb_root=Path('/sys/bus/usb/devices')):
    if serial:
        digits = serial.removeprefix('_')
        if not digits.isascii() or not digits.isdigit():
            raise ValueError('serial_no must be a numeric D435i serial number')
        # The driver removes one underscore. Without it YAML can drop leading zeros.
        return '_' + digits

    devices = 0
    for device in usb_root.glob('*'):
        try:
            if ((device / 'idVendor').read_text().strip().lower() == '8086' and
                    (device / 'idProduct').read_text().strip().lower() == '0b3a'):
                devices += 1
        except OSError:
            continue
    if devices > 1:
        raise ValueError('Multiple D435i cameras detected. Specify serial_no explicitly.')
    return "''"


def launch_camera(context):
    serial = driver_serial(LaunchConfiguration('serial_no').perform(context))
    fps = LaunchConfiguration('fps').perform(context)
    preview_fps = int(LaunchConfiguration('preview_fps').perform(context))
    profile = f'640x480x{fps}'
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'])
        ),
        launch_arguments={
            'camera_namespace': 'cameras/external',
            'camera_name': 'd435i',
            'device_type': 'D435I',
            'serial_no': serial,
            'rgb_camera.color_profile': profile,
            'depth_module.depth_profile': profile,
            'enable_color': 'true',
            'enable_depth': 'true',
            'enable_sync': 'true',
            'align_depth.enable': 'true',
            'publish_tf': 'true',
            'wait_for_device_timeout': '8.0',
        }.items(),
    )
    # Keep parent camera parameters (including tf_prefix and config_file) out
    # of rs_launch.py, and its defaults out of any sibling wrist driver.
    preview = Node(package='rebotarm_gazebo', executable='d435i_preview.py',
                   namespace='cameras/external', name='d435i_preview', output='screen',
                   # Yield to the wrist pipeline under CPU contention.
                   prefix='nice -n 5', parameters=[{'preview_fps': preview_fps}])
    return [GroupAction(scoped=True, forwarding=False, actions=[camera, preview])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('serial_no', default_value='',
                              description='D435i serial number (required for multiple D435i devices)'),
        DeclareLaunchArgument('fps', default_value='30', choices=['15', '30'],
                              description='Synchronized 640x480 color and depth frame rate'),
        DeclareLaunchArgument('preview_fps', default_value='30', choices=['15', '30'],
                              description='Auxiliary RGB preview rate, limited by source fps'),
        OpaqueFunction(function=launch_camera),
    ])
