"""Camera-only entry point; preserve the wrist RGBD topic contract."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def select_backend(requested, usb_root=Path('/sys/bus/usb/devices')):
    if requested in ('realsense', 'gemini305'):
        return requested
    if requested != 'auto':
        raise ValueError('camera_backend must be auto, realsense or gemini305')
    devices = []
    for device in usb_root.glob('*'):
        try:
            devices.append(((device / 'idVendor').read_text().strip().lower(),
                            (device / 'idProduct').read_text().strip().lower()))
        except OSError:
            continue
    gemini = ('2bc5', '0840') in devices
    # RealSense vendor 8086 (not the 8087 Intel Bluetooth controller).
    realsense = any(vendor == '8086' for vendor, _ in devices)
    if gemini and realsense:
        raise ValueError('Both camera vendors detected; specify camera_backend explicitly')
    if gemini:
        return 'gemini305'
    if any(vendor == '2bc5' for vendor, _ in devices):
        raise ValueError('Unsupported Orbbec USB product; expected Gemini 305 (2bc5:0840)')
    return 'realsense'


def launch_camera(context):
    backend = select_backend(LaunchConfiguration('camera_backend').perform(context))
    serial_no = LaunchConfiguration('serial_no').perform(context)
    filename = 'left_wrist_gemini305.launch.py' if backend == 'gemini305' else 'left_wrist_realsense.launch.py'
    arguments = {'serial_no': serial_no}
    if backend == 'gemini305':
        arguments['gemini_fps'] = LaunchConfiguration('gemini_fps').perform(context)
        arguments['gemini_low_latency'] = LaunchConfiguration('gemini_low_latency').perform(context)
        arguments['gemini_profile'] = LaunchConfiguration('gemini_profile').perform(context)
        arguments['gemini_align_mode'] = LaunchConfiguration('gemini_align_mode').perform(context)
    return [
        LogInfo(msg=f'Left wrist camera backend: {backend}'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(get_package_share_directory('rebotarm_gazebo')) / 'launch' / filename)),
            launch_arguments=arguments.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('camera_backend', default_value='auto',
                              description='auto detects USB Gemini 305; otherwise use RealSense'),
        DeclareLaunchArgument('serial_no', default_value='', description='Camera serial number'),
        DeclareLaunchArgument('gemini_low_latency', default_value='true', choices=['true', 'false'],
                              description='Bound SDK queues and enable in-driver full-profile preview'),
        DeclareLaunchArgument('gemini_fps', default_value='30', choices=['15', '30'],
                              description='Gemini 305 synchronized color and depth capture rate'),
        DeclareLaunchArgument('gemini_align_mode', default_value='sw', choices=['sw', 'hw', 'SW', 'HW'],
                              description='Gemini 305 depth-to-color alignment (sw: SDK, hw: camera)'),
        DeclareLaunchArgument('gemini_profile', default_value='full',
                              choices=['full', 'preview', 'realtime'],
                              description='Gemini 305 full 1280x800 (15/30 fps), preview 848x530 '
                                          'or realtime 640x480 (30 fps only)'),
        OpaqueFunction(function=launch_camera),
    ])
