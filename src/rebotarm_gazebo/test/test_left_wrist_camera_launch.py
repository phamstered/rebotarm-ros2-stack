"""Check the camera launch contract without requiring a physical camera."""

import ast
import tempfile
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET


LAUNCH_FILE = Path(__file__).resolve().parents[1] / "launch/left_wrist_camera.launch.py"
URDF_FILE = LAUNCH_FILE.parents[1] / "urdf/rebotarm.urdf"


class LeftWristCameraLaunchTests(unittest.TestCase):
    def camera_mount(self):
        joint = ET.parse(URDF_FILE).find("joint[@name='camera_mount_joint']")
        self.assertEqual(joint.find("parent").get("link"), "link6")
        self.assertEqual(joint.find("child").get("link"), "camera_link")
        origin = joint.find("origin")
        roll, pitch, yaw = map(float, origin.get("rpy").split())
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        rotation = (
            (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr),
        )
        return origin, rotation

    def test_mount_matches_exported_hand_eye_quaternion(self):
        # Active arguments of the 2026-09-12 MoveIt calibration export.
        # Its commented-out Euler values are NOT equivalent to this quaternion.
        quaternion = (0.598366, 0.00397963, 0.801167, 0.00856162)
        norm = math.sqrt(sum(value * value for value in quaternion))
        x, y, z, w = (value / norm for value in quaternion)
        expected = (
            (1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)),
            (2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)),
            (2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)),
        )
        origin, actual = self.camera_mount()
        for actual_row, expected_row in zip(actual, expected):
            for actual_value, expected_value in zip(actual_row, expected_row):
                self.assertAlmostEqual(actual_value, expected_value, places=10)
        for actual_value, expected_value in zip(
            map(float, origin.get("xyz").split()),
            (0.0520795, -0.0139823, 0.0672182),
        ):
            self.assertAlmostEqual(actual_value, expected_value, places=10)

    def test_positive_optical_depth_points_ahead_of_wrist(self):
        _, rotation = self.camera_mount()
        # RealSense optical +Z is camera body +X. The gripper extends along
        # link6 +Z; a one-metre central depth ray must point toward that side.
        forward = tuple(row[0] for row in rotation)
        self.assertGreater(forward[2], 0.95)
        self.assertAlmostEqual(sum(value * value for value in forward), 1.0)

    def test_camera_identity_alignment_and_mount_contract(self):
        source = LAUNCH_FILE.with_name("left_wrist_realsense.launch.py").read_text()
        ast.parse(source)
        for value in (
            '"camera_namespace": "cameras/left_arm"',
            '"camera_name": "wrist"',
            '"tf_prefix": "left_arm/"',
            '"align_depth.enable": "true"',
            '"enable_sync": "true"',
            '"enable_color": "true"',
            '"enable_depth": "true"',
            '"--frame-id", "camera_link"',
            '"--child-frame-id", "left_arm/wrist_link"',
        ):
            self.assertIn(value, source)
        self.assertIn('"serial_no": serial_no', source)


class GeminiCameraLaunchTests(unittest.TestCase):
    def select_backend(self, requested, devices):
        # Execute the pure selector without importing ROS launch on macOS.
        module = ast.parse(LAUNCH_FILE.read_text())
        function = next(n for n in module.body if isinstance(n, ast.FunctionDef) and n.name == 'select_backend')
        scope = {'Path': Path}
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(LAUNCH_FILE), 'exec'), scope)
        with tempfile.TemporaryDirectory() as root:
            for i, (vendor, product) in enumerate(devices):
                d = Path(root) / str(i)
                d.mkdir()
                (d / 'idVendor').write_text(vendor)
                (d / 'idProduct').write_text(product)
            return scope['select_backend'](requested, Path(root))

    def test_auto_detects_gemini_and_ignores_intel_bluetooth(self):
        self.assertEqual(self.select_backend('auto', [('2bc5', '0840'), ('8087', '0029')]), 'gemini305')
        self.assertEqual(self.select_backend('auto', [('8086', '0b07')]), 'realsense')
        self.assertEqual(self.select_backend('auto', []), 'realsense')

    def test_explicit_selection_and_ambiguity(self):
        self.assertEqual(self.select_backend('gemini305', []), 'gemini305')
        self.assertEqual(self.select_backend('realsense', [('2bc5', '0840')]), 'realsense')
        for requested, devices in [('invalid', []), ('auto', [('2bc5', 'ffff')]),
                                   ('auto', [('2bc5', '0840'), ('8086', '0b07')])]:
            with self.assertRaises(ValueError):
                self.select_backend(requested, devices)

    def test_gemini_rate_is_shared_and_the_camera_entry_forwards_it(self):
        gemini = LAUNCH_FILE.with_name('left_wrist_gemini305.launch.py').read_text()
        for source in (LAUNCH_FILE.read_text(), gemini):
            self.assertIn("DeclareLaunchArgument('gemini_fps', default_value='30', choices=['15', '30']", source)
            self.assertIn("DeclareLaunchArgument('gemini_align_mode', default_value='sw', "
                          "choices=['sw', 'hw', 'SW', 'HW']", source)
            self.assertIn("DeclareLaunchArgument('gemini_profile', default_value='full'", source)
            self.assertIn("choices=['full', 'preview', 'realtime']", source)
        self.assertIn("if backend == 'gemini305':\n        arguments['gemini_fps']", LAUNCH_FILE.read_text())
        self.assertIn('launch_arguments=arguments.items()', LAUNCH_FILE.read_text())

    def launch(self, source, context):
        build = next(node for node in ast.parse(source.read_text()).body
                     if isinstance(node, ast.FunctionDef) and node.name == 'launch_camera')

        class LaunchConfiguration(str):
            def perform(self, context):
                return context[self]

        scope = {'driver_environment': lambda: {'AMENT_PREFIX_PATH': '/private'}, 'Node': dict, 'LaunchConfiguration': LaunchConfiguration,
                 'select_backend': lambda requested: requested,
                 'Path': Path, 'get_package_share_directory': lambda package: '/share/' + package,
                 'LogInfo': dict, 'PythonLaunchDescriptionSource': str,
                 'IncludeLaunchDescription': lambda path, launch_arguments: (path, dict(launch_arguments)),
                 'ParameterValue': lambda value, value_type: value_type(value)}
        exec(compile(ast.Module(body=[build], type_ignores=[]), str(source), 'exec'), scope)
        return scope['launch_camera'](context)

    def test_entry_forwards_profile_only_to_gemini(self):
        for backend in ('gemini305', 'realsense'):
            for profile in ('preview', 'realtime'):
                with self.subTest(backend=backend, profile=profile):
                    config = dict(serial_no='123', gemini_low_latency='true', gemini_profile=profile,
                                  gemini_fps='30', gemini_align_mode='hw')
                    _, (path, args) = self.launch(LAUNCH_FILE, dict(config, camera_backend=backend))
                    self.assertEqual(Path(path).name, f'left_wrist_{backend}.launch.py')
                    self.assertEqual(args, config if backend == 'gemini305' else {'serial_no': '123'})

    def test_gemini_selects_matching_usb_profiles(self):
        source = LAUNCH_FILE.with_name('left_wrist_gemini305.launch.py')
        for profile, fps, usb_format, dimensions in [
            ('full', 30, 'YUYV', (1280, 800)),
            ('full', 15, 'MJPG', (1280, 800)),
            ('preview', 30, 'YUYV', (848, 530)),
            ('realtime', 30, 'YUYV', (640, 480)),
        ]:
            with self.subTest(profile=profile, fps=fps):
                config = dict(gemini_low_latency='true', gemini_profile=profile,
                              gemini_fps=str(fps), gemini_align_mode='sw')
                _, node = self.launch(source, config)
                parameters, = node['parameters']
                self.assertEqual((parameters['color_width'], parameters['color_height']), dimensions)
                self.assertEqual((parameters['depth_width'], parameters['depth_height']), (640, 480))
                self.assertEqual(parameters['color_fps'], fps)
                self.assertEqual(parameters['depth_fps'], fps)
                self.assertEqual(parameters['color_format'], usb_format)
                self.assertEqual(parameters['uvc_backend'], 'v4l2')
                self.assertEqual(parameters['color_frame_queue_max_frames'], 1)
                self.assertTrue(parameters['enable_frame_sync'])
                self.assertTrue(parameters['enable_color_undistortion'])
                self.assertTrue(parameters['depth_registration'])
                self.assertEqual(parameters['align_mode'], 'SW')
                self.assertNotIn('enable_depth_scale', parameters)
                self.assertEqual(parameters['align_target_stream'], 'COLOR')
                self.assertEqual(parameters['frame_aggregate_mode'], 'full_frame')
                self.assertEqual(parameters['time_domain'], 'global')

                # Hardware D2C must preserve input profiles, rectification, sync,
                # topics and the preview plugin. Only the alignment options differ.
                for mode in ('hw', 'HW'):
                    log, hw_node = self.launch(source, dict(config, gemini_align_mode=mode))
                    self.assertIn('D2C HW', log['msg'])
                    expected = dict(parameters, align_mode='HW', enable_depth_scale=True)
                    self.assertEqual(hw_node, dict(node, parameters=[expected]))

    def test_preview_profiles_reject_15_fps_before_creating_a_camera_node(self):
        source = LAUNCH_FILE.with_name('left_wrist_gemini305.launch.py')
        for profile, size in [('preview', '848x530'), ('realtime', '640x480')]:
            with self.subTest(profile=profile), self.assertRaisesRegex(
                    ValueError, f'{profile}.*{size}.*gemini_fps:=30'):
                self.launch(source, {'gemini_profile': profile, 'gemini_fps': '15'})

    def test_preview_is_scoped_and_can_be_disabled(self):
        source = LAUNCH_FILE.with_name('left_wrist_gemini305.launch.py')
        for enabled, profile in [('true', 'full'), ('true', 'preview'), ('false', 'full')]:
            config = dict(gemini_low_latency=enabled, gemini_profile=profile, gemini_fps='30',
                          gemini_align_mode='SW')
            _, node = self.launch(source, config)
            env = node['additional_env']
            expected = enabled == 'true' and profile == 'full'
            self.assertEqual('AMENT_PREFIX_PATH' in env, enabled == 'true')
            self.assertEqual(env['REBOTARM_GEMINI_PREVIEW'], '1' if expected else '0')
            for channel in ('color', 'depth'):
                plugins = node['parameters'][0][channel + '.image_raw.enable_pub_plugins']
                self.assertIn('image_transport/raw', plugins)
                self.assertEqual('image_transport/wrist_preview' in plugins, expected)

    def test_sdk_queue_changes_are_private_and_preserve_other_settings(self):
        source = LAUNCH_FILE.with_name('left_wrist_gemini305.launch.py')
        function = next(n for n in ast.parse(source.read_text()).body
                        if isinstance(n, ast.FunctionDef) and n.name == 'low_latency_prefix')
        scope = {'ElementTree': ET}
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(source), 'exec'), scope)
        with tempfile.TemporaryDirectory() as tmp:
            vendor = Path(tmp) / 'vendor'
            overlay = Path(tmp) / 'private'
            path = Path('share/orbbec_camera/config/OrbbecSDKConfig_v2.0.xml')
            (vendor / path).parent.mkdir(parents=True)
            (vendor / 'lib').mkdir()
            xml = ('<Config><Memory><FrameProcessingBlockQueueSize>10</FrameProcessingBlockQueueSize>'
                   '<PipelineFrameQueueSize>10</PipelineFrameQueueSize></Memory><Clock>100</Clock></Config>')
            (vendor / path).write_text(xml)
            scope['low_latency_prefix'](vendor, overlay)
            self.assertEqual((vendor / path).read_text(), xml)
            tree = ET.parse(overlay / path)
            self.assertEqual([node.text for node in tree.findall('Memory/*')], ['1', '1'])
            self.assertEqual(tree.findtext('Clock'), '100')
            self.assertEqual((overlay / 'lib').resolve(), (vendor / 'lib').resolve())
            (vendor / path).write_text('<Config/>')
            with self.assertRaises(ValueError):
                scope['low_latency_prefix'](vendor, Path(tmp) / 'unknown')

    def test_gemini_uses_registered_depth_and_unique_frames(self):
        source = LAUNCH_FILE.with_name('left_wrist_gemini305.launch.py').read_text()
        ast.parse(source)
        for value in ["namespace='cameras/left_arm/wrist'", "'depth_registration': True",
                      "'enable_frame_sync': True", "'enable_color_undistortion': True", "'time_domain': 'global'",
                      "'camera_name': 'gemini305_left_wrist'",
                      "('depth/image_raw', 'aligned_depth_to_color/image_raw')",
                      "('depth/camera_info', 'aligned_depth_to_color/camera_info')"]:
            self.assertIn(value, source)
        self.assertNotIn('static_transform_publisher', source)
        self.assertNotIn('camera_link', source)
        self.assertNotIn('controller_manager', source)


if __name__ == "__main__":
    unittest.main()
