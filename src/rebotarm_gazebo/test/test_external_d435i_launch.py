"""Exercise the external camera launch without a camera or a ROS installation."""

import ast
from pathlib import Path
import tempfile
import unittest


LAUNCH = Path(__file__).resolve().parents[1] / 'launch' / 'external_d435i.launch.py'


class Config(str):
    def perform(self, context):
        return context[self]


class ExternalCameraTest(unittest.TestCase):
    def setUp(self):
        module = ast.parse(LAUNCH.read_text())
        # Use the same contract as test_left_wrist_camera_launch on non-ROS hosts.
        module.body = [node for node in module.body if isinstance(node, ast.FunctionDef)]
        self.scope = {
            'Path': Path, 'LaunchDescription': list, 'LaunchConfiguration': Config,
            'OpaqueFunction': lambda function: function, 'GroupAction': dict, 'Node': dict,
            'DeclareLaunchArgument': lambda name, **kwargs: (name, kwargs),
            'IncludeLaunchDescription': lambda source, launch_arguments: (source, dict(launch_arguments)),
            'FindPackageShare': lambda name: name, 'PathJoinSubstitution': '/'.join,
            'PythonLaunchDescriptionSource': str,
        }
        exec(compile(module, str(LAUNCH), 'exec'), self.scope)

    def test_isolated_driver_with_no_robot_mount(self):
        serial, rate, preview_rate, launch = self.scope['generate_launch_description']()
        self.assertEqual((serial[0], serial[1]['default_value']), ('serial_no', ''))
        self.assertEqual((rate[0], rate[1]['default_value']), ('fps', '30'))
        self.assertEqual(rate[1]['choices'], ['15', '30'])
        self.assertEqual(preview_rate[0], 'preview_fps')
        self.assertEqual(preview_rate[1]['default_value'], '30')
        self.assertEqual(preview_rate[1]['choices'], ['15', '30'])
        for fps, preview_fps in [('30', '30'), ('30', '15'), ('15', '30'), ('15', '15')]:
            context = dict(serial_no='00123', fps=fps, preview_fps=preview_fps,
                           camera_name='wrist', tf_prefix='left_arm/')
            group, = launch(context)
            self.assertTrue(group['scoped'])
            self.assertFalse(group['forwarding'])
            (source, args), preview = group['actions']
            self.assertEqual(preview['executable'], 'd435i_preview.py')
            self.assertEqual(preview['namespace'], 'cameras/external')
            self.assertEqual(preview['name'], 'd435i_preview')
            self.assertEqual(preview['parameters'], [{'preview_fps': int(preview_fps)}])
            self.assertEqual(preview['prefix'], 'nice -n 5')
            self.assertNotIn('preview_fps', args)
            self.assertEqual(source, 'realsense2_camera/launch/rs_launch.py')
            self.assertEqual(args['camera_namespace'] + '/' + args['camera_name'],
                             'cameras/external/d435i')
            self.assertEqual(args['device_type'], 'D435I')
            self.assertEqual(args['serial_no'], '_00123')
            self.assertFalse(args.get('tf_prefix'))
            for key in ('rgb_camera.color_profile', 'depth_module.depth_profile'):
                self.assertEqual(args[key], '640x480x' + fps)
            for key in ('enable_color', 'enable_depth', 'enable_sync', 'align_depth.enable', 'publish_tf'):
                self.assertEqual(args[key], 'true')

    def test_device_selection(self):
        select = self.scope['driver_serial']
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for i, (vendor, product) in enumerate([('2bc5', '0840'), ('8086', '0b07'),
                                                   ('8086', '0B3A'), ('8086', '0b3a')]):
                dev = root / str(i)
                dev.mkdir()
                (dev / 'idVendor').write_text(vendor)
                (dev / 'idProduct').write_text(product)
                if i < 3:
                    self.assertEqual(select('', root), "''")
            with self.assertRaisesRegex(ValueError, 'Multiple D435i'):
                select('', root)
            for serial in ('_00123', '00123'):
                self.assertEqual(select(serial, root), '_00123')
            for serial in ('_', '__00123', 'unknown', '1.0', '12 34'):
                with self.assertRaises(ValueError):
                    select(serial, root)


if __name__ == '__main__':
    unittest.main()
