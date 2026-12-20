"""D435i capture smoke with two disconnected TF trees and no motor interface."""
from array import array
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import unittest


class ExternalCaptureTests(unittest.TestCase):
    def test_raw_rgb_and_image_time_tf_without_camera_mount(self):
        self.assertEqual(os.environ.get('ROS_LOCALHOST_ONLY'), '1')
        self.assertEqual(os.environ.get('ROS_DOMAIN_ID'), '218')
        import rclpy
        from geometry_msgs.msg import TransformStamped
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image, JointState
        from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
        from run import capture

        context = json.loads(Path(__file__).with_name('d435i.json').read_text())['context']
        self.assertEqual(context['mode'], 'eye_to_hand')
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node('external_handeye_fixture')
        self.addCleanup(node.destroy_node)
        prefix = '/cameras/external/d435i/color/'
        rgb = node.create_publisher(Image, prefix + 'image_raw', qos_profile_sensor_data)
        info = node.create_publisher(CameraInfo, prefix + 'camera_info', qos_profile_sensor_data)
        joints = node.create_publisher(JointState, '/robot_feedback/joint_states',
                                       qos_profile_sensor_data)
        static = StaticTransformBroadcaster(node)
        dynamic = TransformBroadcaster(node)

        optical = TransformStamped()
        optical.header.frame_id = 'd435i_link'
        optical.child_frame_id = 'd435i_color_optical_frame'
        optical.header.stamp = node.get_clock().now().to_msg()
        optical.transform.translation.y = 0.017
        q = optical.transform.rotation
        q.x, q.y, q.z, q.w = -0.5, 0.5, -0.5, 0.5
        static.sendTransform(optical)

        arm = TransformStamped()
        arm.header.frame_id = 'base_link'
        arm.child_frame_id = 'link6'
        arm.transform.rotation.w = 1.0
        joint = JointState(name=[f'joint{i}' for i in range(1, 7)],
                           position=[0.0, -0.3, -0.2, 0.0, 0.0, 0.0], velocity=[0.0] * 6)
        image = Image(width=640, height=480, encoding='rgb8', step=640 * 3)
        image.header.frame_id = optical.child_frame_id
        image.data = array('B', [11, 29, 87]) * (image.width * image.height)
        camera = CameraInfo(width=image.width, height=image.height, distortion_model='plumb_bob')
        camera.k = [610., 0., 320., 0., 611., 240., 0., 0., 1.]
        camera.d = [0.] * 5

        # Delay RGB by four ticks. A tiny timestamp tag in x distinguishes the
        # image-time lookup from a latest-TF lookup even with stationary joints.
        history = deque(maxlen=5)
        expected = {}

        def publish():
            now = node.get_clock().now()
            stamp = now.to_msg()
            x = 0.3 + len(expected) * 0.000001
            expected[now.nanoseconds] = x
            joint.header.stamp = arm.header.stamp = stamp
            arm.transform.translation.x = x
            dynamic.sendTransform(arm)
            joints.publish(joint)
            history.append(stamp)
            if len(history) == history.maxlen and len(expected) % 5 == 0:
                image.header.stamp = history[0]
                camera.header = image.header
                info.publish(camera)
                rgb.publish(image)

        node.create_timer(0.02, publish)
        with ThreadPoolExecutor(max_workers=1) as worker:
            result = worker.submit(capture, context)
            while not result.done():
                rclpy.spin_once(node, timeout_sec=0.05)
            sample, pixels = result.result()

        self.assertEqual(sample['sensor_frame'], 'd435i_color_optical_frame')
        self.assertEqual(pixels.shape, (480, 640, 3))
        self.assertEqual(pixels[0, 0].tolist(), [87, 29, 11])  # OpenCV BGR
        self.assertEqual(sample['k'], list(camera.k))
        self.assertEqual(sample['joints']['positions'], list(joint.position))
        stamp_ns = int(sample['stamp_ns'])
        self.assertLessEqual(abs(sample['joints']['stamp_ns'] - stamp_ns), 100_000_000)
        self.assertAlmostEqual(sample['robot'][3], expected[stamp_ns], places=9)
        self.assertEqual(sample['body_to_sensor'], [0, 0, 1, 0, -1, 0, 0, 0.017,
                                                    0, -1, 0, 0, 0, 0, 0, 1])
        self.assertIsNone(sample.get('eef_to_sensor'))


if __name__ == '__main__':
    unittest.main()
