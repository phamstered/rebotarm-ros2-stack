"""RGBD source for isolated perception + runtime tests. Does not publish robot state."""
from array import array
import os

from geometry_msgs.msg import TransformStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_msgs.msg import TFMessage


class SyntheticTable:
    """A wrist camera 40 cm above a table viewing a rotated green block."""

    def __init__(self, node, prefix='', *, square=False):
        if (os.getenv('ROS_LOCALHOST_ONLY') != '1'
                or not 101 <= int(os.getenv('ROS_DOMAIN_ID', '0')) <= 232):
            raise RuntimeError('Synthetic table requires an isolated local ROS test domain')
        topic = prefix + '/cameras/left_arm/wrist/'
        self.tf = node.create_publisher(
            TFMessage, prefix + '/tf_static',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.rgb = node.create_publisher(Image, topic + 'color/image_raw', qos_profile_sensor_data)
        self.depth = node.create_publisher(
            Image, topic + 'aligned_depth_to_color/image_raw', qos_profile_sensor_data)
        self.intrinsics = node.create_publisher(CameraInfo, topic + 'color/camera_info', 1)
        self.pose = TransformStamped()
        self.pose.header.frame_id = 'base_link'
        self.pose.child_frame_id = 'wrist_color_optical'
        self.pose.transform.translation.z = .4
        self.pose.transform.rotation.x = 1.
        self.pose.transform.rotation.w = 0.
        self.tf.publish(TFMessage(transforms=[self.pose]))
        self.color = Image(width=320, height=240, encoding='rgb8', step=960)
        self.z = Image(width=320, height=240, encoding='16UC1', step=640)
        self.camera = CameraInfo(width=320, height=240, distortion_model='plumb_bob',
                                 k=[300., 0., 160., 0., 300., 120., 0., 0., 1.])
        pixels = array('B', [30, 30, 30]) * (320 * 240)
        distance = array('B', [144, 1]) * (320 * 240)
        for row in range(90, 151):
            for col in range(130, 191):
                x, y = abs(col - 160), abs(row - 120)
                if (max(x, y) > 21 if square else x + y > 30):
                    continue
                i = row * 320 + col
                pixels[3*i:3*i+3] = array('B', [20, 220, 20])
                distance[2*i:2*i+2] = array('B', [94, 1])  # 0.35 m
        self.color.data = pixels
        self.z.data = distance

    def publish(self, stamp, with_depth=True):
        for msg in (self.camera, self.color, self.z):
            msg.header.frame_id = self.pose.child_frame_id
            msg.header.stamp = stamp
        self.intrinsics.publish(self.camera)
        self.rgb.publish(self.color)
        if with_depth:
            self.depth.publish(self.z)
