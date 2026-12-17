#!/usr/bin/env python3
"""Read-only external RGB preview. No TF, depth or control interfaces."""

from array import array

import numpy as np


SOURCE = '/cameras/external/d435i/color/image_raw'
PREVIEW = '/cameras/external/d435i/color/preview'
FRAME = 'd435i_color_optical_frame'


def downsample(image):
    """Select the centre-side pixel of each 2x2 block, respecting row padding."""
    if (image.header.frame_id != FRAME or (image.width, image.height) != (640, 480)
            or image.encoding.lower() not in ('rgb8', 'bgr8') or image.step < image.width * 3
            or len(image.data) != image.step * image.height):
        return None
    pixels = np.ndarray((image.height, image.width, 3), dtype=np.uint8, buffer=image.data,
                        strides=(image.step, 3, 1))
    out = type(image)()
    out.header = image.header
    out.width, out.height = image.width // 2, image.height // 2
    out.step = out.width * 3
    out.encoding = image.encoding
    out.data = array('B', pixels[1::2, 1::2].tobytes())
    return out


class Preview:
    def __init__(self, node, image_type, qos):
        self.node = node
        self.image_type = image_type
        self.qos = qos
        self.publisher = node.create_publisher(image_type, PREVIEW, qos)
        self.source = None
        self.latest = None
        self.timer = node.create_timer(1 / 15, self.tick)

    def receive(self, image):
        self.latest = image

    def tick(self):
        image, self.latest = self.latest, None
        if self.publisher.get_subscription_count() == 0:
            if self.source is not None:
                self.node.destroy_subscription(self.source)
                self.source = None
            return
        if self.source is None:
            self.source = self.node.create_subscription(
                self.image_type, SOURCE, self.receive, self.qos)
            return
        if image is None:
            return
        stamp = image.header.stamp
        age = self.node.get_clock().now().nanoseconds - (stamp.sec * 10**9 + stamp.nanosec)
        if not 0 <= age < 500_000_000:
            return
        frame = downsample(image)
        if frame is not None:
            self.publisher.publish(frame)


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import Image

    rclpy.init()
    node = rclpy.create_node('d435i_preview')
    try:
        Preview(node, Image, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                        durability=DurabilityPolicy.VOLATILE))
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
