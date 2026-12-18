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
    # Copy RGB/BGR triplets as units instead of walking three separate byte strides.
    pixels = np.ndarray((image.height, image.width), dtype='V3', buffer=image.data,
                        strides=(image.step, 3))
    out = type(image)()
    out.header = image.header
    out.width, out.height = image.width // 2, image.height // 2
    out.step = out.width * 3
    out.encoding = image.encoding
    out.data = array('B', pixels[1::2, 1::2].tobytes())
    return out


class Preview:
    def __init__(self, node, image_type, qos, preview_fps):
        if preview_fps not in (15, 30):
            raise ValueError('preview_fps must be 15 or 30')
        self.period_ns = 10**9 // preview_fps
        self.node = node
        self.image_type = image_type
        self.qos = qos
        self.publisher = node.create_publisher(image_type, PREVIEW, qos)
        self.source = None
        self.last_stamp = None
        self.next_due = None
        # This timer only manages demand. KeepLast(1) coalesces source frames
        # while the single-threaded executor is busy publishing a preview.
        self.timer = node.create_timer(0.2, self.update_subscription)

    def update_subscription(self):
        if self.publisher.get_subscription_count() == 0:
            if self.source is not None:
                self.node.destroy_subscription(self.source)
                self.source = None
                self.last_stamp = self.next_due = None
        elif self.source is None:
            self.source = self.node.create_subscription(
                self.image_type, SOURCE, self.receive, self.qos)

    def receive(self, image):
        if self.source is None or not self.publisher.get_subscription_count():
            return
        stamp = image.header.stamp
        captured = stamp.sec * 10**9 + stamp.nanosec
        now = self.node.get_clock().now().nanoseconds
        if not 0 <= now - captured < 500_000_000:
            return
        if self.last_stamp is not None and now >= self.last_stamp:
            # Use capture time, not callback time. Allow a quarter period of
            # jitter so a slightly early frame does not halve the output rate.
            if captured <= self.last_stamp or captured + self.period_ns // 4 < self.next_due:
                return
        frame = downsample(image)
        if frame is None:
            return
        self.publisher.publish(frame)
        # Track the source phase, rebasing after a gap or a ROS clock reset.
        if self.next_due is None or abs(captured - self.next_due) > self.period_ns // 2:
            self.next_due = captured
        self.next_due += self.period_ns
        self.last_stamp = captured


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rcl_interfaces.msg import ParameterDescriptor
    from sensor_msgs.msg import Image

    rclpy.init()
    node = rclpy.create_node('d435i_preview')
    try:
        fps = node.declare_parameter(
            'preview_fps', 30, ParameterDescriptor(read_only=True)).value
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        Preview(node, Image, qos, fps)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
