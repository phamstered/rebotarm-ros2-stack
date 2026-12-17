import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock


path = Path(__file__).resolve().parents[1] / 'rebotarm_gazebo/d435i_preview.py'
spec = importlib.util.spec_from_file_location('preview', path)
preview = importlib.util.module_from_spec(spec)
spec.loader.exec_module(preview)


def image():
    frame = SimpleNamespace(header=SimpleNamespace(frame_id=preview.FRAME,
                            stamp=SimpleNamespace(sec=2, nanosec=0)), encoding='rgb8',
                            height=480, width=640, step=1924)
    frame.data = bytearray(frame.height * frame.step)
    frame.data[1927:1930] = b'abc'
    frame.data[-7:-4] = b'def'
    return frame


class PreviewTests(unittest.TestCase):
    def test_padded_rgb_is_reduced_and_retains_identity(self):
        msg = image()
        small = preview.downsample(msg)
        self.assertEqual((small.width, small.height, small.step), (320, 240, 960))
        self.assertEqual(small.header, msg.header)
        self.assertEqual(small.encoding, 'rgb8')
        self.assertEqual(len(small.data), 230400)
        self.assertEqual(bytes(small.data[:3]), b'abc')
        self.assertEqual(bytes(small.data[-3:]), b'def')
        self.assertEqual(msg.width, 640)

    def test_reject_foreign_frame_and_malformed_pixels(self):
        wrong = image()
        wrong.header.frame_id = 'gemini305_left_wrist_color_optical_frame'
        self.assertIsNone(preview.downsample(wrong))
        for name, value in [('encoding', '16UC1'), ('step', 12), ('width', 320), ('data', b'ab')]:
            wrong = image()
            setattr(wrong, name, value)
            self.assertIsNone(preview.downsample(wrong))

    def test_idle_unsubscribe_latest_only_and_expiry(self):
        node = Mock()
        qos = object()
        p = preview.Preview(node, SimpleNamespace, qos)
        node.create_publisher.assert_called_once_with(
            SimpleNamespace, '/cameras/external/d435i/color/preview', qos)
        node.create_timer.assert_called_once_with(1 / 15, p.tick)
        count = p.publisher.get_subscription_count
        count.return_value = 0
        p.tick()
        node.create_subscription.assert_not_called()
        count.return_value = 1
        p.tick()
        node.create_subscription.assert_called_once_with(
            SimpleNamespace, '/cameras/external/d435i/color/image_raw', p.receive, qos)
        node.get_clock.return_value.now.return_value.nanoseconds = 2_100_000_000
        p.receive(image())
        newest = image()
        newest.header.stamp.nanosec = 100
        p.receive(newest)
        p.tick()
        p.tick()
        self.assertEqual(p.publisher.publish.call_args.args[0].header, newest.header)
        for now in [2_500_000_000, 1_000_000_000]:
            node.get_clock.return_value.now.return_value.nanoseconds = now
            p.receive(image())
            p.tick()
        p.publisher.publish.assert_called_once()
        count.return_value = 0
        p.receive(image())
        p.tick()
        node.destroy_subscription.assert_called_once_with(node.create_subscription.return_value)
        self.assertIsNone(p.latest)
        self.assertIsNone(p.source)


if __name__ == '__main__':
    unittest.main()
