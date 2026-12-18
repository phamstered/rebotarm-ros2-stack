import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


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

    def test_downsample_preserves_bgr_channels_and_padding(self):
        frame = image()
        frame.encoding = 'bgr8'
        frame.data[:] = (bytes(range(256)) * (len(frame.data) // 256 + 1))[:len(frame.data)]
        result = preview.downsample(frame)
        self.assertEqual(result.encoding, 'bgr8')
        for y in [0, 99, 239]:
            for x in [0, 141, 319]:
                src = (2 * y + 1) * frame.step + (2 * x + 1) * 3
                dst = y * result.step + x * 3
                self.assertEqual(bytes(result.data[dst:dst + 3]), frame.data[src:src + 3])

    def start(self, fps=30):
        node = Mock()
        qos = object()
        p = preview.Preview(node, SimpleNamespace, qos, fps)
        node.create_timer.assert_called_once_with(0.2, p.update_subscription)
        node.create_publisher.assert_called_once_with(
            SimpleNamespace, '/cameras/external/d435i/color/preview', qos)
        count = p.publisher.get_subscription_count
        count.return_value = 0
        p.update_subscription()
        node.create_subscription.assert_not_called()
        count.return_value = 1
        p.update_subscription()
        p.update_subscription()
        node.create_subscription.assert_called_once_with(
            SimpleNamespace, '/cameras/external/d435i/color/image_raw', p.receive, qos)
        return p

    def deliver(self, p, ns, age=30_000_000):
        msg = image()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
        p.node.get_clock.return_value.now.return_value.nanoseconds = ns + age
        p.receive(msg)

    def test_source_triggers_immediate_delivery_without_timer_or_replay(self):
        p = self.start()
        self.deliver(p, 2_000_000_000)
        p.publisher.publish.assert_called_once()
        self.deliver(p, 2_033_333_333)
        self.assertEqual(p.publisher.publish.call_count, 2)
        self.assertEqual(p.publisher.publish.call_args.args[0].header.stamp.nanosec, 33_333_333)
        p.update_subscription()
        p.update_subscription()
        self.assertEqual(p.publisher.publish.call_count, 2)
        p.publisher.get_subscription_count.return_value = 0
        self.deliver(p, 2_066_666_666)
        p.update_subscription()
        p.node.destroy_subscription.assert_called_once_with(p.node.create_subscription.return_value)
        self.assertIsNone(p.source)
        p.publisher.get_subscription_count.return_value = 1
        p.update_subscription()
        self.assertEqual(p.publisher.publish.call_count, 2)
        self.deliver(p, 2_000_000_000)
        self.assertEqual(p.publisher.publish.call_count, 3)

    def test_freshness_order_and_invalid_frames(self):
        p = self.start()
        for age in (500_000_000, -1):
            self.deliver(p, 2_000_000_000, age)
        p.publisher.publish.assert_not_called()
        with patch.object(preview, 'downsample', return_value=None):
            self.deliver(p, 2_000_000_000)
        self.deliver(p, 2_000_000_000, 499_999_999)
        self.deliver(p, 2_000_000_000)
        self.deliver(p, 1_990_000_000)
        p.publisher.publish.assert_called_once()
        self.deliver(p, 2_100_000_000)
        self.assertEqual(p.publisher.publish.call_count, 2)

    def test_preview_rates_follow_capture_time_and_do_not_catch_up(self):
        for source, target in [(30, 30), (30, 15), (15, 30), (15, 15)]:
            with self.subTest(source=source, target=target):
                p = self.start(target)
                with patch.object(preview, 'downsample', return_value=image()) as scale:
                    for i in range(source):
                        self.deliver(p, 2_000_000_000 + i * 10**9 // source,
                                     age=50_000_000 + (i % 2) * 12_000_000)
                    self.assertEqual(scale.call_count, min(source, target))
                    self.assertEqual(p.publisher.publish.call_count, min(source, target))
                    self.deliver(p, 7_000_000_000)
                    p.update_subscription()
                    self.assertEqual(p.publisher.publish.call_count, min(source, target) + 1)

    def test_clock_reset_and_capture_jitter(self):
        p = self.start()
        for stamp in [7_000_000_000, 2_000_000_000, 2_032_000_000, 2_068_000_000]:
            self.deliver(p, stamp)
        self.assertEqual(p.publisher.publish.call_count, 4)

    def test_reject_unsupported_rate(self):
        for fps in [0, 20, 60, '30']:
            with self.assertRaises(ValueError):
                preview.Preview(Mock(), SimpleNamespace, object(), fps)


if __name__ == '__main__':
    unittest.main()
