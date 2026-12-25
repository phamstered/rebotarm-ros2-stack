"""Exercise the installed Jetson converter on isolated DDS, without commands."""

import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from microros_stm32h723_bridge.msg import CompactJointState, MotorControlStatus
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from sensor_msgs.msg import JointState


def test_compact_joint_state_bridge():
    assert os.environ.get('ROS_DOMAIN_ID') == '216'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    package = 'microros_stm32h723_bridge'
    executable = Path(get_package_prefix(package)) / 'lib' / package / 'compact_joint_state_bridge'
    rclpy.init()
    peer = rclpy.create_node('compact_feedback_test')
    topic = '/stm32/joint_states'
    qos = qos_profile_sensor_data
    output = []
    peer.create_subscription(JointState, topic, output.append, qos)
    status = peer.create_publisher(MotorControlStatus, '/stm32/motor_control_status', qos)
    data = peer.create_publisher(CompactJointState, topic + '_compact', qos)
    stock = peer.create_publisher(JointState, topic, qos)
    identity = MotorControlStatus(boot_id=42, control_epoch=1, protocol_version=4)
    sample = CompactJointState(
        format_version=1, sequence=1, boot_id=42, control_epoch=1, clock_generation=1,
        valid_joint_mask=127, age_ms=[0, 1, 10, 20, 99, 100, 3],
        position=[-2., -.25, 0., .5, .1, .2, .512512],
        velocity=[.1, .2, .3, 0., -.1, -.2, -.3], effort=[.125] * 7)
    sample.stamp.sec = 42
    sample.stamp.nanosec = 3000000
    proc = subprocess.Popen([executable])

    def pump(duration, until=None, send_status=True):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            assert proc.poll() is None
            if send_status:
                status.publish(identity)
            data.publish(sample)
            rclpy.spin_once(peer, timeout_sec=.01)
            if until and until():
                return
        assert until is None, 'Timed out waiting for converter'

    try:
        pump(5, lambda: data.get_subscription_count() == status.get_subscription_count() == 1)
        pump(.25)
        assert not output and peer.count_publishers(topic) == 1
        peer.destroy_publisher(stock)
        # Vary sequence until discovery and the output subscription are both ready.
        for _ in range(60):
            sample.sequence += 1
            pump(.05)
            if output:
                break
        assert output and peer.count_publishers(topic) == 1
        standard = output[-1]
        assert standard.header.frame_id == 'base_link' and standard.header.stamp == sample.stamp
        assert standard.name == [f'joint{i}' for i in range(1, 7)] + ['gripper_finger_left_joint']
        for field in ('position', 'velocity', 'effort'):
            assert list(getattr(standard, field)) == list(getattr(sample, field))
        sizes = len(serialize_message(standard)), len(serialize_message(sample))
        print('Humble CDR sizes (JointState, CompactJointState)', sizes)
        assert sizes == (324, 136)
        output.clear()
        pump(.15)
        assert not output  # duplicate sequence
        sample.sequence += 1
        sample.age_ms[6] = 101
        pump(.15)
        assert not output
        sample.age_ms[6] = 1
        sample.boot_id = 99
        pump(.15)
        assert not output
        identity.boot_id = 99
        sample.sequence = 1
        sample.stamp.sec = sample.stamp.nanosec = 0
        pump(3, lambda: len(output) == 1)
        assert output[0].header.stamp == sample.stamp
        output.clear()
        pump(.65, send_status=False)
        sample.sequence += 1
        pump(.15, send_status=False)
        assert not output
        pump(3, lambda: len(output) == 1)
        output.clear()
        extra = peer.create_publisher(CompactJointState, topic + '_compact', qos)
        pump(3, lambda: extra.get_subscription_count() == 1)
        pump(.2)
        sample.sequence += 1
        pump(.15)
        assert not output
        peer.destroy_publisher(extra)
        pump(3, lambda: len(output) == 1)
        output.clear()
        # A second output publisher makes the converter withdraw and latch off.
        stock = peer.create_publisher(JointState, topic, qos)
        pump(.4)
        assert peer.count_publishers(topic) == 1
        peer.destroy_publisher(stock)
        sample.sequence += 1
        pump(.3)
        assert peer.count_publishers(topic) == 0 and not output
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=2)
        peer.destroy_node()
        rclpy.shutdown()
