"""Isolated real RSP test: bad source time cannot freeze corrected TF."""
import os
import json
import math
import signal
from pathlib import Path
import subprocess
import sys
import time

import pytest

rclpy = pytest.importorskip('rclpy')
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from ament_index_python.packages import get_package_prefix
from std_msgs.msg import String, UInt32MultiArray

@pytest.fixture
def start_relay():
    assert os.environ.get('ROS_DOMAIN_ID') == '218'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    package = 'microros_stm32h723_bridge'
    script = Path(get_package_prefix(package)) / 'lib' / package / 'stm32_state_republisher.py'
    rclpy.init(args=[])
    node = rclpy.create_node('clock_feedback_test')
    processes = []

    def start(*args, stop_signal=signal.SIGTERM):
        child = subprocess.Popen([sys.executable, str(script), '--ros-args', *args])
        processes.append((child, stop_signal))
        return node

    try:
        yield start
    finally:
        for process, stop_signal in processes:
            process.send_signal(stop_signal)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
                pytest.fail('relay shutdown timed out')
        node.destroy_node()
        rclpy.shutdown()
        assert all(p.returncode == 0 for p, _ in processes)


def test_real_rsp_recovers_large_source_rollback_and_tf_rate_is_bounded(start_relay):
    node = start_relay('-p', 'publish_tf_feedback:=true', stop_signal=signal.SIGINT)
    pub = node.create_publisher(JointState, '/stm32/joint_states', qos_profile_sensor_data)
    bypass = node.create_publisher(JointState, '/robot_feedback/tf_joint_states', qos_profile_sensor_data)
    received = []
    normalized = []
    node.create_subscription(TFMessage, '/tf', lambda m: received.extend(m.transforms), qos_profile_sensor_data)
    node.create_subscription(JointState, '/joint_states', normalized.append, qos_profile_sensor_data)
    urdf = '<robot name="test"><link name="base_link"/>'
    for i in range(1, 7):
        urdf += ('<link name="link%d"/><joint name="joint%d" type="continuous">'
                 '<parent link="%s"/><child link="link%d"/><axis xyz="0 0 1"/></joint>') % (i,i,'base_link' if i == 1 else 'link%d'%(i-1),i)
    urdf += '</robot>'
    process = subprocess.Popen(['ros2','run','robot_state_publisher','robot_state_publisher',
        '--ros-args','-p','robot_description:='+urdf,'-p','ignore_timestamp:=true',
        '-r','joint_states:=/robot_feedback/tf_joint_states'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    def pump(seconds, future=0, direct=False, position=.1):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            msg = JointState()
            ns = node.get_clock().now().nanoseconds + int(future*1e9)
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns,1000000000)
            msg.name = ['joint%d'%i for i in range(1,7)]
            msg.position = [position]*6
            (bypass if direct else pub).publish(msg)
            rclpy.spin_once(node, timeout_sec=.001)
            time.sleep(.002)
    try:
        until = time.monotonic()+10
        while (bypass.get_subscription_count() == 0 or pub.get_subscription_count() == 0) and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.05)
        assert pub.get_subscription_count() > 0, "Relay subscription discovery timed out"
        assert bypass.get_subscription_count() > 0, "RSP subscription discovery timed out"
        pump(1., future=15)
        assert not normalized and not received
        # Deliberately seed RSP's prior-epoch throttle as would happen before upgrade.
        pump(.3, future=15, direct=True)
        assert received
        # Clearing the Python list cannot drain TF still queued by DDS/RSP.
        # Require corrected TF within the original one-second recovery budget;
        # then measure a full clean window without accepting any future samples.
        recovery_start = node.get_clock().now().nanoseconds
        deadline = time.monotonic() + 1.
        recovered = False
        while time.monotonic() < deadline and not recovered:
            pump(.05)
            now = node.get_clock().now().nanoseconds
            recovered = any(
                t.child_frame_id == 'link1' and
                recovery_start <= t.header.stamp.sec*1000000000+t.header.stamp.nanosec <= now
                for t in received)
        assert recovered, "RSP did not recover corrected TF within one second"
        received.clear()
        normalized.clear()
        start = node.get_clock().now().nanoseconds
        # Tag this measurement window by a distinct pose. DDS may deliver
        # prior corrected samples after clear(); they are not new-window TF.
        pump(1., position=.2)
        stamps = [t.header.stamp.sec*1000000000+t.header.stamp.nanosec for t in received
                  if t.child_frame_id == 'link1' and
                  abs(t.transform.rotation.z - math.sin(.2/2)) < 1e-9]
        assert stamps and min(stamps) >= start
        assert max(stamps) <= node.get_clock().now().nanoseconds
        assert 8 <= len(stamps) <= 22, len(stamps)
        assert len(normalized) > len(stamps)*2
        assert normalized[-1].header.stamp.sec != 0
    finally:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL); process.wait()


@pytest.mark.parametrize('raw,expected', [(.497253418, 0.), (-5.308041573, .05)])
def test_live_feedback_relay_converts_gripper_raw_units_before_tf(start_relay, raw, expected):
    node = start_relay(
        '-r', '__node:=robot_feedback_republisher',
        '-p', 'input_topic:=/feedback_test/source',
        '-p', 'output_topic:=/feedback_test/ordered',
        '-p', 'include_gripper:=true',
        '-p', 'gripper_position_scale:=-0.008612826752',
        '-p', 'gripper_position_offset:=0.004282757541')
    pub = node.create_publisher(JointState, '/feedback_test/source', qos_profile_sensor_data)
    diag = node.create_publisher(UInt32MultiArray, '/stm32/microros_diagnostics', qos_profile_sensor_data)
    outputs, health, sent_stamps = [], [], set()
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(JointState, '/feedback_test/ordered', outputs.append, qos)
    node.create_subscription(String, '/robot_feedback_republisher/time_sync_status',
                             lambda m: health.append(json.loads(m.data)), 1)

    def pump(duration, message, synchronized=True):
        data = [2] + [0] * 23
        data[16] = int(synchronized)
        end = time.monotonic() + duration
        while time.monotonic() < end:
            diag.publish(UInt32MultiArray(data=data))
            message.header.stamp = node.get_clock().now().to_msg()
            sent_stamps.add((message.header.stamp.sec, message.header.stamp.nanosec))
            pub.publish(message)
            rclpy.spin_once(node, timeout_sec=.01)
            time.sleep(.005)

    until = time.monotonic() + 8
    while time.monotonic() < until and min(pub.get_subscription_count(), diag.get_subscription_count()) < 1:
        rclpy.spin_once(node, timeout_sec=.05)
    assert pub.get_subscription_count() == diag.get_subscription_count() == 1
    names = ['joint%d' % i for i in range(1, 7)] + ['gripper_finger_left_joint']
    msg = JointState(name=names[::-1], position=[raw] + [.1] * 6,
                     velocity=[1.] + [.2] * 6, effort=[float(i) for i in reversed(range(7))])
    msg.header.frame_id = 'source'
    pump(.35, msg, synchronized=False)
    assert not outputs
    pump(.9, msg)
    assert outputs and health
    assert {'state', 'generation', 'source_offset_ms', 'feedback_age_ms', 'message'} <= health[-1].keys()
    assert outputs[0].header.frame_id == 'source' and outputs[0].name == names
    assert list(outputs[0].position[:6]) == [.1] * 6
    assert outputs[0].position[6] == pytest.approx(expected, abs=1e-10)
    assert outputs[0].velocity[6] == pytest.approx(-.008612826752)
    assert list(outputs[0].effort) == list(range(7))

    # Disallow malformed samples after the mapping is cached.
    msg.header.frame_id = 'invalid'
    msg.position = [1.]
    pump(.1, msg)
    msg.name = names[:-1]
    msg.position = [.2] * 6
    pump(.1, msg)
    # New order and incomplete optional arrays must never reuse old feedback.
    msg = JointState(name=names, position=[.3] * 6 + [raw], velocity=[1.])
    msg.header.frame_id = 'reordered'
    pump(.25, msg)
    stamps = [(m.header.stamp.sec, m.header.stamp.nanosec) for m in outputs]
    assert set(stamps).issubset(sent_stamps)
    assert stamps == sorted(set(stamps))
    assert all(m.header.frame_id != 'invalid' for m in outputs)
    assert outputs[-1].header.frame_id == 'reordered'
    assert list(outputs[-1].position[:6]) == [.3] * 6
    assert outputs[-1].position[6] == pytest.approx(expected, abs=1e-10)
    assert not outputs[-1].velocity and not outputs[-1].effort
