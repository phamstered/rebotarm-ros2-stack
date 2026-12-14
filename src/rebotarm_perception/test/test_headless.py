"""Isolated integration with a synthetic table. No physical ROS topics or controller."""
import os
import json
import signal
import subprocess
import time
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rebotarm_interfaces.msg import ObjectArray, TrackedTarget
from rebotarm_interfaces.srv import SelectTarget
from sensor_msgs.msg import JointState
from std_msgs.msg import UInt32MultiArray
from synthetic_table import SyntheticTable


@pytest.mark.parametrize('square', [False, True])
def test_independent_perception(monkeypatch, tmp_path, square):
    monkeypatch.setenv('ROS_DOMAIN_ID', '208')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    inputs = ['/stm32/joint_states', '/stm32/microros_diagnostics', '/tf_static',
              '/cameras/left_arm/wrist/color/image_raw',
              '/cameras/left_arm/wrist/aligned_depth_to_color/image_raw',
              '/cameras/left_arm/wrist/color/camera_info']
    outputs = ['/rebotarm/perception/' + name for name in ('objects', 'target', 'select_target')]
    prefix = '/headless_test_' + str(os.getpid())
    remaps = [arg for topic in inputs + outputs + ['/tf']
              for arg in ('-r', f'{topic}:={prefix}{topic}')]
    if square:
        # The 5 mm voxel profile shrinks this small top surface below the
        # strict RGB overlap gate. A 3 mm profile retains the measured extent.
        profile = Path(get_package_share_directory('rebotarm_native_core')) / 'config/object_detection.json'
        fine = tmp_path / 'fine.json'
        fine.write_text(json.dumps(dict(json.loads(profile.read_text()), voxel_m=.003)))
        remaps.extend(['-p', f'object_detection_config:={fine}'])
    exe = Path(get_package_prefix('rebotarm_perception')) / 'lib/rebotarm_perception/perception_node'
    rclpy.init(args=[])
    node = rclpy.create_node('synthetic_table')
    process = subprocess.Popen([str(exe), '--ros-args', *remaps])
    try:
        def publisher(index, msg_type, qos=qos_profile_sensor_data):
            return node.create_publisher(msg_type, prefix + inputs[index], qos)

        joints = publisher(0, JointState)
        diagnostics = publisher(1, UInt32MultiArray)
        scene = SyntheticTable(node, prefix, square=square)
        latest = {}
        node.create_subscription(ObjectArray, prefix + outputs[0],
                                 lambda msg: latest.update(objects=msg), 1)
        node.create_subscription(TrackedTarget, prefix + outputs[1],
                                 lambda msg: latest.update(target=msg), 1)
        select = node.create_client(SelectTarget, prefix + outputs[2])
        assert select.wait_for_service(timeout_sec=10.)
        epoch = 1
        feedback = [2] + [0]*23
        feedback[16] = 1

        def wait_for(predicate, *, images=True, clock=True, with_depth=True, timeout=8.):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                assert process.poll() is None
                sample = JointState()
                sample.header.stamp = node.get_clock().now().to_msg()
                if clock:
                    joints.publish(sample)
                    feedback[22] = epoch
                    diagnostics.publish(UInt32MultiArray(data=feedback))
                if images:
                    scene.publish(sample.header.stamp, with_depth=with_depth)
                until = time.monotonic() + .04
                while time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=.01)
                    if predicate():
                        return
            raise AssertionError(f'Timed out waiting for perception, observed {latest}')

        def request(objects=None, release='', wrong_id=False):
            args = SelectTarget.Request(release_target_id=release)
            if objects is not None:
                args.generation = objects.generation
                args.sequence = objects.sequence
                args.object_id = objects.boxes[0].id + int(wrong_id)
            future = select.call_async(args)
            rclpy.spin_until_future_complete(node, future, timeout_sec=2.)
            assert future.done()
            return future.result()

        def visible():
            return latest.get('objects') and latest['objects'].status == 'ok'

        wait_for(lambda: latest.get('objects') and latest['objects'].status == 'clock_invalid',
                 clock=False)
        wait_for(visible)
        seed = latest['objects']
        assert seed.header.frame_id == 'base_link'
        assert seed.rgb_stamp == seed.depth_stamp == seed.header.stamp
        assert seed.generation and seed.sequence and len(seed.boxes) == 1
        assert abs(seed.boxes[0].center.z - .05) < .003
        assert not request(seed, wrong_id=True).success
        selected = request(seed)
        assert selected.success, selected.message
        uuid = selected.target.target_id
        assert uuid
        assert not request(release='wrong-' + uuid).success
        assert not request(seed).success
        wait_for(lambda: latest.get('target') and latest['target'].metric_ready)
        tracked = latest['target']
        assert tracked.identity_valid and tracked.mode == 'rgbd'
        assert tracked.generation == seed.generation and tracked.target_id == uuid
        assert tracked.sequence >= 3
        wait_for(lambda: latest['target'].mode == 'rgb' and latest['target'].depth_stamp.sec == 0,
                 with_depth=False)
        assert latest['target'].identity_valid and not latest['target'].metric_ready
        assert request(release=uuid).success
        assert not request(release=uuid).success
        after = latest['objects'].sequence
        wait_for(lambda: visible() and latest['objects'].sequence > after)
        second = request(latest['objects'])
        assert second.success
        epoch += 1
        wait_for(lambda: latest['target'].target_id == second.target.target_id and
                 not latest['target'].identity_valid and latest['target'].mode == 'uncertain')
        wait_for(lambda: visible() and latest['objects'].generation != seed.generation)
        assert not request(seed).success
        last = latest['objects']
        wait_for(lambda: latest['objects'].status == 'stale', images=False)
        assert not latest['objects'].boxes and not request(last).success
        wait_for(visible)
        scene.pose.child_frame_id = 'unknown_optical_frame'
        wait_for(lambda: latest['objects'].status == 'error')
        assert not latest['objects'].boxes
        scene.pose.child_frame_id = 'wrist_color_optical'
        wait_for(visible)
        feedback[16] = 2
        wait_for(lambda: latest['objects'].status == 'clock_invalid')
        assert not latest['objects'].boxes
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        node.destroy_node()
        rclpy.shutdown()
