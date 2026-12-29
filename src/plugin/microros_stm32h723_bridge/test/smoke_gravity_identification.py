"""Isolated /StartGravityID smoke. Start an in-process mock MCU and a fresh Action node."""

import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import JointState

from microros_stm32h723_bridge.action import GravityIdentification
from microros_stm32h723_bridge.msg import HardwareStatus, JointCommand, MotorControlStatus


def main(binary, model, option=''):
    if option not in ('', '--wide'):
        raise ValueError('optional argument must be --wide')
    if os.environ.get('ROS_DOMAIN_ID') not in ('187', '204') or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Use isolated ROS_DOMAIN_ID=187 or 204 with ROS_LOCALHOST_ONLY=1')
    prefix = f'/test_gravity_{os.getpid()}'
    action = prefix + '/identify'
    node_name = prefix[1:]
    args = [str(Path(binary).resolve()), '--ros-args', '-p', f'model_urdf_path:={Path(model).resolve()}']
    for name in ('send_goal', 'get_result', 'cancel_goal', 'status', 'feedback'):
        args.extend(['-r', f'/StartGravityID/_action/{name}:={action}/_action/{name}'])
    args.extend(['-p', f'controller_manager_name:={prefix}'])
    for topic in ('command', 'state', 'status', 'motor_control_status'):
        args.extend(['-p', f'{topic}_topic:={prefix}/{topic}'])
    for service in ('get_parameters', 'set_parameters_atomically'):
        args.extend(['-r', f'/gravity_compensation_controller/{service}:={prefix}/{service}'])

    rclpy.init(args=[])
    node = Node(node_name)
    names = [f'joint{i}' for i in range(1, 7)]
    node.declare_parameter('joints', names)
    node.declare_parameter('gravity_scales', [0.9] * 6)
    node.declare_parameter('torque_biases', [-0.03] * 6)
    node.declare_parameter('expected_gravity_params', [0.0] * 12)
    def controllers(request, response):
        response.controller = [ControllerState(
            name='gravity_compensation_controller', state='inactive',
            type='microros_stm32h723_bridge/GravityCompensationController')]
        return response

    node.create_service(ListControllers, prefix + '/list_controllers', controllers)
    joint_pub = node.create_publisher(JointState, prefix + '/state', qos)
    status_pub = node.create_publisher(HardwareStatus, prefix + '/status', qos)
    drive_pub = node.create_publisher(MotorControlStatus, prefix + '/motor_control_status', qos)
    joint = JointState(name=names + ['gripper_finger_left_joint'], position=[0.0] * 6 + [-0.3],
                       velocity=[0.0] * 7, effort=[0.0] * 7)
    status = HardwareStatus(active_joint_mask=127, last_command_sequence=101, mode=3)
    drive = MotorControlStatus(protocol_version=4, boot_id=12, control_epoch=1,
                               verified_joint_mask=127, control_modes=[1] * 7,
                               last_command_sequence=101, mode=3, owner_source_id=42)
    modes = []
    preview = ('-1200000:1200000,-1600000:-157000,-1800000:-157000,'
               '-1000000:1000000,-1000000:1000000,-1500000:1500000')
    limits = [[int(bound) / 1e6 for bound in pair.split(':')] for pair in preview.split(',')]
    wide = False
    visited = {}
    peak = [0.0] * 6
    add_motion = False

    def verify_stop():
        status.mode = drive.mode = JointCommand.MODE_DISABLE
        drive.last_command_sequence = status.last_command_sequence = status.last_command_sequence + 1
        drive.enabled_joint_mask = 0
        drive.disabled_verified = True
        settle()

    def command(msg):
        assert msg.sequence == status.last_command_sequence + 1
        assert abs(msg.position[6] + 0.3) < 1e-5
        modes.append(msg.mode)
        drive.last_command_sequence = status.last_command_sequence = msg.sequence
        drive.mode = status.mode = msg.mode
        drive.enabled_joint_mask = 127
        drive.disabled_verified = False
        if msg.mode == JointCommand.MODE_TRACK:
            if wide:
                for i, (low, high) in enumerate(limits):
                    assert low <= msg.position[i] <= high
                    assert abs(msg.velocity[i]) <= 0.150001
            for i in range(6):
                assert abs(msg.effort[i]) <= (24.3 if i < 3 else 6.3)
                peak[i] = max(peak[i], abs(msg.effort[i]))
            joint.position = list(map(float, msg.position))
            joint.velocity = list(map(float, msg.velocity))
            # Synthetic plant with known scale and offset, no actuator connections.
            joint.effort = [1.07 * float(t) + 0.11 for t in msg.effort]
        else:
            assert msg.mode == JointCommand.MODE_HOLD
            assert not any(msg.velocity) and not any(msg.effort)
            joint.velocity = [0.0] * 7

    def tick():
        stamp = node.get_clock().now().to_msg()
        joint.header.stamp = status.header.stamp = drive.header.stamp = stamp
        if add_motion:
            joint.velocity[5] = 0.2
        joint_pub.publish(joint)
        status_pub.publish(status)
        drive_pub.publish(drive)

    def until(condition, timeout=3):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() >= deadline:
                raise TimeoutError('Gravity smoke timeout')
            rclpy.spin_once(node, timeout_sec=0.02)

    def settle():
        end = time.monotonic() + 0.35
        until(lambda: time.monotonic() >= end)

    def begin(mask, mode=0, ids=None, speed=1.0, effort=10.0, accepted=True, old=False):
        route = ids or []
        if not old:
            route = ['TABLE_Z0_V2', str(mode), *route]
        goal = GravityIdentification.Goal(joint_mask=mask, mode=mode if old else 9, pose_set_id=route,
                                          max_velocity_rad_s=speed, max_effort_nm=effort,
                                          capture_window_s=0.25, settle_time_s=0.1,
                                          hot_reload=mode == 0, lock_gripper=True)
        def feedback(message):
            nonlocal add_motion
            if wide and message.feedback.phase == GravityIdentification.Feedback.PHASE_CAPTURING:
                visited[message.feedback.pose_index] = tuple(joint.position[:6])
            if corrupt_capture and message.feedback.phase == GravityIdentification.Feedback.PHASE_CAPTURING:
                add_motion = True
        future = client.send_goal_async(goal, feedback_callback=feedback)
        until(future.done)
        handle = future.result()
        assert handle.accepted == accepted
        return handle

    def finish(handle):
        future = handle.get_result_async()
        until(future.done, 460 if wide else 35)
        result = future.result().result
        print(result.message, flush=True)
        settle()
        return result

    node.create_subscription(JointCommand, prefix + '/command', command, qos)
    node.create_timer(0.01, tick)
    client = ActionClient(node, GravityIdentification, action)
    corrupt_capture = False
    server = subprocess.Popen(args)
    try:
        assert client.wait_for_server(timeout_sec=5)
        settle()
        begin(30, old=True, accepted=False)
        assert 'unobservable' in finish(begin(63)).message
        assert 'owner' in finish(begin(30)).message
        assert not modes
        drive.owner_source_id = 0
        settle()
        assert 'DISABLE' in finish(begin(30)).message
        assert not modes
        verify_stop()
        ids = ['URDF_90', preview]
        begin(30, 0, ids, 0.15, accepted=False)
        begin(30, 2, [], 0.15, accepted=False)
        begin(30, 2, ['URDF_90', preview.replace('157000', '157001')], 0.15, accepted=False)
        begin(30, 2, ids, 0.151, accepted=False)
        begin(30, effort=10.1, accepted=False)
        begin(30, effort=28.01, accepted=False)
        begin(30, 3, effort=0.0, accepted=False)
        begin(30, 3, effort=10.0, accepted=False)
        begin(30, 3, effort=28.01, accepted=False)
        begin(30, 3, ids, effort=28.0, accepted=False)
        begin(30, 3, ['custom'], effort=28.0, accepted=False)
        begin(30, 4, effort=28.0, accepted=False)
        begin(30, 2, ids, 0.15, effort=28.01, accepted=False)
        assert 'effort limit' in finish(begin(30, effort=1.0)).message
        assert 'effort limit' in finish(begin(30, 2, ids, 0.15, effort=1.0)).message
        assert 'outside' in finish(begin(30, 2, ids, 0.15)).message
        joint.position = [.45, -1.1, -.35, .30, -.25, .35, -.3]
        settle()
        assert '桌面净空不足' in finish(begin(30)).message
        assert not modes
        # Inside the preview, but the measured approach takes >12 Nm on joint2.
        high_load = [-1.19, -0.158, -1.799, -0.999, 0.999, 1.499, -0.3]
        joint.position = high_load
        settle()
        assert 'approach preflight failed: gravity effort limit on joint2' in finish(
            begin(30, 2, ids, 0.15, effort=0.0)).message
        assert 'approach preflight failed: gravity effort limit on joint2' in finish(
            begin(30, 3, effort=10.1)).message
        assert not modes
        handle = begin(30, 3, effort=28.0)
        until(lambda: JointCommand.MODE_TRACK in modes)
        assert 10.0 < peak[1] <= 24.3, peak
        cancel = handle.cancel_goal_async()
        until(cancel.done)
        assert not finish(handle).success
        assert modes[0] == modes[-1] == JointCommand.MODE_HOLD

        joint.position = [0.0] * 6 + [-0.3]
        verify_stop()
        corrupt_capture = True
        assert 'motion detected' in finish(begin(30)).message
        assert modes[-1] == JointCommand.MODE_HOLD
        corrupt_capture = add_motion = False
        joint.velocity = [0.0] * 7
        verify_stop()
        result = finish(begin(30))
        assert result.success and 'hot_reload ok' in result.message
        assert modes[-1] == JointCommand.MODE_HOLD
        scales = node.get_parameter('gravity_scales').value
        biases = node.get_parameter('torque_biases').value
        assert scales[0] == scales[5] == 0.9 and biases[0] == biases[5] == -0.03
        assert all(abs(v - 1.07) < 1e-4 for v in scales[1:5])
        assert all(abs(v - 0.11) < 1e-4 for v in biases[1:5])
        assert list(node.get_parameter('expected_gravity_params').value) == [0.9] * 6 + [-0.03] * 6
        print(f'PASS: {len(modes)} mock commands, preflight, cancellation, 12 poses and atomic update')
        if option == '--wide':
            wide = True
            peak = [0.0] * 6
            joint.position = high_load
            verify_stop()
            result = finish(begin(30, 2, ids, 0.15, effort=28.0))
            assert 10.0 < peak[1] <= 24.3, peak
            assert result.success and modes[-1] == JointCommand.MODE_HOLD
            assert len(visited) == 12
            for i, (low, high) in enumerate(limits):
                q = [pose[i] for pose in visited.values()]
                assert abs(min(q) - low) < 1e-6 and abs(max(q) - high) < 1e-6, (i, q)
            for i in (4, 5):
                assert abs(visited[i][1] - limits[1][0]) < 1e-6
            print(f'PASS: {len(modes)} total mock commands including 12 wide poses')
    finally:
        server.send_signal(signal.SIGINT)
        server.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main(*sys.argv[1:])
