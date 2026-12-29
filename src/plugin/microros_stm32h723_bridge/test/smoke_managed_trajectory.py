#!/usr/bin/env python3
"""Real JTC/plugin lifecycle with an isolated protocol-v4 simulated MCU.

Never starts a serial, CAN or micro-ROS agent. The MCU dynamics are idealized;
this verifies orchestration/transport, not physical stopping performance.
"""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time

if not 200 <= int(os.environ.get('ROS_DOMAIN_ID', '0')) <= 232:
    raise SystemExit('Requires isolated ROS_DOMAIN_ID in [200,232]')
if os.environ.get('ROS_LOCALHOST_ONLY') != '1':
    raise SystemExit('Requires ROS_LOCALHOST_ONLY=1')

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from microros_stm32h723_bridge.msg import (
    CompactJointState, HardwareStatus, JointCommand, JointCommandMasked, JointCommandV2, MotorControlStatus)
from microros_stm32h723_bridge.srv import MotorControl

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from motor_control_sim import MotorControlSim

ROOT = '/managed_jtc_test'
MASK = 0x41
JOINTS = ['joint1', 'gripper_finger_left_joint']


def wait_until(predicate, timeout=10, label='condition'):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.01)
    raise AssertionError('Timed out: ' + label)


def result(future, timeout=10):
    wait_until(future.done, timeout, 'ROS response')
    return future.result()


class Peer:
    def __init__(self, full_feedback=False, feedback_period=.005, compact=False, status_period=0.):
        assert not compact or full_feedback
        self.compact = compact
        self.feedback_sequence = 0
        self.last_control_status = 0.
        self.status_period = status_period
        self.feedback_period = feedback_period
        self.feedback_indices = list(range(7)) if full_feedback else [0, 6]
        self.feedback_names = (["joint" + str(i) for i in range(1, 7)] + [JOINTS[1]]) if full_feedback else JOINTS
        self.node = rclpy.create_node('managed_jtc_peer')
        self.model = MotorControlSim(boot_id=12345, supported_mask=127)
        self.model.position = [-.2, 0., 0., 0., 0., 0., -1.]
        now = time.monotonic()
        self.model.command_v1({'sequence': 40, 'mode': 3}, now - .02)
        self.model.tick(now)
        self.frames, self.stops, self.errors = [], [], []
        self.drop_commands = False
        # Optional measurement faults for isolated endpoint-tolerance tests.
        self.feedback_position_override = None
        self.feedback_positions = {}
        self.feedback_velocity_override = None
        self.status_pub = self.node.create_publisher(
            MotorControlStatus, ROOT + '/motor_control_status', qos_profile_sensor_data)
        self.hw_pub = self.node.create_publisher(HardwareStatus, ROOT + '/status', qos_profile_sensor_data)
        self.joint_pub = self.node.create_publisher(
            CompactJointState if compact else JointState,
            ROOT + ('/joint_states_compact' if compact else '/joint_states'), qos_profile_sensor_data)
        self.node.create_subscription(JointCommand, ROOT + '/joint_commands', self.stop, qos_profile_sensor_data)
        self.node.create_subscription(JointCommandMasked, ROOT + '/joint_commands_masked', self.mit, qos_profile_sensor_data)
        self.node.create_subscription(JointCommandV2, ROOT + '/joint_commands_v2', self.pos_vel, qos_profile_sensor_data)
        self.node.create_service(MotorControl, ROOT + '/motor_control', self.configure)
        self.node.create_timer(self.feedback_period, self.tick)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin)
        self.thread.start()

    def stop(self, message):
        self.stops.append(message)
        if message.mode != 3 or any(v != 0 for field in ('position', 'velocity', 'kp', 'kd', 'effort')
                                    for v in getattr(message, field)):
            self.errors.append('nonzero or non-DISABLE legacy frame')
        self.model.command_v1({'mode': message.mode, 'sequence': message.sequence}, time.monotonic())

    def mit(self, message):
        if self.drop_commands: return
        values = {key: getattr(message, key) for key in
                  ('sequence', 'mode', 'position', 'velocity', 'kp', 'kd', 'effort')}
        if message.active_joint_mask != MASK or any(
                values[field][i] != 0 for field in ('position', 'velocity', 'kp', 'kd', 'effort')
                for i in range(7) if not MASK & (1 << i)):
            self.errors.append('MIT mask or inactive fields')
            return
        code = self.model.command_v1(values, time.monotonic())
        if code == 0:
            # Protocol-v4 masked admission; unchanged v1 model checks all modes,
            # owner, sequence and finite fields before enabling only this mask.
            self.model.enabled_joint_mask = MASK
            self.model.selected_joint_mask = MASK
            self.model.speed = [.2] * 7
        self.record('MIT', message, code)

    def pos_vel(self, message):
        if self.drop_commands: return
        code = self.model.command_v2({key: getattr(message, key) for key in
            ('boot_id', 'control_epoch', 'source_id', 'lease_id', 'sequence', 'mode',
             'control_mode', 'active_joint_mask', 'position', 'velocity_limit')}, time.monotonic())
        if message.active_joint_mask != MASK:
            self.errors.append('POS_VEL mask')
        self.record('POS_VEL', message, code)

    def record(self, drive, message, code):
        self.frames.append((time.monotonic(), drive, message))
        if code:
            self.errors.append(f'{drive} rejected {code}')
        if self.model.enabled_joint_mask & ~MASK:
            self.errors.append('unselected motor enabled')

    def configure(self, request, response):
        reply = self.model.service({key: getattr(request, key) for key in
            ('action', 'operation_id', 'boot_id', 'expected_control_epoch', 'source_id',
             'active_joint_mask', 'control_mode', 'lease_id', 'disable_sequence')}, time.monotonic())
        for key, value in reply.items():
            setattr(response, key, value)
        return response

    def feedback_effort(self):
        return [0.] * len(self.feedback_indices)

    def tick(self):
        old = list(self.model.position)
        self.model.tick(time.monotonic())
        stamp = self.node.get_clock().now().to_msg()
        status = MotorControlStatus()
        for key, value in self.model.status().items():
            setattr(status, key, value)
        status.protocol_version = 4
        status.header.stamp = stamp
        now = time.monotonic()
        if now - self.last_control_status >= self.status_period:
            self.status_pub.publish(status)
            self.last_control_status = now
        hw = HardwareStatus()
        hw.header.stamp = stamp
        hw.mode = self.model.mode
        hw.active_joint_mask = 127
        hw.fault_code = self.model.fault_code
        hw.last_command_sequence = self.model.last_command_sequence
        self.hw_pub.publish(hw)
        joints = JointState()
        joints.header.stamp = stamp
        joints.name = self.feedback_names
        # Fixed ROS arrays may carry NumPy scalars; JointState requires Python floats.
        joints.position = [float(self.model.position[i]) for i in self.feedback_indices]
        joints.velocity = [float((self.model.position[i] - old[i]) / self.feedback_period) for i in self.feedback_indices]
        if self.feedback_position_override is not None:
            joints.position[0] = self.feedback_position_override
        for i, value in self.feedback_positions.items():
            joints.position[i] = value
        if self.feedback_velocity_override is not None:
            joints.velocity[0] = self.feedback_velocity_override
        joints.effort = self.feedback_effort()
        if self.compact:
            self.feedback_sequence = ((self.feedback_sequence + 1) & 0xffffffff) or 1
            self.joint_pub.publish(CompactJointState(
                stamp=stamp, format_version=1, boot_id=status.boot_id, control_epoch=status.control_epoch,
                sequence=self.feedback_sequence, last_command_sequence=hw.last_command_sequence,
                clock_generation=1, valid_joint_mask=127, age_ms=[1] * 7,
                position=list(joints.position), velocity=list(joints.velocity), effort=list(joints.effort)))
        else:
            self.joint_pub.publish(joints)

    def trigger(self, name):
        client = self.node.create_client(Trigger, '/microros_stm32h723_hardware/' + name)
        try:
            assert client.wait_for_service(timeout_sec=10), name
            response = result(client.call_async(Trigger.Request()))
            assert response.success, response.message
            return response.message
        finally:
            self.node.destroy_client(client)

    def close(self):
        self.executor.shutdown()
        self.thread.join(timeout=5)
        self.node.destroy_node()

    def reboot_fixture(self):
        # Model the explicit reset required by fault 11, not a soft fault clear.
        # Execute on the same executor as feedback/commands to avoid a race.
        def reboot():
            assert self.model.enabled_joint_mask == 0 and self.model.disabled_verified
            positions, boot = list(self.model.position), self.model.boot_id
            self.feedback_sequence = 0
            self.model = MotorControlSim(boot_id=boot + 1, supported_mask=127)
            self.model.position = positions
            now = time.monotonic()
            self.model.command_v1({'sequence': 40, 'mode': 3}, now - .02)
            self.model.tick(now)
        result(self.executor.create_task(reboot))


def description(drive):
    gains = Path(get_package_share_directory('microros_stm32h723_bridge')) / 'config/arm_gripper_mit_gains.yaml'
    params = dict(trajectory_drive_mode=drive, gains_file=str(gains), required_joint_mask=MASK,
                  command_topic=ROOT + '/joint_commands', state_topic=ROOT + '/joint_states',
                  status_topic=ROOT + '/status', gripper_position_scale=-.01,
                  pos_vel_velocity_limit=.2, state_timeout_ms=200)
    hardware = '<plugin>microros_stm32h723_bridge/MicroRosSystem</plugin>' + ''.join(
        f'<param name="{key}">{value}</param>' for key, value in params.items())
    joints = ''
    for name, low, high in [('joint1', -2.8, 2.8), (JOINTS[1], 0., .03)]:
        joints += f'''<joint name="{name}">
          <command_interface name="position"><param name="min">{low}</param><param name="max">{high}</param></command_interface>
          <command_interface name="effort"/><command_interface name="velocity"/>
          <state_interface name="position"/><state_interface name="velocity"/><state_interface name="effort"/>
        </joint>'''
    return f'<robot name="smoke"><ros2_control name="arm" type="system"><hardware>{hardware}</hardware>{joints}</ros2_control></robot>'


def terminate(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=3)


def main():
    rclpy.init()
    peer = Peer()
    processes, logs = [], []
    try:
        with tempfile.TemporaryDirectory(prefix='managed-jtc-') as tmp:
            for drive in ('MIT', 'POS_VEL', 'MIT'):
                index = len(processes)
                path = Path(tmp) / f'params-{index}.yaml'
                path.write_text(yaml.safe_dump({
                    'controller_manager': {'ros__parameters': {
                        'update_rate': 100, 'robot_description': description(drive),
                        'test_jtc': {'type': 'joint_trajectory_controller/JointTrajectoryController'}}},
                    'test_jtc': {'ros__parameters': {
                        'joints': JOINTS, 'command_interfaces': ['position', 'velocity'],
                        'state_interfaces': ['position', 'velocity'],
                        'constraints': {'goal_time': 2., 'stopped_velocity_tolerance': .03,
                                        'joint1': {'goal': .01}, JOINTS[1]: {'goal': .0001}}}}
                }))
                log = open(Path(tmp) / f'control-{index}.log', 'w+')
                logs.append(log)
                process = subprocess.Popen(['ros2', 'run', 'controller_manager', 'ros2_control_node',
                    '--ros-args', '--params-file', str(path)], stdout=log, stderr=subprocess.STDOUT,
                    start_new_session=True)
                processes.append(process)
                start = time.monotonic()
                wait_until(lambda: any(t > start and mode == drive for t, mode, _ in peer.frames),
                           20, 'managed hardware frames')
                runtime = json.loads(peer.trigger('trajectory_drive_status'))
                assert runtime['ready'] and runtime['drive_mode'] == drive and runtime['joint_mask'] == MASK
                assert int(runtime['boot_id']) == peer.model.boot_id
                assert runtime['control_epoch'] == peer.model.control_epoch
                assert runtime['lease_id'] == peer.model.lease_id
                if drive == 'POS_VEL':
                    assert int(runtime['source_id']) == peer.model.owner_source_id != 0
                else:
                    assert peer.model.owner_source_id == 0
                spawned = subprocess.run(['ros2', 'run', 'controller_manager', 'spawner', 'test_jtc',
                    '--controller-manager-timeout', '15'], stdout=log, stderr=subprocess.STDOUT, timeout=25)
                assert spawned.returncode == 0, 'JTC spawn failed'
                def guard(phase):
                    script = Path(__file__).resolve().parents[1] / 'scripts/trajectory_drive_guard.py'
                    checked = subprocess.run([sys.executable, str(script), phase, '--drive', drive,
                        '--mask', str(MASK), '--speed', '.2', '--prefix', ROOT, '--timeout', '5'],
                        capture_output=True, text=True, timeout=10)
                    assert checked.returncode == 0, checked.stdout + checked.stderr
                guard('ready')
                action = ActionClient(peer.node, FollowJointTrajectory, '/test_jtc/follow_joint_trajectory')
                assert action.wait_for_server(timeout_sec=10)

                def send(target):
                    goal = FollowJointTrajectory.Goal()
                    goal.trajectory.joint_names = JOINTS
                    point = JointTrajectoryPoint()
                    point.positions = target
                    point.velocities = [0., 0.]
                    point.time_from_start.sec = 2
                    goal.trajectory.points = [point]
                    handle = result(action.send_goal_async(goal))
                    assert handle.accepted
                    return handle

                stop_count = len(peer.stops)
                for target in [[-.1, .009], [-.2, .01]]:
                    handle = send(target)
                    completed = result(handle.get_result_async())
                    assert completed.result.error_code == 0, completed.result.error_string
                    assert abs(peer.model.position[0] - target[0]) <= .01
                    assert abs(peer.model.position[6] - target[1] / -.01) <= .01
                # More than the firmware communication-loss threshold: arrival
                # must keep publishing, owning and holding the final target.
                begin = time.monotonic()
                time.sleep(.8)
                frames = [(t, m) for t, mode, m in peer.frames if t >= begin and mode == drive]
                assert len(frames) >= 50, f'insufficient command cadence: {len(frames)}'
                gaps = [b[0] - a[0] for a, b in zip(frames, frames[1:])]
                assert max(gaps) < .1, f'command gap {max(gaps):.3f}s'
                assert len(peer.stops) == stop_count and peer.model.fault_code == 0
                assert peer.model.enabled_joint_mask == MASK
                peer.trigger('hold')
                time.sleep(.15)
                held = list(peer.model.position)
                send([.0, .008])  # Late/old JTC references cannot escape switch hold.
                time.sleep(.8)
                assert all(abs(peer.model.position[i] - held[i]) < .001 for i in (0, 6))
                runtime = json.loads(peer.trigger('trajectory_drive_status'))
                assert runtime['hold_for_switch'] and runtime['ready']
                guard('stationary')
                assert len(peer.stops) == stop_count and peer.model.fault_code == 0
                assert not peer.errors, peer.errors
                print(f'PASS {drive}: real JTC execution/retarget/arrival/switch HOLD; '
                      f'{len(frames)/.8:.1f} Hz, max gap {max(gaps)*1000:.1f} ms; mask=0x41', flush=True)
                if index >= 1:
                    # Abnormal interruption must yield firmware HOLD, never an
                    # implicit DISABLE. Later explicit stop remains possible.
                    peer.drop_commands = True  # Inject actual transport loss, not a healthy hold.
                    time.sleep(.7)
                    assert peer.model.mode == 0 and peer.model.enabled_joint_mask == MASK
                    assert peer.model.fault_code == 11 and len(peer.stops) == stop_count
                    runtime = json.loads(peer.trigger('trajectory_drive_status'))
                    assert runtime['motion_inhibited'] and not runtime['ready']
                    if drive == 'POS_VEL':
                        assert peer.model.lease_id == 0
                    print(f'PASS {drive} communication/lease loss: firmware HOLD retains mask, '
                          'runtime inhibited, no DISABLE', flush=True)
                peer.drop_commands = False
                peer.trigger('disable')
                wait_until(lambda: peer.model.disabled_verified and peer.model.enabled_joint_mask == 0,
                           label='explicit DISABLE proof')
                if index == 0:  # The deliberate communication fault remains latched.
                    guard('disabled')
                action.destroy()
                terminate(process)
                time.sleep(.3)
                if index == 1:
                    peer.reboot_fixture()
            assert not peer.errors, peer.errors
    except BaseException:
        for log in logs:
            log.flush()
            log.seek(0)
            print(log.read())
        raise
    finally:
        for process in reversed(processes):
            terminate(process)
        for log in logs:
            log.close()
        peer.close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
