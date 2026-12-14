"""Calibration Action integration. No MCU, camera, real owner or robot commands."""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import sqlite3
import subprocess
import sys
import tempfile
import time
import unittest

from action_msgs.msg import GoalStatus
from microros_stm32h723_bridge.msg import MotorControlStatus
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rebotarm_interfaces.action import RunTask
from rebotarm_interfaces.srv import ManageTask
from sensor_msgs.msg import JointState


def require_isolation():
    if os.environ.get('ROS_DOMAIN_ID') != '195' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Calibration fixture requires local-only domain 195')


def sample_stub():
    """A non-ROS sampling subprocess with the same argument and result contracts."""
    require_isolation()
    parser = argparse.ArgumentParser()
    for name in ('owner-socket', 'config', 'origin', 'seed-dataset', 'urdf', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    parser.add_argument('--armed', action='store_true', required=True)
    args = parser.parse_args()
    home = Path.home()
    plan = home / 'plans' / 'demo'
    assert args.owner_socket == plan / 'owner.sock'
    assert args.config == plan / 'config.json'
    assert args.origin == plan / 'origin.json'
    assert args.seed_dataset == plan / 'seed.json'
    assert args.urdf == plan / 'robot.urdf'
    assert args.output.parent == home / '.local/state/rebotarm/domain-195/runs'
    if args.output.name == 'journal-failure':
        # The child may beat the cancellation signal. Even a validated result
        # must not turn a failed sampling checkpoint into success.
        (args.output / 'result.json').write_text('{"validated":true}')
        return
    signal.signal(signal.SIGINT, lambda *_: sys.exit(130))
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as peer:
        peer.settimeout(15.)
        peer.connect(str(args.owner_socket))
        peer.sendall(args.output.name.encode())
        result = peer.recv(1)
        assert result in (b'0', b'1')
        with (args.output / 'result.json').open('x') as file:
            json.dump(dict(validated=result == b'1'), file)


class CalibrationActionTest(unittest.TestCase):
    def setUp(self):
        require_isolation()
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.home = Path(temp.name)
        self.plan = self.home / 'plans' / 'demo'
        self.plan.mkdir(parents=True)
        self.state_dir = self.home / '.local/state/rebotarm/domain-195'
        for name in ('config.json', 'origin.json', 'seed.json', 'robot.urdf'):
            (self.plan / name).write_text('{}')
        # Redirect only the child's ament lookup for the sampling executable.
        # Deliberately provide no motor owner executable at this test prefix.
        prefix = self.home / 'fixture'
        resource = prefix / 'share/ament_index/resource_index/packages/rebotarm_calibration'
        resource.parent.mkdir(parents=True)
        resource.touch()
        client = prefix / 'lib/rebotarm_calibration/run.py'
        client.parent.mkdir(parents=True)
        client.write_text(Path(__file__).read_text())
        self.env = dict(os.environ, HOME=str(self.home),
                        AMENT_PREFIX_PATH=str(prefix) + ':' + os.environ['AMENT_PREFIX_PATH'])

        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node('calibration_fixture')
        self.addCleanup(self.node.destroy_node)
        self.motion = self.node.create_publisher(
            MotorControlStatus, '/stm32/motor_control_status', qos_profile_sensor_data)
        self.joints = self.node.create_publisher(
            JointState, '/stm32/joint_states', qos_profile_sensor_data)
        self.action = ActionClient(self.node, RunTask, '/rebotarm/runtime/run')
        self.addCleanup(self.action.destroy)
        self.manage = self.node.create_client(ManageTask, '/rebotarm/runtime/manage')
        self.launch()

    def launch(self):
        self.runtime = subprocess.Popen(
            [sys.argv[1], '--ros-args', '-p', 'profile:=calibration',
             '-p', 'plans:=' + str(self.plan.parent)], env=self.env)
        self.addCleanup(self.stop, self.runtime)
        self.assertTrue(self.manage.wait_for_service(timeout_sec=10.))
        self.assertTrue(self.action.wait_for_server(timeout_sec=10.))
        self.until(lambda: self.joints.get_subscription_count() and self.motion.get_subscription_count())

    @staticmethod
    def stop(runtime):
        if runtime.poll() is None:
            runtime.send_signal(signal.SIGINT)
            runtime.wait(timeout=6)

    def until(self, condition, timeout=5.):
        deadline = time.monotonic() + timeout
        while not condition():
            self.assertLess(time.monotonic(), deadline, 'Timeout waiting for runtime')
            rclpy.spin_once(self.node, timeout_sec=.04)

    def resolve(self, future):
        self.until(future.done)
        return future.result()

    def submit(self, identifier, confirmation='ARMED'):
        goal = RunTask.Goal(command_id=identifier, kind='calibrate',
                            plan='demo', confirmation=confirmation)
        return self.resolve(self.action.send_goal_async(goal))

    def observe(self):
        reply = self.resolve(self.manage.call_async(ManageTask.Request(operation='observe')))
        self.assertTrue(reply.success)
        return reply.state

    def sample(self, *, disabled=False, stale=False, moving=False, duplicate=False,
               malformed=False, stamped_ns=None, **overrides):
        status = MotorControlStatus(protocol_version=4, boot_id=17, control_epoch=8,
                                    mode=3 if disabled else 0, disabled_verified=disabled,
                                    owner_source_id=0 if disabled else 22,
                                    lease_id=0 if disabled else 14,
                                    selected_joint_mask=0 if disabled else 63,
                                    enabled_joint_mask=0 if disabled else 63, verified_joint_mask=127,
                                    control_modes=[2] * 7)
        for name, value in overrides.items():
            setattr(status, name, value)
        joint = JointState(name=[f'joint{i}' for i in range(1, 7)], position=[0.] * 6,
                           velocity=[.1 if moving else 0.] * 6)
        if duplicate:
            joint.name.append('joint1')
            joint.position.append(0.)
            joint.velocity.append(.5)
        stamp = self.node.get_clock().now().to_msg()
        if stamped_ns is not None:
            stamp.sec, stamp.nanosec = divmod(stamped_ns, 1_000_000_000)
        if malformed:
            stamp.sec = -1
        if stale:
            stamp.sec -= 2
        status.header.stamp = joint.header.stamp = stamp
        self.motion.publish(status)
        self.joints.publish(joint)
        time.sleep(.045)

    def blocked(self, **overrides):
        for _ in range(6):
            self.sample(**overrides)
        state = self.observe()
        self.assertTrue(state.busy and not state.terminal, str(state))
        self.assertTrue((self.state_dir / 'pending').exists())

    def connect(self, identifier):
        handle = self.submit(identifier)
        self.assertTrue(handle.accepted)
        channel, _ = self.owner.accept()
        self.addCleanup(channel.close)
        channel.settimeout(5.)
        self.assertEqual(channel.recv(64).decode(), identifier)
        return handle, channel

    def finish(self, handle, phase, status, *, disabled):
        result = handle.get_result_async()
        for _ in range(30):
            self.sample(disabled=disabled)
            rclpy.spin_once(self.node, timeout_sec=.01)
            if result.done():
                break
        response = self.resolve(result)
        self.assertEqual(response.status, status)
        self.assertEqual(response.result.state.phase, phase)
        self.assertTrue(response.result.state.terminal)
        self.assertFalse((self.state_dir / 'pending').exists())

    def test_lifecycle(self):
        owner_path = self.plan / 'owner.sock'
        self.assertFalse(self.submit('no-owner').accepted)
        self.assertFalse(owner_path.exists())
        self.assertFalse((self.state_dir / 'pending').exists())
        self.assertFalse(any(self.state_dir.joinpath('runs').iterdir()))
        self.owner = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.addCleanup(self.owner.close)
        self.owner.settimeout(6.)
        self.owner.bind(str(owner_path))
        self.owner.listen()
        self.assertFalse(self.submit('missing-confirmation', '').accepted)

        handle, channel = self.connect('success')
        self.blocked()  # Fresh HOLD before worker exit is not proof of completion.
        pre_exit = self.node.get_clock().now().nanoseconds - 4_000_000
        channel.sendall(b'1')
        self.until(lambda: self.observe().stage == 'verifying_stop')
        self.assertFalse(self.submit('overlap').accepted)
        for i in range(6):
            self.sample(stamped_ns=pre_exit + i * 100_000)
        self.assertTrue(self.observe().busy)
        self.blocked(malformed=True)
        self.blocked(stale=True)
        self.blocked(moving=True)
        self.blocked(duplicate=True)
        self.blocked(fault_code=1)
        self.blocked(owner_source_id=0)
        self.blocked(verified_joint_mask=31)
        self.blocked(control_modes=[2, 2, 2, 2, 2, 1, 2])
        for i in range(8):
            self.sample(lease_id=14 + i % 2)
        self.assertTrue(self.observe().busy)
        self.finish(handle, 'succeeded', GoalStatus.STATUS_SUCCEEDED, disabled=False)
        self.assertFalse(self.submit('success').accepted)

        handle, channel = self.connect('failed-validation')
        channel.sendall(b'0')
        self.until(lambda: self.observe().stage == 'verifying_stop')
        self.blocked(disabled=True, disabled_verified=False)
        self.finish(handle, 'failed', GoalStatus.STATUS_ABORTED, disabled=True)

        handle, channel = self.connect('cancel')
        self.assertTrue(self.resolve(handle.cancel_goal_async()).goals_canceling)
        self.until(lambda: self.observe().stage == 'verifying_stop')
        self.blocked(disabled=True, enabled_joint_mask=1)
        self.finish(handle, 'canceled', GoalStatus.STATUS_CANCELED, disabled=True)

        # Fail just the post-launch write, not admission or the stop journal.
        with sqlite3.connect(self.state_dir / 'tasks.db') as db:
            db.execute("""CREATE TRIGGER fail_sampling BEFORE INSERT ON events
                          WHEN NEW.id='journal-failure' AND NEW.stage='sampling'
                          BEGIN SELECT RAISE(ABORT,'fixture'); END""")
        handle = self.submit('journal-failure')
        self.assertTrue(handle.accepted)
        self.until(lambda: self.observe().stage == 'verifying_stop')
        self.blocked(stale=True)
        self.finish(handle, 'failed', GoalStatus.STATUS_ABORTED, disabled=True)

        _, channel = self.connect('interrupted')
        channel.sendall(b'1')
        self.until(lambda: self.observe().stage == 'verifying_stop')
        self.stop(self.runtime)
        self.assertEqual(self.runtime.returncode, 0)
        self.until(lambda: not self.manage.service_is_ready())
        self.launch()
        self.assertEqual(self.observe().phase, 'uncertain')
        self.assertFalse(self.submit('new-before-resolution').accepted)
        self.assertTrue((self.state_dir / 'pending').exists())
        self.owner.settimeout(.3)
        with self.assertRaises(socket.timeout):
            self.owner.accept()


if __name__ == '__main__':
    if Path(sys.argv[0]).name == 'run.py':
        sample_stub()
    else:
        unittest.main(argv=[sys.argv[0]], verbosity=2)
