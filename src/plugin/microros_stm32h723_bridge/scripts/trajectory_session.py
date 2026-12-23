#!/usr/bin/env python3
"""Per-user Jetson observer. Only the fixed read operations below are exposed."""
import argparse
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import socket
import stat
import struct
import subprocess
import sys
import time
from types import SimpleNamespace

CHECKS = ('disabled', 'preflight', 'stationary', 'ready')
READS = ('hardware', 'motor', 'runtime', 'controllers', 'components', 'interfaces')
ROOT = Path(__file__).resolve().parent
MAX_BYTES = 16384
IDLE = 180
# The startup script wraps status queries in a five-second process timeout.
# Reserve time for the Unix socket reply and CLI diagnostics, even on a cold
# start. Bound direct queries too so they cannot monopolize the observer.
QUERY_LIMIT = 4.5
REPLY_RESERVE = .5


def endpoint():
    # Never share observations across workspaces, transport profiles or upgrades.
    digest = hashlib.sha256(str(ROOT).encode())
    for name in ('ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'RMW_IMPLEMENTATION',
                 'FASTRTPS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI', 'ROS_DISCOVERY_SERVER'):
        digest.update(b'\0' + os.environ.get(name, '').encode())
    for path in (Path(__file__), ROOT / 'trajectory_drive_guard.py', ROOT / 'trajectory_services.py'):
        digest.update(path.read_bytes())
    directory = Path('/tmp') / f'rebotarm-observe-{os.getuid()}'
    directory.mkdir(mode=0o700, exist_ok=True)
    info = directory.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
        raise RuntimeError('unsafe observer socket directory')
    return directory / (digest.hexdigest()[:24] + '.sock')


def validate(operation):
    if isinstance(operation, str) and operation in READS:
        return
    if not isinstance(operation, list) or len(operation) != 4:
        raise ValueError('unknown observer operation')
    phase, drive, mask, speed = operation
    if (phase not in CHECKS or drive not in ('MIT', 'POS_VEL')
            or type(mask) is not int or not 0 < mask <= 127
            or type(speed) not in (float, int) or not math.isfinite(speed) or speed <= 0):
        raise ValueError('invalid drive check')


def send(stream, data):
    encoded = json.dumps(data, allow_nan=False, separators=(',', ':')).encode() + b'\n'
    if len(encoded) > MAX_BYTES:
        raise ValueError('oversize observer packet')
    stream.sendall(encoded)


def peer_uid(stream):
    return struct.unpack('3i', stream.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))[1]


def receive(stream):
    if peer_uid(stream) != os.getuid():
        raise PermissionError('wrong observer uid')
    with stream.makefile('rb') as reader:
        packet = reader.readline(MAX_BYTES + 1)
    if len(packet) > MAX_BYTES or not packet.endswith(b'\n'):
        raise ValueError('truncated observer packet')
    return json.loads(packet)


def request(operation, timeout=12):
    """Only retry socket discovery, never replay a submitted check."""
    validate(operation)
    path = endpoint()
    end = time.monotonic() + timeout
    connect_end = min(end, time.monotonic() + 3)
    child = None
    with socket.socket(socket.AF_UNIX) as stream:
        while True:
            stream.settimeout(max(.001, connect_end - time.monotonic()))
            try:
                stream.connect(str(path))
                break
            except (FileNotFoundError, ConnectionRefusedError):
                if time.monotonic() >= connect_end:
                    raise RuntimeError('trajectory observer startup timed out')
                if child is None:
                    child = subprocess.Popen(
                        [sys.executable, str(Path(__file__).resolve()), 'serve'],
                        stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                        start_new_session=True, close_fds=True)
                time.sleep(.03)
        stream.settimeout(max(.001, end - time.monotonic()))
        send(stream, [operation, end])
        result = receive(stream)
    if time.monotonic() >= end or time.monotonic() - result['at'] >= .5:
        raise RuntimeError('observer reply expired')
    if 'error' in result:
        raise RuntimeError(result['error'])
    return result['value']


def fresh(stamp, now, previous):
    return (stamp > max(previous, 0) and -50_000_000 <= now - stamp < 500_000_000)


class Observer:
    def __init__(self):
        import rclpy
        from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, ListHardwareInterfaces
        from microros_stm32h723_bridge.msg import MotorControlStatus, HardwareStatus
        from std_srvs.srv import Trigger
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        self.ros = rclpy
        self.node = rclpy.create_node('trajectory_session_observer')
        self.runtime_client = self.node.create_client(
            Trigger, '/microros_stm32h723_hardware/trajectory_drive_status')
        self.controllers = self.node.create_client(ListControllers, '/controller_manager/list_controllers')
        self.components = self.node.create_client(ListHardwareComponents, '/controller_manager/list_hardware_components')
        self.interfaces = self.node.create_client(ListHardwareInterfaces, '/controller_manager/list_hardware_interfaces')
        self.callbacks = {}
        self.temporary = []
        self.stamps = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for kind, topic in [(HardwareStatus, '/stm32/status'), (MotorControlStatus, '/stm32/motor_control_status')]:
            self.node.create_subscription(kind, topic, lambda msg, key=topic: self.accept(key, msg), qos)

    def accept(self, topic, msg):
        stamp = msg.header.stamp
        ns = stamp.sec * 10**9 + stamp.nanosec
        if topic not in self.callbacks or not 0 <= stamp.nanosec < 10**9:
            return
        # Depth one. Discard the first callback (potential idle backlog) and
        # require a later source stamp even if the device stopped publishing.
        first = topic not in self.stamps
        if fresh(ns, self.node.get_clock().now().nanoseconds, self.stamps.get(topic, 0)):
            self.stamps[topic] = ns
            if not first:
                self.callbacks[topic](msg)

    def subscribe(self, kind, topic, callback, qos):
        if topic == '/stm32/motor_control_status':
            self.callbacks[topic] = callback
        else:
            # No idle command subscribers that could fake an MCU listener.
            self.temporary.append(self.node.create_subscription(kind, topic, callback, qos))

    def query(self, client, end, budget):
        from trajectory_services import read_service

        now = time.monotonic()
        deadline = min(end - REPLY_RESERVE, now + QUERY_LIMIT)
        if deadline <= now:
            raise RuntimeError(f'{client.srv_name} observer deadline before discovery; no request sent')
        return read_service(self.ros, self.node, client, deadline, response_budget=budget)

    def check(self, operation, end):
        validate(operation)
        if not math.isfinite(end) or not 0 < end - time.monotonic() <= 12:
            raise RuntimeError('observer request expired')
        try:
            if operation == 'runtime':
                reply = self.query(self.runtime_client, end, .5)
                if not reply.success:
                    raise RuntimeError('trajectory_drive_status rejected: ' + reply.message)
                return json.loads(reply.message)
            if operation == 'controllers':
                reply = self.query(self.controllers, end, 2)
                return [[c.name, c.type, c.state] for c in reply.controller]
            if operation == 'components':
                reply = self.query(self.components, end, 2)
                return [[c.name, 'label=' + c.state.label] for c in reply.component]
            if operation == 'interfaces':
                reply = self.query(self.interfaces, end, 2)
                return [[i.name, '[available]' if i.is_available else '[unavailable]',
                         '[claimed]' if i.is_claimed else '[unclaimed]'] for i in reply.command_interfaces]
            if operation in ('hardware', 'motor'):
                from rosidl_runtime_py.convert import message_to_ordereddict
                topic = '/stm32/status' if operation == 'hardware' else '/stm32/motor_control_status'
                messages = []
                self.callbacks[topic] = messages.append
                until = min(end, time.monotonic() + 3)
                while self.ros.ok() and time.monotonic() < until:
                    self.ros.spin_once(self.node, timeout_sec=.02)
                    if messages:
                        return message_to_ordereddict(messages[-1])
                raise RuntimeError(f'{topic}: no fresh progressing feedback')
            import trajectory_drive_guard
            phase, drive, mask, speed = operation
            args = SimpleNamespace(phase=phase, drive=drive, mask=mask, speed=speed,
                                   prefix='/stm32', timeout=min(8., end - time.monotonic()))
            return trajectory_drive_guard.verify(args, self.node, monitor=self)
        finally:
            self.callbacks.clear()
            self.stamps.clear()
            while self.temporary:
                self.node.destroy_subscription(self.temporary.pop())


def serve():
    path = endpoint()
    with path.with_suffix('.lock').open('a') as lock, socket.socket(socket.AF_UNIX) as listener:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return
        os.environ['OPENBLAS_NUM_THREADS'] = '1'
        import rclpy
        rclpy.init(args=[])
        observer = Observer()
        try:
            path.unlink(missing_ok=True)
            listener.bind(str(path))
            listener.listen(4)
            listener.settimeout(IDLE)
            while rclpy.ok():
                try:
                    stream, _ = listener.accept()
                except socket.timeout:
                    break
                with stream:
                    stream.settimeout(1)
                    try:
                        operation, end = receive(stream)
                        send(stream, dict(value=observer.check(operation, end), at=time.monotonic()))
                    except (Exception, SystemExit) as exc:
                        try:
                            send(stream, dict(error=str(exc)[:2048], at=time.monotonic()))
                        except OSError:
                            pass
        finally:
            path.unlink(missing_ok=True)
            observer.node.destroy_node()
            rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('serve',) + CHECKS + READS)
    parser.add_argument('--drive')
    parser.add_argument('--mask', type=lambda s: int(s, 0))
    parser.add_argument('--speed', type=float)
    args = parser.parse_args()
    op = args.operation
    if op == 'serve':
        serve()
    elif op == 'hardware':
        sample = request(op, 5)
        for key in ('mode', 'fault_code', 'active_joint_mask', 'last_command_sequence'):
            print(f'{key}: {sample[key]}')
        for key in ('sec', 'nanosec'):
            print(f'    {key}: {sample["header"]["stamp"][key]}')
    elif op in ('controllers', 'components', 'interfaces'):
        for row in request(op, 5):
            print(*row)
    elif op in CHECKS:
        print(request([op, args.drive, args.mask, args.speed]))
    else:
        print(json.dumps(request(op)))


if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        sys.exit(f'Trajectory observer: {error}')
