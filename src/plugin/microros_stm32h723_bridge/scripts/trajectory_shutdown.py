#!/usr/bin/env python3
"""Drain one already-disabled managed trajectory profile before its owner stops launch."""

import argparse
import json
import os
from pathlib import Path
import sys
import time
from typing import NamedTuple


PACKAGE = 'microros_stm32h723_bridge'
PLUGIN = '/microros_stm32h723_hardware'
MANAGER = '/controller_manager'
PROFILES = {'trajectory_mit.launch.py': 'MIT', 'trajectory_pos_vel.launch.py': 'POS_VEL'}
HARDWARE = 'Stm32H723ArmSystem'
UNCONFIGURED, INACTIVE, ACTIVE = 1, 2, 3
JTC = 'joint_trajectory_controller/JointTrajectoryController'
CONTROLLERS = {
    'arm_trajectory_controller': JTC,
    'gripper_trajectory_controller': JTC,
    'gravity_compensation_controller': PACKAGE + '/GravityCompensationController',
    'arm_teleop_controller': 'position_controllers/JointGroupPositionController',
    'joint4_calibration_controller': PACKAGE + '/Joint4CalibrationController',
    'vla_position_controller': PACKAGE + '/VlaPositionController',
    'joint_state_broadcaster': 'joint_state_broadcaster/JointStateBroadcaster',
}


GRAVITY_ID_CONTROLLERS = {
    'gravity_id_arm_controller': JTC,
    'gravity_id_gripper_controller': JTC,
    'gravity_identification_controller': PACKAGE + '/GravityIdentificationController',
    'joint_state_broadcaster': CONTROLLERS['joint_state_broadcaster'],
}


POS_VEL_GRAVITY_CONTROLLERS = {
    **GRAVITY_ID_CONTROLLERS,
    'gravity_identification_controller': PACKAGE + '/PosVelGravityIdentificationController',
}


def check_pos_vel_gravity(controllers, *, active):
    """Used before acquiring a lease, after group activation and before homing."""
    expected = POS_VEL_GRAVITY_CONTROLLERS
    claims = {
        'gravity_id_arm_controller': {f'joint{j}/{field}' for j in range(1, 7)
                                      for field in ('position', 'velocity')},
        'gravity_id_gripper_controller': {'gripper_finger_left_joint/position',
                                          'gripper_finger_left_joint/velocity'},
    }
    if len(controllers) != len(expected) or {c.name for c in controllers} != set(expected):
        raise RuntimeError('unexpected POS_VEL gravity controller group')
    for c in controllers:
        required = claims.get(c.name, set()) if active else set()
        if (c.type != expected[c.name] or c.state != ('active' if active else 'inactive') or
                len(c.claimed_interfaces) != len(required) or set(c.claimed_interfaces) != required):
            raise RuntimeError(f'invalid POS_VEL gravity controller type, state or claims: {c.name}')


def manager_identity(pid, proc=Path('/proc')):
    """Bind a PID to an installed manager and its profile launch, including start times."""
    manager = proc / str(pid)
    if pid <= 1 or os.readlink(manager / 'exe') != '/opt/ros/humble/lib/controller_manager/ros2_control_node':
        raise RuntimeError(f'not a local Humble controller manager PID {pid}')

    def identify(path):
        env = (path / 'environ').read_bytes().split(b'\0')
        domains = [v.split(b'=', 1)[1] for v in env if v.startswith(b'ROS_DOMAIN_ID=')]
        if (path.stat().st_uid != os.geteuid() or
                (domains or [b'0']) != [os.environ.get('ROS_DOMAIN_ID', '0').encode()]):
            raise RuntimeError(f'unexpected UID or ROS domain for PID {path.name}')
        # /proc/PID/stat fields 4 (PPID) and 22 (starttime) follow a parenthesized comm.
        fields = (path / 'stat').read_text().rsplit(')', 1)[1].split()
        return int(fields[1]), int(fields[19])

    parent_pid, start = identify(manager)
    parent = proc / str(parent_pid)
    _, parent_start = identify(parent)
    command = (parent / 'cmdline').read_text().split('\0')
    if command[0] == '/usr/bin/python3':
        command = command[1:]
    if (command[:3] != ['/opt/ros/humble/bin/ros2', 'launch', PACKAGE] or
            len(command) < 4 or command[3] not in PROFILES):
        raise RuntimeError(f'PID {pid} has no managed trajectory profile parent')
    return PROFILES[command[3]], start, parent_pid, parent_start


class DisabledProof:
    """One uninterrupted, explicitly acknowledged stop across all controller changes."""

    def __init__(self):
        self.identity = None
        self.sequence = None
        self.stamps = {}
        self.received = {}
        self.counts = {'hardware': 0, 'motor': 0}
        self.error = None

    def receive(self, topic, status):
        if self.error:
            return
        now = time.monotonic()
        stamp = status.header.stamp
        ns = stamp.sec * 10**9 + stamp.nanosec
        sequence = status.last_command_sequence
        if status.mode == 3 and not status.fault_code and not sequence:
            self.error = (f'{topic} DISABLE sequence=0，尚无本次启动的关闭回执。'
                          '请确认机械臂已支撑、夹爪可释放后明确关闭输出')
        elif status.mode != 3 or status.fault_code or self.sequence not in (None, sequence):
            self.error = (f'{topic} lost DISABLE: mode={status.mode} fault={status.fault_code} '
                          f'sequence={sequence} expected={self.sequence}')
        elif not 0 <= stamp.nanosec < 10**9 or ns <= self.stamps.get(topic, 0):
            self.error = f'{topic} source timestamp invalid or not advancing'
        elif not -50_000_000 <= time.time_ns() - ns < 500_000_000:
            self.error = f'{topic} source timestamp stale or ahead of ROS host'
        elif now - self.received.get(topic, now) > .5:
            self.error = f'{topic} feedback interrupted'
        elif topic == 'motor':
            identity = (str(status.boot_id), status.control_epoch)
            if (status.protocol_version < 4 or not status.boot_id or not status.control_epoch or
                    self.identity not in (None, identity) or not status.disabled_verified or
                    status.enabled_joint_mask or status.lease_id or status.switching or
                    status.operation_state == 1):
                self.error = (f'invalid global DISABLE proof: boot/epoch={identity} '
                              f'expected={self.identity} verified={status.disabled_verified} '
                              f'enabled={status.enabled_joint_mask} lease={status.lease_id} '
                              f'switching={status.switching} operation={status.operation_state}')
            self.identity = identity
        self.sequence = sequence
        self.stamps[topic] = ns
        self.received[topic] = now
        self.counts[topic] += 1

    def check(self):
        if self.error:
            raise RuntimeError(self.error)
        for topic, count in self.counts.items():
            if (count < 3 or time.monotonic() - self.received[topic] >= .5 or
                    not -50_000_000 <= time.time_ns() - self.stamps[topic] < 500_000_000):
                raise RuntimeError(f'missing stable fresh DISABLE feedback on {topic}')


def check_graph(names, *, discovering=False):
    complete = True
    for expected in (MANAGER, PLUGIN):
        matches = [ns for name, ns in names if name == expected[1:]]
        if not matches and discovering:
            complete = False
        elif matches != ['/']:
            raise RuntimeError(f'ambiguous or missing {expected}: namespaces={matches}')
    return complete


def reset_inhibited(runtime, identity):
    """A reboot invalidates a bound session. An epoch change alone never qualifies."""
    boot = runtime.get('boot_id')
    epoch = runtime.get('control_epoch')
    return (isinstance(boot, str) and 0 < len(boot) <= 20 and boot.isascii() and
            boot.isdecimal() and boot[0] != '0' and int(boot) < 2**64 and
            type(epoch) is int and 0 < epoch < 2**32 and boot != identity[0] and
            runtime.get('motion_inhibited') is True and runtime.get('ready') is False)


def effective_drive(launch_drive, runtime):
    """Launch authenticates the process. Only a resident runtime can change profile."""
    if 'resident_switch' not in runtime:
        return launch_drive
    if (runtime['resident_switch'] is not True or runtime.get('launch_drive_mode') != launch_drive or
            type(runtime.get('prepared')) is not bool or runtime.get('drive_mode') not in PROFILES.values()):
        raise RuntimeError('invalid resident profile or launch identity')
    return runtime['drive_mode']


class DrainSession(NamedTuple):
    firmware: tuple
    active: bool
    mask: int
    drive: str
    lifecycle: int
    retired_hold_sequence: int
    retired_gravity_sequence: int


def check_snapshot(pid, drive, identity, runtime, components, controllers, *, recover_reset=False):
    drive = effective_drive(drive, runtime)
    if (runtime.get('schema_version') != 1 or runtime.get('managed') is not True or
            runtime.get('manager_pid') != pid or runtime.get('drive_mode') != drive or
            runtime.get('joint_mask') not in (63, 127)):
        raise RuntimeError(f'unexpected managed drive for PID {pid} profile {drive}')
    if len(components) != 1:
        raise RuntimeError(f'expected one managed hardware component, got {len(components)}')
    component = components[0]
    if (component.name != HARDWARE or component.type != 'system' or
            component.class_type != PACKAGE + '/MicroRosSystem'):
        raise RuntimeError(f'unexpected hardware {component.name} {component.type} {component.class_type}')
    firmware = (runtime.get('boot_id'), runtime.get('control_epoch'))
    state = component.state
    label = getattr(state, 'label', '')
    active = runtime.get('active')
    rebooted = reset_inhibited(runtime, identity)
    # read() ERROR can leave the old plugin's active bit set while Humble moves
    # the hardware to UNCONFIGURED. Only the old controllers may be released.
    reset_cleanup = (recover_reset and rebooted
                     and (state.id, label) in ((UNCONFIGURED, 'unconfigured'), (INACTIVE, 'inactive'))
                     and active is True and runtime.get('prepared') is False)
    retired_hold_sequence = 0
    if reset_cleanup and runtime.get('hold_for_switch') is not False:
        # A hold requested before read() failed remains latched until activation.
        # Never clear it. Only a previously acknowledged, now inhibited resident
        # stream with a frozen publication counter can be released this way.
        seq = runtime.get('last_publish_seq')
        if (runtime.get('hold_for_switch') is not True or runtime.get('resident_switch') is not True or
                runtime.get('first_mit_ack') is not (drive == 'MIT') or
                runtime.get('first_pos_vel_ack') is not (drive == 'POS_VEL') or
                type(seq) is not int or not 0 < seq < 2**32):
            raise RuntimeError('cannot verify inhibited hold after reboot; preserve manager')
        retired_hold_sequence = seq
    hint = ('，STM32 已重启，请确认支撑和夹爪可释放后选择“强制退出并恢复初始状态”'
            if rebooted and not recover_reset else '')
    if not reset_cleanup and (state.id not in (INACTIVE, ACTIVE) or active is not (state.id == ACTIVE)):
        raise RuntimeError(f'hardware {label}({state.id}){hint}: active={active} '
                           f'inhibited={runtime.get("motion_inhibited")} ready={runtime.get("ready")} '
                           f'boot={firmware[0]}->{identity[0]} recover_reset={recover_reset}')
    # Activation may have failed before the hardware plugin bound a firmware session.
    unbound = firmware == ('0', 0) and not active
    if firmware != identity and not unbound and not (recover_reset and rebooted):
        raise RuntimeError(f'plugin firmware {firmware} differs from DISABLE proof {identity}{hint}')
    allowed_active = {'joint_state_broadcaster', 'arm_trajectory_controller', 'gripper_trajectory_controller'}
    if drive == 'MIT':
        allowed_active.add('gravity_compensation_controller')
    preset = runtime.get('identification', 'none')
    pos_vel_gravity = preset == 'gravity_pos_vel'
    if preset != 'none' and not (
            (preset in ('gravity', 'friction') and drive == 'MIT') or
            (pos_vel_gravity and drive == 'POS_VEL' and runtime.get('launch_drive_mode') == drive and
             runtime.get('gravity_profiles_version') == 1 and runtime.get('prepared') is False)):
        raise RuntimeError('invalid identification drive')
    expected = CONTROLLERS
    retired_gravity_sequence = 0
    if preset == 'gravity' or pos_vel_gravity:
        if runtime['joint_mask'] != 127:
            raise RuntimeError('gravity identification requires all seven axes')
        expected = POS_VEL_GRAVITY_CONTROLLERS if pos_vel_gravity else GRAVITY_ID_CONTROLLERS
        allowed_active = set(expected)
        if firmware != identity and not unbound:
            seq = runtime.get('last_publish_seq')
            if (not reset_cleanup or runtime.get('resident_switch') is not True or
                    runtime.get('first_mit_ack') is not (not pos_vel_gravity) or
                    runtime.get('first_pos_vel_ack') is not pos_vel_gravity or
                    type(runtime.get('lease_id')) is not int or
                    (not 0 < runtime['lease_id'] < 2**32 if pos_vel_gravity else runtime['lease_id'] != 0) or
                    type(seq) is not int or not 0 < seq < 2**32):
                raise RuntimeError('cannot verify retired gravity group; preserve manager')
            retired_gravity_sequence = seq
    states = {}
    for entry in controllers:
        name = entry.name
        if (name in states or name not in expected or entry.type != expected[name] or
                entry.state not in ('active', 'inactive', 'unconfigured') or
                (name == 'gripper_trajectory_controller' and runtime['joint_mask'] != 127) or
                (entry.state == 'active' and (name not in allowed_active or not runtime['active']))):
            raise RuntimeError(f'unexpected controller {name} type={entry.type} state={entry.state}')
        states[name] = entry.state
    if pos_vel_gravity and 'active' in states.values():
        check_pos_vel_gravity(controllers, active=True)
    if retired_gravity_sequence and 'active' in states.values() and (
            set(states) != set(expected) or set(states.values()) != {'active'}):
        raise RuntimeError('only the entire active gravity group may release after reset')
    return DrainSession(firmware, active, runtime['joint_mask'], drive, state.id,
                        retired_hold_sequence, retired_gravity_sequence), states


def drain(peer, *, before=None):
    """Each postcondition also serves as the precondition for the next call."""
    session, states = peer.snapshot()
    if before:
        before(peer.runtime, states)
    order = [name for name in {**GRAVITY_ID_CONTROLLERS, **CONTROLLERS} if name in states and
             name != 'joint_state_broadcaster']
    if 'joint_state_broadcaster' in states:
        order.append('joint_state_broadcaster')
    active = [name for name in order if states[name] == 'active']

    def confirm():
        observed, actual = peer.snapshot()
        if observed != session:
            raise RuntimeError(f'changed hardware session: expected={session} got={observed}')
        if actual != states:
            raise RuntimeError(f'unexpected controllers: expected={states} got={actual}')

    if session.retired_hold_sequence:
        confirm()
        print(f'已核验旧会话保持锁存且禁止运动，发布序列未变化 '
              f'(last_publish_seq={session.retired_hold_sequence})', flush=True)
    elif session.retired_gravity_sequence:
        confirm()

    if active:
        if session.lifecycle == UNCONFIGURED:
            # Humble checks availability even for interfaces being released.
            # Configure only, never activate, and re-prove the old session first.
            peer.configure_for_release()
            session = session._replace(lifecycle=INACTIVE)
            confirm()
        if session.retired_gravity_sequence:
            peer.prepare_gravity_release(session)
            confirm()
        peer.deactivate(active)
        states.update(dict.fromkeys(active, 'inactive'))
        confirm()
    for name in order:
        peer.unload(name)
        del states[name]
        confirm()
    return order


class RosPeer:
    def __init__(self, node, pid, process, *, recover_reset=False, extra_clients=()):
        import rclpy
        # The desktop imports only the identity checks by absolute filename.
        # Keep the ROS service dependencies local to this executable.
        from trajectory_services import wait_service
        from controller_manager_msgs.srv import (
            ListControllers, ListHardwareComponents, SwitchController, UnloadController)
        from microros_stm32h723_bridge.msg import HardwareStatus, MotorControlStatus
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_srvs.srv import Trigger

        self.ros = rclpy
        self.node = node
        self.pid = pid
        self.process = process
        self.recover_reset = recover_reset
        self.proof = DisabledProof()
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(HardwareStatus, '/stm32/status',
                                 lambda msg: self.proof.receive('hardware', msg), qos)
        node.create_subscription(MotorControlStatus, '/stm32/motor_control_status',
                                 lambda msg: self.proof.receive('motor', msg), qos)
        self.status = node.create_client(Trigger, PLUGIN + '/trajectory_drive_status')
        self.components = node.create_client(ListHardwareComponents, MANAGER + '/list_hardware_components')
        self.controllers = node.create_client(ListControllers, MANAGER + '/list_controllers')
        self.switch = node.create_client(SwitchController, MANAGER + '/switch_controller')
        self.remove = node.create_client(UnloadController, MANAGER + '/unload_controller')
        if recover_reset:
            from controller_manager_msgs.srv import SetHardwareComponentState
            self.transition = node.create_client(
                SetHardwareComponentState, MANAGER + '/set_hardware_component_state')
            extra_clients = (*extra_clients, self.transition)
        deadline = time.monotonic() + 4.
        for client in (self.status, self.components, self.controllers, self.switch, self.remove, *extra_clients):
            wait_service(rclpy, client, deadline)

        self.discover_feedback(deadline)

    def discover_feedback(self, deadline):
        # A matched Manager does not imply that the two independent publishers
        # have matched. Discover them within the same initial discovery budget,
        # before starting the short proof window used for every mutation.
        graph_ready = False
        while self.ros.ok() and time.monotonic() < deadline:
            graph_ready = check_graph(self.node.get_node_names_and_namespaces(),
                                      discovering=not graph_ready)
            if self.proof.error:
                raise RuntimeError(self.proof.error)
            if graph_ready and all(self.proof.counts.values()):
                return
            self.ros.spin_once(self.node, timeout_sec=min(.03, max(0., deadline-time.monotonic())))
        raise RuntimeError(f'managed discovery incomplete: graph={graph_ready} '
                           f'DISABLE samples={self.proof.counts}')

    def call(self, client, request=None):
        if not self.ros.ok():
            raise RuntimeError('ROS context closed')
        deadline = time.monotonic() + 3.
        if request is None:
            from trajectory_services import read_service
            return read_service(self.ros, self.node, client, deadline, guard=self.guard,
                                rematch=client is self.components)
        if not client.service_is_ready():
            raise RuntimeError(f'{client.srv_name} lost before request')
        future = client.call_async(request)
        try:
            self.ros.spin_until_future_complete(
                self.node, future, timeout_sec=max(0., deadline - time.monotonic()))
            if (not future.done() or future.cancelled() or future.exception()
                    or not self.ros.ok() or time.monotonic() >= deadline):
                raise RuntimeError(f'{client.srv_name} result unknown, do not retry')
            return future.result()
        finally:
            client.remove_pending_request(future)

    def guard(self):
        if manager_identity(self.pid) != self.process:
            raise RuntimeError('manager PID or launch changed')
        check_graph(self.node.get_node_names_and_namespaces())
        self.proof.check()

    def snapshot(self):
        # Require a new pair after each service mutation, independent of earlier samples.
        required = {topic: max(3, n + 1) for topic, n in self.proof.counts.items()}
        deadline = time.monotonic() + 2.
        while any(self.proof.counts[k] < n for k, n in required.items()):
            if self.proof.error or time.monotonic() >= deadline or not self.ros.ok():
                raise RuntimeError(self.proof.error or f'no new paired DISABLE feedback: '
                                   f'counts={self.proof.counts} required={required}')
            self.ros.spin_once(self.node, timeout_sec=.05)
        self.guard()
        components = self.call(self.components).component
        controllers = self.call(self.controllers).controller
        # Check the old plugin's inhibition last, including after every unload.
        reply = self.call(self.status)
        if not reply.success:
            raise RuntimeError(f'trajectory_drive_status failed: {reply.message}')
        self.guard()
        self.runtime = json.loads(reply.message)
        return check_snapshot(self.pid, self.process[0], self.proof.identity,
                              self.runtime, components, controllers, recover_reset=self.recover_reset)

    def configure_for_release(self):
        if not self.recover_reset:
            raise RuntimeError('hardware configuration for release requires explicit reset recovery')
        request = self.transition.srv_type.Request(name=HARDWARE)
        request.target_state.id = INACTIVE
        request.target_state.label = 'inactive'
        print(f'STM32 已重启，旧会话已禁止运动。仅为释放控制器接口请求 unconfigured → inactive '
              f'(boot={self.runtime["boot_id"]}->{self.proof.identity[0]})', flush=True)
        self.guard()
        reply = self.call(self.transition, request)
        if not reply.ok or reply.state.id != INACTIVE or reply.state.label != 'inactive':
            raise RuntimeError(f'expected inactive for controller release, got ok={reply.ok} '
                               f'{reply.state.label}({reply.state.id})')

    def prepare_gravity_release(self, session):
        if not self.recover_reset or session.lifecycle != INACTIVE or not session.retired_gravity_sequence:
            raise RuntimeError('gravity release requires explicit reset recovery on inactive hardware')
        from microros_stm32h723_bridge.srv import PrepareGravityRelease
        from trajectory_services import wait_service
        client = self.node.create_client(PrepareGravityRelease, PLUGIN + '/prepare_gravity_release')
        try:
            wait_service(self.ros, client, time.monotonic() + 2.)
            request = PrepareGravityRelease.Request(
                manager_pid=self.pid, previous_boot_id=int(session.firmware[0]),
                previous_control_epoch=session.firmware[1], last_publish_seq=session.retired_gravity_sequence,
                boot_id=int(self.proof.identity[0]), control_epoch=self.proof.identity[1],
                disable_sequence=self.proof.sequence)
            self.guard()
            reply = self.call(client, request)
            if not reply.success:
                raise RuntimeError(f'retired gravity release refused: {reply.message}')
        finally:
            self.node.destroy_client(client)

    def deactivate(self, names):
        request = self.switch.srv_type.Request()
        request.strictness = request.STRICT
        request.deactivate_controllers = names
        request.timeout.sec = 2
        self.guard()
        if not self.call(self.switch, request).ok:
            raise RuntimeError(f'STRICT deactivation failed for {names}')

    def unload(self, name):
        self.guard()
        if not self.call(self.remove, self.remove.srv_type.Request(name=name)).ok:
            raise RuntimeError(f'unload failed for {name}')


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--manager-pid', type=int, required=True)
    parser.add_argument('--recover-reset', action='store_true',
                        help='Only for supported-arm force exit after an MCU reboot')
    args = parser.parse_args()
    pid = args.manager_pid
    try:
        process = manager_identity(pid)
        import rclpy
        rclpy.init(args=[])
        node = rclpy.create_node('trajectory_shutdown')
        try:
            peer = RosPeer(node, pid, process, recover_reset=args.recover_reset)
            unloaded = drain(peer)
            print(f'Trajectory drained: manager_pid={pid} drive={peer.runtime["drive_mode"]} '
                  f'unloaded={",".join(unloaded) or "none"}', flush=True)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    except Exception as exc:
        print(f'Trajectory drain failed for PID {pid}: {exc}. Preserve manager, no automatic retry.',
              file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
