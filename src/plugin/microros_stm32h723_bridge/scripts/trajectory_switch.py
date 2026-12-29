#!/usr/bin/env python3
"""Switch a stopped managed trajectory session without replacing its Manager."""
import argparse
import math
import socket
import sys
import time
from types import SimpleNamespace

from trajectory_shutdown import (CONTROLLERS, MANAGER, PACKAGE, PLUGIN, RosPeer,
                                 check_graph, drain, manager_identity)

ARM = 'arm_trajectory_controller'
GRIPPER = 'gripper_trajectory_controller'
GRAVITY = 'gravity_compensation_controller'


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def options(argv):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--manager-pid', type=int, required=True)
    parser.add_argument('--drive', choices=('MIT', 'POS_VEL'), required=True)
    parser.add_argument('--gripper', choices=('true', 'false'), required=True)
    parser.add_argument('--speed', type=float, required=True)
    parser.add_argument('--support-confirmed', action='store_true', required=True)
    parser.add_argument('--boot-id', type=int, required=True)
    parser.add_argument('--control-epoch', type=int, required=True)
    parser.add_argument('--disable-sequence', type=int, required=True)
    args = parser.parse_args(argv)
    if not (args.manager_pid > 1 and math.isfinite(args.speed) and args.speed > 0 and
            0 < args.boot_id < 2**64 and 0 < args.control_epoch < 2**32 - 1 and
            0 < args.disable_sequence < 2**32):
        parser.error('invalid PID, speed, firmware identity or stop sequence')
    args.mask = 127 if args.gripper == 'true' else 63
    args.previous = 'POS_VEL' if args.drive == 'MIT' else 'MIT'
    return args


def check_origin(args, runtime, states):
    require(runtime.get('identification', 'none') == 'none' and
            not runtime.get('identification_busy') and not runtime.get('identification_locked'),
            'identification is busy, locked or incompatible with this session')
    expected = set(CONTROLLERS)
    active = {'joint_state_broadcaster', ARM}
    if args.mask == 127:
        active.add(GRIPPER)
    else:
        expected.remove(GRIPPER)
    if args.previous == 'MIT':
        active.add(GRAVITY)
    require(states == {c: 'active' if c in active else 'inactive' for c in expected},
            f'not an exclusive {args.previous} trajectory session: {states}')
    require(runtime.get('resident_switch') is True and runtime.get('active') is True and
            runtime.get('drive_mode') == args.previous and runtime.get('prepared') is False and
            runtime.get('joint_mask') == args.mask and runtime.get('ready') is False and
            runtime.get('hold_for_switch') is True and
            runtime.get('first_pos_vel_ack' if args.previous == 'POS_VEL' else 'first_mit_ack') is True,
            'not a supported stopped session with a confirmed prior hold')


def check_runtime(args, launch, runtime):
    active = runtime.get('active')
    require(runtime.get('resident_switch') is True and runtime.get('launch_drive_mode') == launch and
            runtime.get('drive_mode') == args.drive and runtime.get('joint_mask') == args.mask and
            runtime.get('manager_pid') == args.manager_pid and runtime.get('managed') is True and
            runtime.get('motor_speed_limit') == args.speed and runtime.get('boot_id') == str(args.boot_id) and
            type(active) is bool and runtime.get('prepared') is (not active) and
            runtime.get('control_epoch') == args.control_epoch + int(active),
            'resident drive, launch, mask, speed, preparation or firmware identity changed')


def tolerances(directory, drive):
    import yaml
    filename = 'arm_trajectory_mit.yaml' if drive == 'MIT' else 'arm_controllers.yaml'
    config = yaml.safe_load((directory / filename).read_text())
    constraints = config[ARM]['ros__parameters']['constraints']
    goals = {f'constraints.joint{i}.goal': constraints[f'joint{i}']['goal'] for i in range(1, 7)}
    require(all(type(v) is float and math.isfinite(v) and v > 0 for v in goals.values()),
            'invalid arm profile constraints')
    return goals


class Resident(RosPeer):
    """One transaction. No relaunch or replay if a mutation has an unknown result."""

    def __init__(self, node, args):
        from controller_manager_msgs.srv import SetHardwareComponentState
        from microros_stm32h723_bridge.srv import PrepareTrajectoryDrive
        self.args = args
        process = manager_identity(args.manager_pid)
        self.transition = node.create_client(SetHardwareComponentState, MANAGER + '/set_hardware_component_state')
        self.prepare = node.create_client(PrepareTrajectoryDrive, PLUGIN + '/prepare_trajectory_drive')
        super().__init__(node, args.manager_pid, process, extra_clients=(self.transition, self.prepare))

    def call(self, client, request=None):
        started = time.monotonic()
        try:
            return super().call(client, request)
        finally:
            elapsed = (time.monotonic()-started)*1000
            if elapsed >= 100:
                print(f'Resident slow service={client.srv_name} '
                      f'controller={getattr(request, "name", "-")} elapsed_ms={elapsed:.0f}', flush=True)

    def confirm_identity(self):
        require(manager_identity(self.pid) == self.process, 'manager or launch process changed')
        check_graph(self.node.get_node_names_and_namespaces())

    def guard(self):
        super().guard()
        require(self.proof.identity == (str(self.args.boot_id), self.args.control_epoch) and
                self.proof.sequence == self.args.disable_sequence, 'DISABLE receipt changed')

    def verify_runtime(self, runtime):
        check_runtime(self.args, self.process[0], runtime)

    def mutate(self, client, request):
        self.guard()
        return self.call(client, request)

    def retire(self):
        from lifecycle_msgs.msg import State
        from activate_pos_vel import HARDWARE
        # Each controller is freshly constructed to discard prior action handles,
        # trajectory buffers, effort commands and mode-specific configuration.
        started = time.monotonic()

        def validate(runtime, states):
            check_origin(self.args, runtime, states)
            print(f'Resident proof_ms={(time.monotonic()-started)*1000:.0f}', flush=True)

        drain(self, before=validate)
        req = self.transition.srv_type.Request(name=HARDWARE)
        req.target_state.id = State.PRIMARY_STATE_INACTIVE
        req.target_state.label = 'inactive'
        reply = self.mutate(self.transition, req)
        require(reply.ok and reply.state.id == State.PRIMARY_STATE_INACTIVE, 'deactivation refused')
        _, states = self.snapshot()
        require(not states and self.runtime['active'] is False and
                self.runtime['drive_mode'] == self.args.previous and self.runtime['joint_mask'] == self.args.mask,
                'not an empty inactive manager')

    def arm_next(self):
        a = self.args
        req = self.prepare.srv_type.Request(manager_pid=a.manager_pid, boot_id=a.boot_id,
                                           control_epoch=a.control_epoch, disable_sequence=a.disable_sequence,
                                           joint_mask=a.mask, current_drive=a.previous, target_drive=a.drive,
                                           velocity_limit=a.speed)
        reply = self.mutate(self.prepare, req)
        require(reply.success, 'drive preparation refused: ' + reply.message)
        _, states = self.snapshot()
        self.verify_runtime(self.runtime)
        require(not states and self.runtime['active'] is False, 'unexpected activation during preparation')

    def set_tolerances(self, deadline):
        # The original launch arguments are immutable. A new JTC inherits those
        # defaults, so set and read back the six mutable goals BEFORE configure.
        from ament_index_python.packages import get_package_share_path
        from rcl_interfaces.srv import GetParameters, SetParametersAtomically
        from rclpy.parameter import Parameter
        goals = tolerances(get_package_share_path(PACKAGE) / 'config', self.args.drive)
        writer = self.node.create_client(SetParametersAtomically, '/' + ARM + '/set_parameters_atomically')
        reader = self.node.create_client(GetParameters, '/' + ARM + '/get_parameters')
        try:
            while self.ros.ok():
                instances = [ns for name, ns in self.node.get_node_names_and_namespaces() if name == ARM]
                if instances == ['/'] and writer.service_is_ready() and reader.service_is_ready():
                    break
                require(not self.proof.error and time.monotonic() < deadline,
                        'arm JTC parameter services missing or ambiguous')
                self.ros.spin_once(self.node, timeout_sec=.01)
            require(self.ros.ok() and time.monotonic() < deadline, 'parameter deadline exceeded')
            params = [Parameter(name, value=value).to_parameter_msg() for name, value in goals.items()]
            result = self.mutate(writer, SetParametersAtomically.Request(parameters=params)).result
            require(result.successful, 'cannot apply target arm constraints: ' + result.reason)
            self.guard()
            values = self.call(reader, GetParameters.Request(names=list(goals))).values
            require([p.double_value for p in values] == list(goals.values()), 'arm goal readback mismatch')
        finally:
            self.node.destroy_client(writer)
            self.node.destroy_client(reader)

    def confirm_prepared(self, preload):
        _, states = self.snapshot()
        self.verify_runtime(self.runtime)
        require(self.runtime['active'] is False and states == dict.fromkeys(preload, 'inactive'),
                'controller set or hardware changed before activation')


def run(peer):
    from activate_pos_vel import activate
    from trajectory_drive_guard import verify
    args = peer.args
    started = time.monotonic()
    peer.retire()
    retired = time.monotonic()
    print(f'Resident manager_pid={peer.pid} stopped {args.previous} and drained controllers '
          f'in {(retired - started)*1000:.0f} ms', flush=True)
    peer.arm_next()
    prepared = time.monotonic()
    print(f'Resident {args.drive} prepared in {(prepared - retired)*1000:.0f} ms', flush=True)
    activate(peer.node, peer.pid, args.drive, args.drive == 'MIT', args.mask == 127, resident=peer)
    peer.confirm_identity()
    print(verify(SimpleNamespace(phase='ready', drive=args.drive, mask=args.mask, speed=args.speed,
                                 hardware_node=PLUGIN, prefix='/stm32', timeout=5.), peer.node), flush=True)
    peer.confirm_identity()
    print(f'Resident {args.drive} ready manager_pid={peer.pid} epoch={args.control_epoch + 1} '
          f'elapsed_ms={(time.monotonic()-started)*1000:.0f}', flush=True)


def main():
    args = options(sys.argv[1:])
    started = time.monotonic()
    import rclpy
    with socket.socket(socket.AF_UNIX) as lock:
        # Also exclude the POS_VEL homing path outside the desktop orchestration.
        lock.bind('\0rebotarm-trajectory-home')
        rclpy.init(args=[])
        node = rclpy.create_node('resident_trajectory_switch')
        try:
            created = time.monotonic()
            peer = Resident(node, args)
            print(f'Resident node_ms={(created-started)*1000:.0f} '
                  f'match_ms={(time.monotonic()-created)*1000:.0f}', flush=True)
            run(peer)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    try:
        main()
    except (Exception, SystemExit) as exc:
        if isinstance(exc, SystemExit) and not exc.code:
            raise
        sys.exit(f'Resident trajectory switch stopped: {exc}. Preserve manager, verify state, no auto-retry.')
