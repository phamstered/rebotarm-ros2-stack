#!/usr/bin/env python3
"""Read-only startup evidence for managed JTC drives; never sends motor frames."""
import argparse
from collections import deque
import math
import json
import time


def status_error(status, drive, mask, speed, phase):
    if not 0 < mask <= 127 or drive not in ('MIT', 'POS_VEL'):
        return 'invalid requested drive or mask'
    if not math.isfinite(speed) or speed <= 0:
        return 'invalid positive motor speed cap'
    if status.protocol_version < 4 or not status.boot_id or not status.control_epoch:
        return 'protocol 4 and valid firmware identity required'
    if status.fault_code:
        reason = {8: 'CAN_TX', 11: 'COMMAND_LOSS_LATCHED'}.get(status.fault_code, 'firmware fault')
        return (f'fault_code={status.fault_code} reason={reason} firmware_seq={status.last_command_sequence} '
                f'epoch={status.control_epoch} boot={status.boot_id}')
    if status.switching or status.operation_state == 1:
        return 'pending drive configuration'
    if phase in ('disabled', 'preflight'):
        if status.mode != 3 or status.enabled_joint_mask or not status.disabled_verified or status.lease_id:
            return 'fresh global DISABLE proof without a lease required'
        if not status.last_command_sequence:
            return 'explicit DISABLE sequence required'
        if phase == 'disabled':
            return None
    else:
        if status.mode not in (0, 1) or status.error_code:
            return 'firmware is not accepting HOLD/TRACK'
        if status.enabled_joint_mask != mask or status.selected_joint_mask != mask:
            return 'enabled/selected mask differs from the requested control group'
        if drive == 'POS_VEL' and (not status.owner_source_id or not status.lease_id):
            return 'POS_VEL has no live owned lease'
        if drive == 'MIT' and (status.owner_source_id or status.lease_id):
            return 'MIT requires released V2 ownership'
    verify = mask if drive == 'POS_VEL' else 127
    if phase == 'preflight':
        # Selected axes will be configured by the plugin after this check.
        verify = 0 if drive == 'POS_VEL' else (127 & ~mask)
    if status.verified_joint_mask & verify != verify:
        return 'actual drive mode is not verified'
    for index in range(7):
        if verify & (1 << index) and status.control_modes[index] != (2 if drive == 'POS_VEL' else 1):
            return 'actual drive mode mismatch'
        if drive == 'POS_VEL' and mask & (1 << index):
            if not status.pos_vel_supported_mask & (1 << index):
                return 'POS_VEL not qualified on a selected axis'
            limit = status.velocity_limit_max[index]
            if not math.isfinite(limit) or limit <= 0 or speed > limit + 1e-7:
                return 'requested speed exceeds firmware capability'
    return None


def command_matches(command, status, drive, mask, speed):
    if command.active_joint_mask != mask or command.mode not in (0, 1):
        return False
    if drive == 'POS_VEL':
        if (command.boot_id, command.control_epoch, command.source_id, command.lease_id) != (
                status.boot_id, status.control_epoch, status.owner_source_id, status.lease_id):
            return False
        if command.control_mode != 2:
            return False
        for index in range(7):
            cap = command.velocity_limit[index]
            if mask & (1 << index):
                if not math.isfinite(cap) or abs(cap - speed) > 1e-6:
                    return False
            elif cap != 0 or command.position[index] != 0:
                return False
    else:
        for index in range(7):
            if not mask & (1 << index) and any(getattr(command, field)[index] != 0 for field in
                                               ('position', 'velocity', 'kp', 'kd', 'effort')):
                return False
    # Modular sequence comparison, valid only within half of the uint32 space.
    return 0 <= ((status.last_command_sequence - command.sequence) & 0xffffffff) < 0x80000000


def runtime_matches(runtime, status, drive, mask, speed, phase):
    if not isinstance(runtime, dict) or runtime.get('schema_version') != 1:
        return False
    if any(runtime.get(key) is not True for key in ('managed', 'active', 'ready')):
        return False
    if runtime.get('motion_inhibited') is not False or runtime.get('drive_mode') != drive or runtime.get('joint_mask') != mask:
        return False
    if (runtime.get('boot_id'), runtime.get('control_epoch'), runtime.get('lease_id')) != (
            str(status.boot_id), status.control_epoch, status.lease_id):
        return False
    if phase == 'stationary' and runtime.get('hold_for_switch') is not True:
        return False
    if drive == 'POS_VEL':
        cap = runtime.get('motor_speed_limit')
        return (runtime.get('source_id') == str(status.owner_source_id) and
                isinstance(cap, (int, float)) and math.isfinite(cap) and abs(cap - speed) < 1e-6)
    return status.owner_source_id == 0 and status.lease_id == 0


def stationary_samples(samples, now):
    if len(samples) < 3 or now - samples[-1][0] >= .2 or samples[-1][0] - samples[0][0] < .25:
        return False
    for index, (at, positions, velocities) in enumerate(samples):
        if index and at - samples[index - 1][0] > .2:
            return False
        if any(not math.isfinite(v) or abs(v) > .02 for v in velocities):
            return False
        if any(not math.isfinite(q) or abs(q - samples[0][1][i]) > .01 for i, q in enumerate(positions)):
            return False
    return True


def acknowledgement_progress(previous, current):
    """1=advancing (including first), 0=repeat, -1=regression; uint32 wrap."""
    if previous is None:
        return 1
    distance = (current - previous) & 0xffffffff
    return 0 if distance == 0 else (1 if distance < 0x80000000 else -1)


def runtime_reply(reply, requested_at, now):
    # A delayed completed future must not renew a cached identity. Age starts
    # when the query was sent, consistent with the Bridge registry.
    if not reply.success or not 0 <= now - requested_at < .5:
        return None
    try:
        value = json.loads(reply.message)
        return value if isinstance(value, dict) else None
    except (TypeError, ValueError):
        return None


def guard_failure(progress):
    current = progress['error'] or 'insufficient progressing feedback'
    first = progress.get('first_fault')
    return f'first {first}, latest {current}' if first and first != current else current


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('phase', choices=['preflight', 'ready', 'disabled', 'stationary'])
    parser.add_argument('--drive', required=True, choices=['MIT', 'POS_VEL'])
    parser.add_argument('--mask', type=lambda value: int(value, 0), required=True)
    parser.add_argument('--speed', type=float, default=.2)
    parser.add_argument('--timeout', type=float, default=8)
    parser.add_argument('--prefix', default='/stm32')
    parser.add_argument('--hardware-node', default='/microros_stm32h723_hardware')
    args = parser.parse_args()
    if not 0 < args.mask <= 127 or not math.isfinite(args.timeout) or not 0 < args.timeout <= 30:
        parser.error('invalid mask or timeout')
    import rclpy
    rclpy.init()
    node = rclpy.create_node('trajectory_drive_guard')
    try:
        print(verify(args, node))
    finally:
        node.destroy_node()
        rclpy.shutdown()


def verify(args, node, *, monitor=None):
    """Use new evidence for each check, even on a shared observer node."""
    import rclpy
    from std_srvs.srv import Trigger
    from sensor_msgs.msg import JointState
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from microros_stm32h723_bridge.msg import MotorControlStatus, JointCommandV2, JointCommandMasked
    qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
    subscribe = monitor.subscribe if monitor else node.create_subscription
    commands = deque(maxlen=100)
    joint_samples = deque(maxlen=100)
    joint_stamp = [0]
    runtime = {'value': None, 'at': 0.}
    client = monitor.runtime_client if monitor else node.create_client(Trigger, args.hardware_node + '/trajectory_drive_status')
    progress = {'stamp': 0, 'identity': None, 'sequence': None, 'count': 0, 'error': 'no fresh status'}

    def receive(status):
        stamp = status.header.stamp.sec * 1000000000 + status.header.stamp.nanosec
        identity = (status.boot_id, status.control_epoch, status.owner_source_id, status.lease_id)
        if status.header.stamp.sec < 0 or not 0 <= status.header.stamp.nanosec < 1000000000 or stamp <= 0:
            progress.update(count=0, error='invalid source timestamp')
            return
        if identity != progress['identity']:
            progress.update(stamp=0, count=0, sequence=None, identity=identity)
            progress.pop('first_fault', None)
        if stamp <= progress['stamp']:
            return  # Replays cannot establish advancing source evidence.
        progress['stamp'] = stamp
        error = status_error(status, args.drive, args.mask, args.speed, args.phase)
        if status.fault_code and status.protocol_version >= 4 and status.boot_id and status.control_epoch:
            # A watchdog latch can follow a CAN failure after command publication stops.
            progress.setdefault('first_fault', error)
        if error is None and args.phase in ('ready', 'stationary'):
            now = time.monotonic()
            if now - runtime['at'] >= .5 or not runtime_matches(runtime['value'], status, args.drive, args.mask, args.speed, args.phase):
                error = 'hardware plugin does not confirm this drive/owner/lease identity'
            if not any(now - received < .25 and command_matches(command, status, args.drive, args.mask, args.speed)
                       for received, command in commands):
                error = 'no fresh matching command acknowledged by firmware'
            advance = acknowledgement_progress(progress['sequence'], status.last_command_sequence)
            if advance < 0:
                error = 'firmware command acknowledgement regressed'
        if error is None and args.phase == 'stationary' and not stationary_samples(joint_samples, time.monotonic()):
            error = 'fresh stationary joint feedback not yet verified'
        # Status can be faster than the 100 Hz command stream. Repeated ACKs
        # neither prove progress nor erase already observed healthy progress.
        if error is None and args.phase in ('ready', 'stationary') and advance == 0:
            return
        progress['sequence'] = status.last_command_sequence
        progress['count'] = 0 if error else progress['count'] + 1
        progress['error'] = error

    subscribe(MotorControlStatus, args.prefix + '/motor_control_status', receive, qos)
    if args.phase in ('ready', 'stationary'):
        kind = JointCommandV2 if args.drive == 'POS_VEL' else JointCommandMasked
        suffix = '_v2' if args.drive == 'POS_VEL' else '_masked'
        subscribe(kind, args.prefix + '/joint_commands' + suffix,
                                 lambda message: commands.append((time.monotonic(), message)), qos)
    if args.phase == 'stationary':
        def receive_joints(message):
            stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
            if stamp <= joint_stamp[0]:
                return
            joint_stamp[0] = stamp
            positions, velocities = [], []
            try:
                for index in range(7):
                    if args.mask & (1 << index):
                        name = f'joint{index + 1}'
                        if index == 6 and name not in message.name:
                            name = 'gripper_finger_left_joint'
                        offset = message.name.index(name)
                        positions.append(message.position[offset])
                        velocities.append(message.velocity[offset])
            except (ValueError, IndexError):
                joint_samples.clear()
                return
            now = time.monotonic()
            joint_samples.append((now, positions, velocities))
            while joint_samples and now - joint_samples[0][0] > .5:
                joint_samples.popleft()
        subscribe(JointState, args.prefix + '/joint_states', receive_joints, qos)
    deadline = time.monotonic() + args.timeout
    pending = None
    requested_at = 0.
    try:
        while rclpy.ok() and time.monotonic() < deadline and progress['count'] < 3:
            if args.phase in ('ready', 'stationary'):
                now = time.monotonic()
                if pending is not None and pending.done():
                    try:
                        reply = pending.result()
                        runtime['value'] = runtime_reply(reply, requested_at, now)
                        runtime['at'] = requested_at
                    except Exception:
                        runtime['value'] = None
                    pending = None
                if pending is not None and now - requested_at >= .5:
                    client.remove_pending_request(pending)
                    pending = None
                    runtime['value'] = None
                if pending is None and now - requested_at >= .1 and client.service_is_ready():
                    requested_at = now
                    pending = client.call_async(Trigger.Request())
            rclpy.spin_once(node, timeout_sec=.02)
        if progress['count'] < 3:
            raise SystemExit(f'Drive check failed: {args.drive} phase={args.phase} {guard_failure(progress)}')
        return (f'Drive verified: {args.drive} mask={args.mask} phase={args.phase} sequence={progress["sequence"]}')
    finally:
        if pending is not None:
            client.remove_pending_request(pending)


if __name__ == '__main__':
    main()
