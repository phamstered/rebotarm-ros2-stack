#!/usr/bin/env python3
"""Home an idle managed POS_VEL arm and exit after an explicit support confirmation."""
import argparse
from collections import deque
import math
import socket
import time
import uuid
import xml.etree.ElementTree as ET

import trajectory_drive_guard as guard
from trajectory_shutdown import check_pos_vel_gravity

ARM = [f'joint{i}' for i in range(1, 7)]
JTC = '/arm_trajectory_controller'
ACTION = JTC + '/follow_joint_trajectory'
GRIPPER = '/gripper_trajectory_controller'
ID_JTC = '/gravity_id_arm_controller'
ID_GRIPPER = '/gravity_id_gripper_controller'
IDENTIFY = '/gravity_identification_controller/identify'
HARDWARE = '/microros_stm32h723_hardware/'
ZERO = .05


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def arm_limits(description):
    """Read both URDF and command bounds from the *running* controller manager."""
    root = ET.fromstring(description)
    limits = []
    for name in ARM:
        joint = f"joint[@name='{name}']"
        limit = root.find(joint + '/limit')
        control = root.find(f"./ros2_control/{joint}/command_interface[@name='position']")
        require(limit is not None and control is not None, name + ' missing URDF or control limits')
        lo, hi, v = (float(limit.attrib[key]) for key in ('lower', 'upper', 'velocity'))
        a, b = (float(control.findtext(f"param[@name='{key}']")) for key in ('min', 'max'))
        require(all(map(math.isfinite, (lo, hi, v, a, b))) and v > 0 and
                max(lo, a) <= 0 <= min(hi, b), name + ' invalid limits or zero unreachable')
        limits.append((max(lo, a), min(hi, b), v))
    return limits


def home_plan(positions, targets, limits, status, cap):
    """Cubic JTC interpolation from rest. No gripper trajectory or motor-mode command."""
    require(len(positions) >= 6 and len(targets) >= 6 and len(limits) == 6 and
            math.isfinite(cap) and cap > 0, 'missing positions, limits or speed cap')
    start, duration = [], 1.
    for i, (lo, hi, velocity) in enumerate(limits):
        low, high = status.position_min[i], status.position_max[i]
        q, reference = positions[i], targets[i]
        require(all(map(math.isfinite, (low, high, q, reference))) and low <= 0 <= high,
                ARM[i] + ' invalid firmware bounds or feedback')
        # Same measured-only endpoint margin as TrajectoryDrive::initial_targets.
        # Never expand a target limit, including the MCU's raw motor bounds.
        seed = min(hi, max(lo, q))
        require(abs(q - seed) <= .01 and low <= seed <= high and
                low <= reference <= high and lo - 1e-6 <= reference <= hi + 1e-6 and
                abs(reference - q) <= ZERO, ARM[i] + ' illegal start or unsettled command')
        start.append(seed)
        # Peak speed 1.5*distance/T, peak acceleration 6*distance/T^2.
        duration = max(duration, 1.5 * abs(seed) / min(cap, velocity, .5),
                       math.sqrt(6 * abs(seed) / 2.))
    if at_home(positions) and at_home(targets):
        return None
    require(duration <= 45, f'home would take {duration:.2f}s at current speed, no goal sent')
    return start, math.ceil(duration * 1000)


def at_home(positions):
    return len(positions) >= 6 and all(abs(q) <= ZERO for q in positions[:6])


def check_controllers(controllers, mask, gravity=False):
    if gravity:
        require(mask == 127, 'gravity identification requires all seven axes')
        check_pos_vel_gravity(controllers, active=True)
        return
    expected = {'joint_state_broadcaster', JTC[1:]}
    if mask == 127:
        expected.add(GRIPPER[1:])
    active = [c for c in controllers if c.state == 'active']
    require(len(active) == len(expected) and {c.name for c in active} == expected,
            'unexpected active controller set: ' + ','.join(c.name for c in active))
    arm = next(c for c in active if c.name == JTC[1:])
    require(arm.type == 'joint_trajectory_controller/JointTrajectoryController' and
            set(arm.claimed_interfaces) == {n + '/' + it for n in ARM for it in ('position', 'velocity')},
            'arm JTC does not own exactly the six position/velocity pairs')


def joint_values(message, mask):
    names = list(message.name)
    required = list(ARM)
    if mask == 127:
        required.append('joint7' if 'joint7' in names else 'gripper_finger_left_joint')
    require(len(set(names)) == len(names) == len(message.position) == len(message.velocity)
            and set(required).issubset(names), 'incomplete or ambiguous STM32 JointState')
    offsets = [names.index(name) for name in required]
    q, v = [[values[i] for i in offsets] for values in (message.position, message.velocity)]
    require(all(map(math.isfinite, q + v)), 'nonfinite STM32 JointState')
    return q, v


def unique_hardware_publisher(endpoints):
    # An idle Bridge also owns V1/V2 publishers. Count only the hardware plugin.
    return sum(e.node_name == HARDWARE.strip('/') and e.node_namespace == '/' for e in endpoints) == 1


def identity(status):
    return status.boot_id, status.control_epoch, status.owner_source_id, status.lease_id


def stamp(message, now_ns):
    value = message.header.stamp
    ns = value.sec * 10**9 + value.nanosec
    require(ns > 0 and 0 <= value.nanosec < 10**9 and -50000000 <= now_ns - ns < 500000000,
            'stale or invalid source timestamp')
    return ns


class Evidence:
    """Keep one immutable session identity across motion, hold and the stop receipt."""

    def __init__(self, runtime, status, manager_pid=None):
        self.mask, self.cap = runtime['joint_mask'], runtime['motor_speed_limit']
        self.pid = runtime['manager_pid']
        self.gravity = runtime.get('identification') == 'gravity_pos_vel'
        self.action_name = ID_JTC + '/follow_joint_trajectory' if self.gravity else ACTION
        require(type(self.mask) is int and self.mask in (63, 127) and
                type(self.pid) is int and self.pid > 0 and type(self.cap) in (float, int),
                'expected a managed full-arm POS_VEL profile')
        require(manager_pid is None or self.pid == manager_pid,
                f'expected managed controller PID={manager_pid}, got {self.pid}')
        self.key = identity(status)
        self.last_sequence = status.last_command_sequence
        self.progress_at = 0.
        self.samples = deque(maxlen=200)
        self.commands = deque(maxlen=100)
        self.stops = set()
        self.phase = 'ready'
        self.reset()
        self.check_status(status)
        self.check_runtime(runtime)

    def reset(self):
        self.samples.clear()
        self.commands.clear()
        self.confirmations = 0
        self.target = None

    def check_runtime(self, runtime):
        require(runtime.get('identification', 'none') == ('gravity_pos_vel' if self.gravity else 'none'),
                'unexpected POS_VEL identification profile')
        if self.gravity:
            require(self.mask == 127 and runtime.get('gravity_profiles_version') == 1 and
                    runtime.get('prepared') is False and runtime.get('launch_drive_mode') == 'POS_VEL'
                    and runtime.get('first_mit_ack') is False, 'invalid POS_VEL gravity profile')
        require(guard.runtime_matches(runtime, self.status, 'POS_VEL', self.mask, self.cap, self.phase)
                and runtime.get('manager_pid') == self.pid and runtime.get('first_pos_vel_ack') is True
                and runtime.get('hold_for_switch') is (self.phase == 'stationary'),
                'managed POS_VEL runtime, manager, ownership or hold state mismatch')

    def check_status(self, status):
        require(identity(status) == self.key, 'firmware boot, control epoch, owner or lease changed')
        error = guard.status_error(status, 'POS_VEL', self.mask, self.cap, 'ready')
        require(error is None, error)
        self.status = status

    def observe_stop(self, command):
        require(self.phase == 'disabled' and command.mode == 3 and
                all(not any(getattr(command, f)) for f in ('position', 'velocity', 'kp', 'kd', 'effort')),
                'unexpected or invalid legacy command during managed POS_VEL home')
        self.stops.add(command.sequence)

    def observe_status(self, status, now):
        if self.phase == 'disabled':
            require(identity(status)[:2] == self.key[:2] and not status.fault_code and
                    status.owner_source_id in (0, self.key[2]) and status.lease_id in (0, self.key[3]),
                    'firmware identity or fault changed while awaiting DISABLE')
            error = guard.status_error(status, 'POS_VEL', self.mask, self.cap, 'disabled')
            verified = (not error and not status.error_code and status.last_command_sequence in self.stops and
                        guard.acknowledgement_progress(self.last_sequence, status.last_command_sequence) == 1)
            self.confirmations = self.confirmations + 1 if verified else 0
            self.status = status
            return
        self.check_status(status)
        advance = guard.acknowledgement_progress(self.last_sequence, status.last_command_sequence)
        require(advance >= 0, 'firmware command acknowledgement regressed')
        if not advance:
            return
        self.last_sequence = status.last_command_sequence
        for received, cmd in reversed(self.commands):
            if now - received < .25 and guard.command_matches(cmd, status, 'POS_VEL', self.mask, self.cap):
                self.confirmations += 1
                self.progress_at = now
                self.target = cmd.position
                break
        else:
            self.confirmations = 0

    def stationary(self, now, home=False):
        return (self.confirmations >= 3 and now - self.progress_at < .25 and
                guard.stationary_samples(self.samples, now) and
                (not home or (at_home(self.target) and all(at_home(q) for _, q, _ in self.samples))))


def complete_home(evidence, limits, deadline, wait_for, check_idle, move, trigger):
    """One forward-only transaction. Never default to DISABLE on failure."""
    wait_for(lambda: evidence.stationary(time.monotonic()), 3., 'idle joints and progressing POS_VEL ACKs')
    check_idle(False)
    plan = home_plan(evidence.samples[-1][1], evidence.target, limits, evidence.status, evidence.cap)
    if plan:
        move(*plan)
        evidence.reset()
        wait_for(lambda: evidence.stationary(time.monotonic(), True), 3., 'zero and stationary feedback')
        check_idle(True)
    else:
        require(evidence.stationary(time.monotonic(), True), 'zero window not continuously confirmed')
        print('POS_VEL already at home, skipping JTC goal', flush=True)
    require(deadline - time.monotonic() > 6., 'insufficient time to verify hold')
    trigger('hold_for_switch')
    evidence.phase = 'stationary'
    evidence.reset()
    wait_for(lambda: evidence.stationary(time.monotonic(), True), 3., 'post-hold zero and stationary feedback')
    check_idle(True)
    require(deadline - time.monotonic() > 6., 'insufficient time to verify DISABLE')
    evidence.phase = 'disabled'
    evidence.reset()
    trigger('disable')
    wait_for(lambda: evidence.confirmations >= 3, 4., 'new verified global DISABLE')
    print(f'HOME_OK POS_VEL manager_pid={evidence.pid} sequence={evidence.status.last_command_sequence}', flush=True)


def run(node, manager_pid):
    import rclpy
    from action_msgs.msg import GoalStatusArray
    from action_msgs.srv import CancelGoal
    from control_msgs.action import FollowJointTrajectory
    from controller_manager_msgs.srv import ListControllers
    from microros_stm32h723_bridge.msg import MotorControlStatus, JointCommand, JointCommandV2
    from rcl_interfaces.srv import GetParameters
    from rclpy.action import ActionClient
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import JointState
    from std_srvs.srv import Trigger
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from unique_identifier_msgs.msg import UUID

    triggers = {name: node.create_client(Trigger, HARDWARE + name)
                for name in ('trajectory_drive_status', 'hold_for_switch', 'disable')}
    manager = node.create_client(ListControllers, '/controller_manager/list_controllers')
    parameters = node.create_client(GetParameters, '/controller_manager/get_parameters')
    qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
    goal_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    own_id = uuid.uuid4().bytes
    evidence = status = None
    status_stamp = joint_stamp = 0
    deadline = time.monotonic() + 75

    def on_status(msg):
        nonlocal status, status_stamp
        current = stamp(msg, node.get_clock().now().nanoseconds)
        if current <= status_stamp:
            return
        status, status_stamp = msg, current
        if evidence:
            evidence.observe_status(msg, time.monotonic())

    def on_joint(msg):
        nonlocal joint_stamp
        if not evidence or evidence.phase == 'disabled':
            return
        current = stamp(msg, node.get_clock().now().nanoseconds)
        if current <= joint_stamp:
            return
        joint_stamp = current
        now = time.monotonic()
        evidence.samples.append((now, *joint_values(msg, evidence.mask)))
        while evidence.samples and now - evidence.samples[0][0] > .5:
            evidence.samples.popleft()

    def on_command(msg):
        if evidence and evidence.phase != 'disabled':
            stamp(msg, node.get_clock().now().nanoseconds)
            require((msg.boot_id, msg.control_epoch, msg.source_id, msg.lease_id) == evidence.key
                    and msg.control_mode == 2 and msg.active_joint_mask == evidence.mask,
                    'concurrent or mismatched V2 command')
            evidence.commands.append((time.monotonic(), msg))

    def on_legacy(msg):
        if evidence:
            stamp(msg, node.get_clock().now().nanoseconds)
            evidence.observe_stop(msg)

    def on_goals(msg):
        for item in msg.status_list:
            require(item.status in (4, 5, 6) or bytes(item.goal_info.goal_id.uuid) == own_id,
                    'conflicting action is active or cancelling')

    def on_external_trajectory(_):
        raise RuntimeError('concurrent trajectory topic command')

    node.create_subscription(MotorControlStatus, '/stm32/motor_control_status', on_status, qos)
    node.create_subscription(JointState, '/stm32/joint_states', on_joint, qos)
    node.create_subscription(JointCommand, '/stm32/joint_commands', on_legacy, qos)
    node.create_subscription(JointCommandV2, '/stm32/joint_commands_v2', on_command, qos)
    for name in (ACTION, GRIPPER + '/follow_joint_trajectory', '/move_action', '/execute_trajectory',
                 ID_JTC + '/follow_joint_trajectory', ID_GRIPPER + '/follow_joint_trajectory', IDENTIFY):
        node.create_subscription(GoalStatusArray, name + '/_action/status', on_goals, goal_qos)
    for name in (JTC, GRIPPER, ID_JTC, ID_GRIPPER):
        node.create_subscription(JointTrajectory, name + '/joint_trajectory', on_external_trajectory, qos)

    def wait_for(done, seconds, label, monitor=False):
        until = min(time.monotonic() + seconds, deadline)
        while rclpy.ok() and time.monotonic() < until:
            now = time.monotonic()
            if monitor:
                require(now - evidence.progress_at < .25 and now - last_joint_at() < .2,
                        'lost advancing command ACK or fresh joint state during ' + label)
            if done():
                return
            rclpy.spin_once(node, timeout_sec=.01)
        raise RuntimeError('timeout or shutdown during ' + label)

    def result(future, seconds, label, monitor=False):
        wait_for(future.done, seconds, label, monitor)
        return future.result()

    def trigger(name):
        reply = result(triggers[name].call_async(Trigger.Request()), 2., name)
        require(reply.success, name + ' rejected: ' + reply.message)
        return reply

    def runtime():
        requested = time.monotonic()
        value = guard.runtime_reply(trigger('trajectory_drive_status'), requested, time.monotonic())
        require(value is not None, 'missing or stale trajectory drive runtime')
        return value

    def check_idle(home):
        response = result(manager.call_async(ListControllers.Request()), 3., 'active JTC check')
        check_controllers(response.controller, evidence.mask, evidence.gravity)
        evidence.check_runtime(runtime())
        require(evidence.stationary(time.monotonic(), home), 'stationary evidence lost')
        require(action.server_is_ready() and node.count_publishers(evidence.action_name + '/_action/status') == 1
                and (not evidence.gravity or node.count_publishers(IDENTIFY + '/_action/status') == 1)
                and all(unique_hardware_publisher(node.get_publishers_info_by_topic(topic))
                        for topic in ('/stm32/joint_commands_v2', '/stm32/joint_commands')),
                'missing or duplicate trajectory server or hardware publisher')

    def last_joint_at():
        return evidence.samples[-1][0] if evidence.samples else 0.

    def move(start, millis):
        require(deadline - time.monotonic() > millis / 1000 + 23, 'insufficient time to finish home')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM
        for positions, ms in ((start, 0), ([0.] * 6, millis)):
            point = JointTrajectoryPoint(positions=positions, velocities=[0.] * 6)
            point.time_from_start.sec = ms // 1000
            point.time_from_start.nanosec = (ms % 1000) * 1000000
            goal.trajectory.points.append(point)
        print(f'POS_VEL home JTC duration_ms={millis} mask={evidence.mask}', flush=True)
        goal_id = UUID(uuid=list(own_id))
        handle = None
        try:
            handle = result(action.send_goal_async(goal, goal_uuid=goal_id), 2., 'JTC acceptance', True)
            require(handle.accepted, 'arm JTC rejected home')
            reply = result(handle.get_result_async(), millis / 1000 + 4, 'JTC result', True)
        except (Exception, KeyboardInterrupt) as exc:
            # Acceptance itself can time out. Cancel only our nonzero UUID, never all goals.
            if (handle is None or handle.accepted) and rclpy.ok():
                request = CancelGoal.Request()
                request.goal_info.goal_id = goal_id
                try:
                    result(cancel.call_async(request), 1., 'cancel own JTC goal')
                except Exception as cancel_error:
                    raise RuntimeError(f'{exc}, cancellation unconfirmed: {cancel_error}') from exc
            raise
        require(reply.status == 4 and reply.result.error_code == 0,
                f'arm JTC failed: status={reply.status} code={reply.result.error_code} '
                + reply.result.error_string)

    wait_for(lambda: status is not None and
             all(c.service_is_ready() for c in (*triggers.values(), manager, parameters)),
             6., 'POS_VEL services and status')
    evidence = Evidence(runtime(), status, manager_pid)
    action = ActionClient(node, FollowJointTrajectory, evidence.action_name)
    cancel = node.create_client(CancelGoal, evidence.action_name + '/_action/cancel_goal')
    wait_for(lambda: action.server_is_ready() and cancel.service_is_ready(), 6., 'profile JTC discovery')
    description = result(parameters.call_async(GetParameters.Request(names=['robot_description'])),
                         3., 'robot description').values[0].string_value
    limits = arm_limits(description)
    complete_home(evidence, limits, deadline, wait_for, check_idle, move, trigger)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--support-confirmed', required=True, action='store_true',
                        help='Confirm clear return path, independent support and safe gripper release')
    parser.add_argument('--manager-pid', type=int, help='Expected PID of the managed controller')
    args = parser.parse_args()
    if args.manager_pid is not None and args.manager_pid <= 0:
        parser.error('invalid manager PID')
    import rclpy
    with socket.socket(socket.AF_UNIX) as lock:
        lock.bind('\0rebotarm-trajectory-home')
        rclpy.init()
        node = rclpy.create_node('trajectory_home')
        try:
            run(node, args.manager_pid)
        except (Exception, KeyboardInterrupt) as exc:
            raise SystemExit(f'POS_VEL home failed: {exc}. Inspect live feedback; do not retry automatically.')
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
