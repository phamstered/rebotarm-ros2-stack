#!/usr/bin/env python3
"""Isolated managed MIT or POS_VEL with real JTC. Never run against a live graph."""
import argparse
import json
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import smoke_managed_trajectory as fixture  # Enforces ROS_LOCALHOST_ONLY and domain 200..232
import rclpy
from action_msgs.msg import GoalInfo, GoalStatus
from controller_manager_msgs.srv import ListControllers, SwitchController
from microros_stm32h723_bridge.action import GravityIdentification
from rclpy.action import ActionClient

fixture.ROOT = '/stm32'
fixture.MASK = 127
ACTION = '/gravity_identification_controller/identify'
LEASE = '/gravity_identification_controller/lease'
EXPECTED = {'joint_state_broadcaster', 'gravity_id_arm_controller',
            'gravity_id_gripper_controller', 'gravity_identification_controller'}


class Peer(fixture.Peer):
    feedback_paused = False
    pos_vel_gravity = False
    measured = False

    def prepare_sensor(self):
        # The POS_VEL command has no effort. Independently synthesize sensor
        # values from the measured angles with an injected scale and offset.
        import pinocchio as pin
        path = Path(fixture.get_package_share_directory('rebotarm_gazebo')) / 'urdf/rebotarm.urdf'
        model = pin.buildModelFromUrdf(str(path))
        q, data = pin.neutral(model), model.createData()

        def sensor():
            q[:6] = self.model.position[:6]
            for i, value in self.feedback_positions.items():
                q[i] = value
            if self.feedback_position_override is not None:
                q[0] = self.feedback_position_override
            g = pin.computeGeneralizedGravity(model, data, q)
            return [1.05 * float(x) + .04 for x in g[:6]] + [0.]
        self.feedback_effort = sensor

    def tick(self):
        if not self.feedback_paused:
            super().tick()

    def feedback_effort(self):
        # Known mock-only scale and bias for all observable joints.
        if self.frames and not self.pos_vel_gravity:
            return [1.05 * float(x) + .04 for x in self.frames[-1][2].effort]
        return super().feedback_effort()


def goal(peer, mask=30):
    start = ','.join(str(round(float(p) * 1e6)) for p in peer.model.position[:6])
    wide = getattr(peer, 'wide', False)
    route = ('-1200000:1200000,-1600000:-157000,-1800000:-157000,-1000000:1000000,'
             '-1000000:1000000,-1500000:1500000') if wide else 'STANDARD_12_V2'
    if peer.measured:
        route = 'STANDARD_12_J13_V2'
    mode = (8 if wide else 7) if peer.pos_vel_gravity else (6 if peer.measured else 5 if wide else 4)
    return GravityIdentification.Goal(mode=mode, joint_mask=mask, pose_set_id=[route, start, "TABLE_Z0_V2"],
        lock_gripper=True, capture_window_s=.2, settle_time_s=.25, max_velocity_rad_s=.15,
        max_effort_nm=10., command_timeout_ms=100.)


def ready(peer, client, preset):
    states = fixture.result(client.call_async(ListControllers.Request()), 4).controller
    active = {c.name for c in states if c.state == 'active'}
    if preset in ('gravity', 'gravity_pos_vel'):
        group = active == EXPECTED and len(states) == len(EXPECTED)
        if group and peer.pos_vel_gravity:
            from trajectory_shutdown import check_pos_vel_gravity
            check_pos_vel_gravity(states, active=True)
    else:
        group = (active == {'joint_state_broadcaster', 'arm_trajectory_controller',
                            'gripper_trajectory_controller', 'gravity_compensation_controller'}
                 and all(c.name not in EXPECTED - {'joint_state_broadcaster'} for c in states))
    ack = 'first_pos_vel_ack' if peer.pos_vel_gravity else 'first_mit_ack'
    return group and bool(json.loads(peer.trigger('trajectory_drive_status'))[ack])


def check_friction(peer):
    action = ActionClient(peer.node, GravityIdentification, ACTION)
    assert not action.wait_for_server(timeout_sec=.5)
    action.destroy()
    assert all(x == 'MIT' and message.active_joint_mask == 127 for _, x, message in peer.frames)
    assert not peer.errors and not peer.stops and not peer.model.fault_code
    assert max(abs(a-b) for a,b in zip(peer.model.position, [-.2, 0., 0., 0., 0., 0., -1.])) < .0001
    print('PASS friction uses standard MIT JTC and compensation, no automatic sweep')


def check_arrival(peer, action, lease, *, timeout_only=False):
    # Position J1 inside the JTC goal band but outside the sampling band.
    # Give the same fixture a permanent error, then one which clears itself.
    for recover in ((False,) if timeout_only else (False, True)):
        events = []

        def observe(message):
            f = message.feedback
            events.append((time.monotonic(), f.phase, f.pose_index, f.message))

        handle = fixture.result(action.send_goal_async(goal(peer), feedback_callback=observe))
        assert handle.accepted
        future = handle.get_result_async()
        deadline = time.monotonic() + 22
        injected = canceled = False
        released_at = None
        try:
            while not future.done():
                now = time.monotonic()
                assert now < deadline, events[-4:]
                lease.publish(GoalInfo(goal_id=handle.goal_id, stamp=peer.node.get_clock().now().to_msg()))
                if not injected and peer.model.position[0] >= .396 and any(e[1] == 3 for e in events):
                    peer.feedback_position_override = .4
                    injected = True
                if recover and not released_at and any(e[1] == 4 and now - e[0] > .5 for e in events):
                    peer.feedback_position_override = None
                    released_at = now
                if not canceled and any(e[1] == 5 for e in events):
                    assert released_at
                    assert fixture.result(handle.cancel_goal_async()).goals_canceling
                    canceled = True
                time.sleep(.02)
            result = future.result()
            waits = [e for e in events if e[1] == 4]
            assert injected and waits and all(e[2] == 0 for e in events)
            assert any('J1' in e[3] and '0.050000 rad' in e[3] for e in waits), waits
            if recover:
                assert canceled and result.status == GoalStatus.STATUS_CANCELED
                assert min(e[0] for e in events if e[1] == 5) >= released_at + .22
            else:
                assert result.status == GoalStatus.STATUS_ABORTED and not canceled
                assert time.monotonic() - waits[0][0] >= 4.8
                assert '等待到位超时' in result.result.message and '第 1 姿' in result.result.message
                assert 'J1 目标 0.450000，实测 0.400000，偏差 0.050000 rad' in result.result.message
        finally:
            peer.feedback_position_override = None
        time.sleep(.4)
    if not timeout_only:
        print('PASS bounded arrival wait, measured error diagnostic and fresh settling after convergence')


def exercise(peer, full=False):
    action = ActionClient(peer.node, GravityIdentification, ACTION)
    lease = peer.node.create_publisher(GoalInfo, LEASE, 1)
    assert action.wait_for_server(timeout_sec=6)
    phases = []
    initial = list(peer.model.position)
    def send(g):
        phases.clear()
        return fixture.result(action.send_goal_async(g,
            feedback_callback=lambda m: phases.append((m.feedback.phase, m.feedback.pose_index))))
    def monitor(handle, *, cancel=False, expire=False, timeout=10, inject=False):
        assert handle.accepted
        future = handle.get_result_async()
        start = time.monotonic()
        while not future.done():
            assert time.monotonic() < start + timeout, phases[-4:]
            if inject and phases:
                if phases[-1][1] > 0:
                    peer.feedback_positions = {}
                elif peer.model.position[0] > .410:
                    peer.feedback_positions = {0: .414474, 2: -.299649}
            if not expire or not any(p == 3 for p, _ in phases):
                lease.publish(GoalInfo(goal_id=handle.goal_id, stamp=peer.node.get_clock().now().to_msg()))
            if cancel and any(p == 3 for p, _ in phases):
                time.sleep(.3)
                assert fixture.result(handle.cancel_goal_async()).goals_canceling
                cancel = False
            time.sleep(.05)
        reply = future.result()
        print('Terminal', reply.status, reply.result.message, phases[-3:], flush=True)
        return reply
    # Releasing a claimed motion or effort interface requires global DISABLE.
    switch = peer.node.create_client(SwitchController, '/controller_manager/switch_controller')
    assert switch.wait_for_service(timeout_sec=3)
    owner = 'gravity_id_arm_controller' if peer.pos_vel_gravity else 'gravity_identification_controller'
    request = SwitchController.Request(deactivate_controllers=[owner],
                                       strictness=SwitchController.Request.STRICT)
    assert not fixture.result(switch.call_async(request), 4).ok
    peer.node.destroy_client(switch)
    old = goal(peer)
    old.pose_set_id = old.pose_set_id[:2]
    assert not send(old).accepted
    other = goal(peer)
    other.mode = 4 if peer.pos_vel_gravity else 7
    other.pose_set_id[0] = 'STANDARD_12_V2'
    assert not send(other).accepted
    bad = goal(peer)
    bad.mode = 0
    assert not send(bad).accepted
    bad = goal(peer)
    bad.pose_set_id[0] += '0'
    assert not send(bad).accepted
    bad = goal(peer)
    bad.hot_reload = True
    assert not send(bad).accepted
    bad = goal(peer)
    bad.pose_set_id[1] = '0,0,0,0,0,0'
    drift = goal(peer)
    start = drift.pose_set_id[1].split(',')
    start[0] = str(int(start[0]) + 4000)
    drift.pose_set_id[1] = ','.join(start)
    limited = goal(peer)
    limited.max_effort_nm = .01
    for g in (bad, drift, goal(peer, 1), limited):
        reply = monitor(send(g))
        assert reply.status == GoalStatus.STATUS_ABORTED and not reply.result.success
        assert not any(p == 3 for p, _ in phases)
        if g is drift:
            assert '起点已变化' in reply.result.message
    missing = send(goal(peer))
    assert missing.accepted and not send(goal(peer)).accepted
    assert fixture.result(missing.get_result_async(), 6).status == GoalStatus.STATUS_ABORTED
    assert not any(p == 3 for p, _ in phases)
    assert max(abs(a-b) for a, b in zip(initial, peer.model.position)) < .0001
    print('PASS activation hold, invalid goal, wrong start, unobservable axis, exclusivity, no lease')
    for cancel in (True, False):
        reply = monitor(send(goal(peer)), cancel=cancel, expire=not cancel)
        assert any(p == 3 for p, _ in phases), (phases, reply.result)
        expected = GoalStatus.STATUS_CANCELED if cancel else GoalStatus.STATUS_ABORTED
        assert reply.status == expected and not reply.result.success
        if not cancel:
            assert '租约' in reply.result.message
        time.sleep(.3)
        q = list(peer.model.position)
        time.sleep(.3)
        assert max(abs(a-b) for a,b in zip(q, peer.model.position)) < .0001
    print('PASS user cancel and lease expiry cancel only the active child, holding position')
    if not peer.wide and not full:
        check_arrival(peer, action, lease)
    if full:
        reply = monitor(send(goal(peer)), timeout=465 if peer.wide else 220, inject=peer.measured)
        if peer.measured:
            assert '第 1 姿 J1、J3 超过 0.030 rad，待复核' in reply.result.message, reply.result
        assert reply.status == GoalStatus.STATUS_SUCCEEDED and reply.result.success
        assert {i for p, i in phases if p == 5} == set(range(12)), phases
        for j in range(1, 5):
            assert abs(reply.result.gravity_scales[j] - 1.05) < .002, reply.result
            assert abs(reply.result.torque_biases_nm[j] - .04) < .002, reply.result
        print('PASS all 12 poses, recovered injected scale and bias', reply.result)
    time.sleep(.4)
    assert not peer.stops and not peer.errors, (len(peer.stops), peer.errors[:3])
    assert abs(initial[6] - peer.model.position[6]) < .0001
    drive = 'POS_VEL' if peer.pos_vel_gravity else 'MIT'
    assert all(d == drive and m.active_joint_mask == 127 for _, d, m in peer.frames)
    assert not peer.model.fault_code and peer.model.enabled_joint_mask == 127
    assert not json.loads(peer.trigger('trajectory_drive_status'))['hold_for_switch']
    if peer.pos_vel_gravity:
        assert all(m.control_mode == 2 and m.lease_id and all(v > 0 for v in m.velocity_limit)
                   and not hasattr(m, 'effort') for _, _, m in peer.frames)
    else:
        assert any(abs(v) > .1 for v in peer.frames[-1][2].effort)
    print('PASS', drive, 'chain, no gripper displacement, fault, latched hold or implicit disable')
    action.destroy()


def return_after_timeout(peer, command):
    """A user-requested RETURN after a failed pose, without the direct disable service."""
    action = ActionClient(peer.node, GravityIdentification, ACTION)
    lease = peer.node.create_publisher(GoalInfo, LEASE, 1)
    assert action.wait_for_server(timeout_sec=6)
    check_arrival(peer, action, lease, timeout_only=True)
    action.destroy()
    assert not peer.stops and peer.model.enabled_joint_mask == 127
    assert peer.model.position[0] > .35
    first = len(peer.frames)
    if peer.pos_vel_gravity:
        # The factory RETURN would be a MIT command. Use the dedicated JTC.
        home = ['ros2', 'run', 'microros_stm32h723_bridge', 'trajectory_home.py',
                '--support-confirmed', '--manager-pid', command[-1]]
        subprocess.run(home, check=True, timeout=90)
        assert not peer.model.lease_id and peer.stops and peer.model.disabled_verified
        assert len(peer.frames) > first and all(
            drive == 'POS_VEL' and m.mode == 1 for _, drive, m in peer.frames[first:])
    else:
        peer.trigger('safe_stop')
        fixture.wait_until(lambda: peer.stops and peer.model.disabled_verified and
                           not peer.model.enabled_joint_mask, 12, 'RETURN to verified DISABLE')
        assert any(m.mode == 2 for _, _, m in peer.frames[first:])
    assert all(abs(q) <= .05 for q in peer.model.position[:6]), peer.model.position
    last = len(peer.frames)
    stop = peer.stops[-1].sequence
    assert stop and peer.model.last_command_sequence == stop
    print('PASS pose timeout then verified home and DISABLE', stop, flush=True)
    subprocess.run(command, check=True, timeout=25)
    runtime = json.loads(peer.trigger('trajectory_drive_status'))
    assert not runtime['ready'] and not runtime['prepared']
    assert peer.model.disabled_verified and not peer.model.enabled_joint_mask
    assert len(peer.frames) == last and peer.model.last_command_sequence == stop
    assert not peer.errors and not peer.model.fault_code


def reset_shutdown(peer, command):
    """Reproduce read timeout + replacement of the MCU, without stopping via the old plugin."""
    def runtime():
        return json.loads(peer.trigger('trajectory_drive_status'))

    peer.feedback_paused = True
    fixture.wait_until(lambda: runtime()['motion_inhibited'], 5, 'inhibit on feedback loss')
    time.sleep(.2)
    frozen = runtime()
    sent = len(peer.frames)

    def reboot():
        positions = list(peer.model.position)
        peer.model = fixture.MotorControlSim(boot_id=peer.model.boot_id + 1, supported_mask=127)
        peer.model.position = positions
        peer.feedback_paused = False

    fixture.result(peer.executor.create_task(reboot))

    def refuse(args, reason):
        reply = subprocess.run(command + args, capture_output=True, text=True, timeout=25)
        assert reply.returncode and reason in reply.stdout + reply.stderr, reply

    refuse(['--recover-reset'], 'sequence=0')
    # Only the synthetic MCU receives this explicit external receipt.
    fixture.result(peer.executor.create_task(
        lambda: peer.model.command_v1({'sequence': 1, 'mode': 3}, time.monotonic())))
    fixture.wait_until(lambda: peer.model.disabled_verified and not peer.model.enabled_joint_mask)
    refuse([], '强制退出')
    subprocess.run(command + ['--recover-reset'], check=True, timeout=25)
    end = runtime()
    assert end['motion_inhibited'] and not end['ready'] and not end['prepared']
    assert end['last_publish_seq'] == frozen['last_publish_seq'] and len(peer.frames) == sent
    assert not peer.stops and not peer.errors and peer.model.last_command_sequence == 1
    assert peer.model.disabled_verified and not peer.model.enabled_joint_mask
    print('PASS inhibited gravity recovery used external proof, no new motion or DISABLE frames')


def main(gravity_test=exercise, friction_test=check_friction, speed_limit=.2):
    """Use the same isolated setup and teardown for optional Bridge stimuli."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--full', action='store_true')
    parser.add_argument('--wide', action='store_true', help='run the complete large-range gravity path')
    parser.add_argument('--home-start', action='store_true',
                        help='start wide gravity near HOME, add --wide for all 12 poses')
    parser.add_argument('--preset', choices=['gravity', 'gravity_pos_vel', 'friction'], default='gravity')
    parser.add_argument('--measured', action='store_true', help='standard MIT with J1/J3 offsets')
    shutdown_case = parser.add_mutually_exclusive_group()
    shutdown_case.add_argument('--reset', action='store_true', help='only exercise simulated gravity reset cleanup')
    shutdown_case.add_argument('--return-after-timeout', action='store_true')
    args = parser.parse_args()
    if (args.reset or args.return_after_timeout) and (
            args.preset == 'friction' or args.full or args.wide or args.home_start):
        parser.error('shutdown tests require a standard gravity preset')
    if args.measured and (args.preset != 'gravity' or args.wide or args.home_start or not args.full):
        parser.error('--measured requires --full and standard MIT gravity')
    if args.preset == 'friction' and (args.full or args.wide or args.home_start):
        parser.error('--wide, --home-start and --full apply only to gravity')
    rclpy.init()
    peer = Peer(full_feedback=True, feedback_period=.004, status_period=.05)
    peer.wide = args.wide or args.home_start
    peer.pos_vel_gravity = args.preset == 'gravity_pos_vel'
    peer.measured = args.measured
    if peer.measured or (peer.pos_vel_gravity and (args.full or args.wide)):
        peer.prepare_sensor()
    if args.home_start:
        # A measured HOME start. J2 and J3 are both outside the sampling interval.
        peer.model.position = [-.0700, -.0105, -.0280, .0181, .0143, -.0158, -1.]
    elif args.wide:
        peer.model.position = [0., -.7, -.8, 0., 0., 0., -1.]
    log = tempfile.NamedTemporaryFile(mode='w+')
    process = None
    try:
        client = peer.node.create_client(ListControllers, '/controller_manager/list_controllers')
        package = Path(fixture.get_package_share_directory('microros_stm32h723_bridge'))
        process = subprocess.Popen(['ros2', 'launch', 'microros_stm32h723_bridge',
            'trajectory_pos_vel.launch.py' if peer.pos_vel_gravity else 'trajectory_mit.launch.py',
            'enable_gripper:=true', 'identification:=' + args.preset,
            'pos_vel_velocity_limit:=' + str(speed_limit),
            'gains_file:=' + str(package / 'config/arm_gripper_mit_gains.yaml')],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        assert client.wait_for_service(timeout_sec=15)
        fixture.wait_until(lambda: ready(peer, client, args.preset), 25, 'strict ID group activation')
        runtime = json.loads(peer.trigger('trajectory_drive_status'))
        assert runtime['identification'] == args.preset
        assert runtime['drive_mode'] == ('POS_VEL' if peer.pos_vel_gravity else 'MIT')
        assert runtime['gravity_profiles_version'] == 1
        assert runtime['gravity_table_version'] == 2
        shutdown = ['ros2', 'run', 'microros_stm32h723_bridge', 'trajectory_shutdown.py',
                    '--manager-pid', str(runtime['manager_pid'])]
        if args.reset:
            reset_shutdown(peer, shutdown)
        elif args.return_after_timeout:
            return_after_timeout(peer, shutdown)
        else:
            if args.preset in ('gravity', 'gravity_pos_vel'):
                gravity_test(peer, args.full or args.wide)
            else:
                friction_test(peer)
            peer.trigger('hold_for_switch')
            time.sleep(.3)
            peer.trigger('disable')
            fixture.wait_until(lambda: peer.model.disabled_verified and not peer.model.enabled_joint_mask)
            subprocess.run(shutdown, check=True, timeout=25)
        assert not fixture.result(client.call_async(ListControllers.Request()), 4).controller
        print('PASS shutdown verified DISABLE then unloaded the selected controllers')
        process.send_signal(signal.SIGINT)
        process.wait(timeout=20)
    except Exception:
        log.seek(0)
        print(log.read()[-5500:], flush=True)
        raise
    finally:
        if process:
            fixture.terminate(process)
        log.close()
        peer.close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
