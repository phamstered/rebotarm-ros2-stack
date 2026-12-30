#!/usr/bin/env python3
"""Isolated managed MIT or POS_VEL with real JTC. Never run against a live graph."""
import argparse
import json
import uuid
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import smoke_managed_trajectory as fixture  # Enforces ROS_LOCALHOST_ONLY and domain 200..232
import rclpy
from action_msgs.msg import GoalInfo, GoalStatus
from controller_manager_msgs.srv import ListControllers, SwitchController
from microros_stm32h723_bridge.action import Identification
from microros_stm32h723_bridge.srv import IdentificationControl
from rclpy.action import ActionClient

fixture.ROOT = '/stm32'
fixture.MASK = 127
ACTION = '/identification/gravity/identify'
LEASE = '/identification/lease'


def control(peer, operation, kind='gravity', settings=None, reject=False):
    client = peer.node.create_client(IdentificationControl, '/identification/' + operation)
    try:
        assert client.wait_for_service(timeout_sec=6), operation
        req = IdentificationControl.Request(kind=kind, settings_json=json.dumps(settings) if settings else '')
        reply = fixture.result(client.call_async(req), 30)
        assert reply.success != reject, (operation, reply.message, settings)
        return reply.message if reject else json.loads(reply.state_json)
    finally:
        peer.node.destroy_client(client)


class Peer(fixture.Peer):
    feedback_paused = False
    pos_vel_gravity = False
    measured = False
    measured_j123 = False

    def prepare_sensor(self):
        # The POS_VEL command has no effort. Independently synthesize sensor
        # values with a small physical COM perturbation at the wrist.
        import pinocchio as pin
        path = Path(fixture.get_package_share_directory('rebotarm_gazebo')) / 'urdf/rebotarm.urdf'
        model = pin.buildModelFromUrdf(str(path))
        inertia = model.inertias[5]
        arm = inertia.lever.copy()
        arm[0] += .025
        inertia.lever = arm
        model.inertias[5] = inertia
        q, data = pin.neutral(model), model.createData()

        def sensor():
            q[:6] = self.model.position[:6]
            for i, value in self.feedback_positions.items():
                q[i] = value
            if self.feedback_position_override is not None:
                q[0] = self.feedback_position_override
            g = pin.computeGeneralizedGravity(model, data, q)
            result = [float(x) for x in g[:6]] + [0.]
            if self.simulate_friction:
                import math
                speed = self.feedback_velocity_override or 0.
                result[0] = (.15 * math.copysign(1., speed) + .25 * speed) if abs(speed) > .01 else 0.
            return result
        self.feedback_effort = sensor

    simulate_friction = False
    previous = None

    def tick(self):
        if not self.feedback_paused:
            if self.simulate_friction:
                # Encoder speed over a short trailing window, as on an MCU.
                now = time.monotonic()
                if self.previous is None or now - self.previous[0] > .05:
                    q = self.model.position[0]
                    if self.previous is not None:
                        self.feedback_velocity_override = (q - self.previous[1]) / (now - self.previous[0])
                    self.previous = (now, q)
            super().tick()


def settings(peer):
    return dict(**({'sampling_policy': 'measured_j123'} if peer.measured_j123 else {}),
                drive='POS_VEL' if peer.pos_vel_gravity else 'MIT',
                profile='wide' if peer.wide else 'standard', joint_mask=30, pose_count=peer.count,
                relax_j13=peer.measured, window_s=.2, settle_s=.25, speed=min(.15, peer.speed_limit),
                max_effort_nm=10., timeout_ms=250.)


def goal(peer, kind='gravity', **kwargs):
    spec = settings(peer) if kind == 'gravity' else dict(drive='MIT', profile='standard', axis=1)
    fixture.wait_until(lambda: control(peer, 'get_status', kind)['start_check']['ready'],
                       6, 'continuous stationary feedback')
    preview = control(peer, 'preview', kind, dict(spec, **kwargs))
    assert preview['drive'] == spec['drive'] and preview['clearance_mm'] >= 80
    assert preview['start_tolerance_rad'] == .03 and preview['start_quiet_ms'] == 300
    assert not preview['start_check']['invalidated']
    if kind == 'gravity':
        assert preview['rank'] == 10 and preview['pose_count'] == peer.count
        assert len(preview['segments']) == peer.count and 1 <= preview['condition'] <= 100
    peer.preview = preview
    return Identification.Goal(kind=kind, preview_id=preview['preview_id'], command_id=str(uuid.uuid4()))


def ready(peer, client, preset):
    states = fixture.result(client.call_async(ListControllers.Request()), 4).controller
    active = {c.name for c in states if c.state == 'active'}
    expected = {'joint_state_broadcaster', 'arm_trajectory_controller', 'gripper_trajectory_controller'}
    if not peer.pos_vel_gravity:
        expected.add('gravity_compensation_controller')
    ack = 'first_pos_vel_ack' if peer.pos_vel_gravity else 'first_mit_ack'
    return (active == expected and bool(json.loads(peer.trigger('trajectory_drive_status'))[ack])
            and control(peer, 'get_status')['ready'])


def run_goal(peer, action, task, *, cancel=False, expire=False, shutdown=False, no_lease=False):
    events = []

    def observe(message):
        state = json.loads(message.feedback.state_json)
        if not events or events[-1]['stage'] != state['stage']:
            print(task.kind, state['pose_index'] + 1, state['stage'], state['message'], flush=True)
        events.append(state)

    lease = peer.node.create_publisher(GoalInfo, LEASE, 1)
    handle = fixture.result(action.send_goal_async(task, feedback_callback=observe))
    assert handle.accepted
    future = handle.get_result_async()
    end = time.monotonic() + peer.preview['duration_s'] * 1.5 + 30
    interrupted = False
    try:
        while not future.done():
            assert time.monotonic() < end, events[-1:]
            if not no_lease and not (expire and interrupted):
                lease.publish(GoalInfo(goal_id=handle.goal_id, stamp=peer.node.get_clock().now().to_msg()))
            if not interrupted and any('jtc_goal' in event for event in events):
                interrupted = True
                assert not fixture.result(action.send_goal_async(task)).accepted
                if cancel or shutdown or expire:
                    switch = peer.node.create_client(SwitchController, '/controller_manager/switch_controller')
                    assert switch.wait_for_service(timeout_sec=3)
                    req = SwitchController.Request(deactivate_controllers=['arm_trajectory_controller'],
                                                   strictness=SwitchController.Request.STRICT)
                    assert not fixture.result(switch.call_async(req), 3).ok
                    peer.node.destroy_client(switch)
                    if shutdown:
                        assert control(peer, 'stop_server', task.kind)[task.kind] == 'stopping'
                    elif cancel:
                        assert fixture.result(handle.cancel_goal_async()).goals_canceling
            time.sleep(.025)
        result = future.result()
        print('Terminal', result.status, result.result.message, flush=True)
        record = json.loads(result.result.report_json)
        assert record['trace_id'] == bytes(handle.goal_id.uuid).hex() and record['trace_complete'], record
        assert record['command_id'] == task.command_id
        assert record['stop_verified'] and record['raw_frames'] >= len(events)
        assert record['outcome'] == ('canceled' if cancel or shutdown else
                                     'succeeded' if result.result.success else 'failed')
        assert all(a['sequence'] < b['sequence'] for a, b in zip(events, events[1:]))
        assert all(e['session'] == peer.preview['session'] for e in events)
        assert all(e['raw_frames'] == e['selected_frames'] + e['rejected_frames'] for e in events)
        assert record['raw_frames'] == record['selected_frames'] + record['rejected_frames']
        assert all(e['goal_uuid'] == record['trace_id'] and len(e['residual_nm']) == 6 and
                   len(e['model_effort_nm']) == 6 for e in events)
        assert result.result.stop_verified, result
        assert not fixture.result(action.send_goal_async(task)).accepted if not shutdown else True
        status = control(peer, 'get_status', task.kind)
        assert not status['locked'] and not status['owner'] and status['last']['terminal'], status
        assert status['last']['command_id'] == task.command_id
        return result, events
    finally:
        peer.node.destroy_publisher(lease)


def check_friction(peer):
    assert not peer.pos_vel_gravity
    assert not peer.errors and not peer.stops and not peer.model.fault_code
    assert max(abs(a-b) for a, b in zip(peer.model.position, [-.2, 0., 0., 0., 0., 0., -1.])) < .0001
    peer.simulate_friction = True
    action = ActionClient(peer.node, Identification, '/identification/friction/identify')
    assert action.wait_for_server(timeout_sec=6)
    task = goal(peer, 'friction')
    reply, events = run_goal(peer, action, task)
    assert reply.result.success and reply.status == GoalStatus.STATUS_SUCCEEDED
    assert {'FORWARD', 'REVERSE', 'PAIRING', 'FITTING', 'VERIFY_STOP'} <= {e['stage'] for e in events}
    report = json.loads(reply.result.report_json)
    assert report['kind'] == 'friction' and report['axis'] == 1 and len(report['bands']) >= 2, report
    assert report['applicable'], report
    assert all(x == 'MIT' and message.active_joint_mask == 127 for _, x, message in peer.frames)
    assert not peer.errors and not peer.stops and not peer.model.fault_code
    action.destroy()
    print('PASS friction uses standard MIT JTC, paired plateau samples and compensation')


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
    action = ActionClient(peer.node, Identification, ACTION)
    assert action.wait_for_server(timeout_sec=6)
    initial = list(peer.model.position)
    for bad in (dict(pose_count=18), dict(joint_mask=31), dict(speed=2.001),
                dict(profile='unknown'), dict(max_effort_nm=.001), dict(output_yaml_path='/tmp/invalid')):
        control(peer, 'preview', settings=dict(settings(peer), **bad), reject=True)
    invalid = Identification.Goal(kind='gravity', command_id='invalid', preview_id='invalid')
    assert not fixture.result(action.send_goal_async(invalid)).accepted
    drift = goal(peer)
    peer.feedback_position_override = initial[0] + .01
    time.sleep(.1)
    waiting = control(peer, 'get_status')['start_check']
    assert not waiting['ready'] and not waiting['invalidated'], waiting
    assert not fixture.result(action.send_goal_async(drift)).accepted
    peer.feedback_position_override = None
    invalidated = goal(peer)
    peer.feedback_position_override = initial[0] + .031
    fixture.wait_until(lambda: 'J1' in control(peer, 'get_status')['start_check']['invalidated'])
    peer.feedback_position_override = None
    fixture.wait_until(lambda: control(peer, 'get_status')['start_check']['ready'])
    assert not fixture.result(action.send_goal_async(invalidated)).accepted
    spike = goal(peer)
    peer.feedback_velocity_override = .021978
    fixture.wait_until(lambda: control(peer, 'get_status')['start_check']['reason'] == 'speed')
    assert not fixture.result(action.send_goal_async(spike)).accepted
    peer.feedback_velocity_override = None
    fixture.wait_until(lambda: control(peer, 'get_status')['start_check']['ready'])
    assert not control(peer, 'get_status')['start_check']['invalidated']
    assert not control(peer, 'get_status')['owner']
    print('PASS brief motion disarms, out-of-range excursion invalidates even after recovery')
    if full:
        reply, events = run_goal(peer, action, goal(peer))
        assert reply.status == GoalStatus.STATUS_SUCCEEDED and reply.result.success
        assert {e['pose_index'] for e in events if e['stage'] == 'CAPTURING'} == set(range(peer.count))
        report = json.loads(reply.result.report_json)
        assert report['rank'] == 10 and len(report['beta']) == 10 and report['applicable'], report
        assert report['validation_error'] < 1e-4 and report['baseline_error'] > .001, report
        print('PASS', peer.count, 'poses, validation', report['validation_error'],
              'condition', report['condition'], 'baseline', report['baseline_error'], flush=True)
    else:
        missing, events = run_goal(peer, action, goal(peer), no_lease=True)
        assert missing.status == GoalStatus.STATUS_ABORTED and not any(e['stage'] == 'MOVING' for e in events)
        assert max(abs(a-b) for a, b in zip(initial, peer.model.position)) < .0001
        for mode in ('cancel', 'expire', 'shutdown'):
            reply, events = run_goal(peer, action, goal(peer), **{mode: True})
            assert any(e['stage'] == 'MOVING' for e in events)
            expected = GoalStatus.STATUS_CANCELED if mode == 'cancel' else GoalStatus.STATUS_ABORTED
            assert reply.status == expected and not reply.result.success
            q = list(peer.model.position)
            time.sleep(.3)
            assert max(abs(a-b) for a, b in zip(q, peer.model.position)) < .0001
        fixture.wait_until(lambda: control(peer, 'get_status')['gravity'] == 'off')
        control(peer, 'start_server')
        assert action.wait_for_server(timeout_sec=6)
        if not peer.wide:
            check_arrival(peer, action, peer.node.create_publisher(GoalInfo, LEASE, 1))
    assert not peer.stops and not peer.errors, (len(peer.stops), peer.errors[:3])
    assert abs(initial[6] - peer.model.position[6]) < .0001
    drive = 'POS_VEL' if peer.pos_vel_gravity else 'MIT'
    assert all(d == drive and m.active_joint_mask == 127 for _, d, m in peer.frames)
    assert not peer.model.fault_code and peer.model.enabled_joint_mask == 127
    assert not json.loads(peer.trigger('trajectory_drive_status'))['hold_for_switch']
    if peer.pos_vel_gravity:
        assert all(m.control_mode == 2 and m.lease_id and all(v > 0 for v in m.velocity_limit)
                   for _, _, m in peer.frames)
    else:
        assert any(abs(v) > .1 for v in peer.frames[-1][2].effort)
    action.destroy()


def return_after_timeout(peer, command):
    """A user-requested RETURN after a failed pose, without the direct disable service."""
    action = ActionClient(peer.node, Identification, ACTION)
    lease = peer.node.create_publisher(GoalInfo, LEASE, 1)
    assert action.wait_for_server(timeout_sec=6)
    check_arrival(peer, action, lease, timeout_only=True)
    action.destroy()
    assert not peer.stops and peer.model.enabled_joint_mask == 127
    assert peer.model.position[0] > .35
    first = len(peer.frames)
    if peer.pos_vel_gravity:
        # The factory RETURN would be a MIT command. Use the ordinary JTC.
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
    parser.add_argument('--poses', choices=(12, 24), type=int, default=12)
    parser.add_argument('--wide', action='store_true', help='run the complete large-range gravity path')
    parser.add_argument('--home-start', action='store_true',
                        help='start wide gravity near HOME, add --wide to run the selected 12 or 24 poses')
    parser.add_argument('--preset', choices=['gravity', 'gravity_pos_vel', 'friction'], default='gravity')
    sampling = parser.add_mutually_exclusive_group()
    sampling.add_argument('--measured-j123', action='store_true', help='MIT measured sampling with J1–J3 offsets')
    sampling.add_argument('--measured', action='store_true', help='standard MIT with J1/J3 offsets')
    shutdown_case = parser.add_mutually_exclusive_group()
    shutdown_case.add_argument('--reset', action='store_true', help='only exercise simulated gravity reset cleanup')
    shutdown_case.add_argument('--return-after-timeout', action='store_true')
    args = parser.parse_args()
    if (args.reset or args.return_after_timeout) and (
            args.preset == 'friction' or args.full or args.wide or args.home_start):
        parser.error('shutdown tests require a standard gravity preset')
    if (args.measured or args.measured_j123) and (args.preset != 'gravity' or args.wide or args.home_start or not args.full):
        parser.error('measured sampling requires --full and standard MIT gravity')
    if args.preset == 'friction' and (args.full or args.wide or args.home_start):
        parser.error('--wide, --home-start and --full apply only to gravity')
    rclpy.init()
    peer = Peer(full_feedback=True, feedback_period=.004, status_period=.05)
    peer.wide = args.wide or args.home_start
    peer.pos_vel_gravity = args.preset == 'gravity_pos_vel'
    peer.measured = args.measured
    peer.measured_j123 = args.measured_j123
    peer.count = args.poses
    peer.speed_limit = speed_limit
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
            'enable_gripper:=true',
            'pos_vel_velocity_limit:=' + str(speed_limit),
            'gains_file:=' + str(package / 'config/arm_gripper_mit_gains.yaml')],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        assert client.wait_for_service(timeout_sec=15)
        fixture.wait_until(lambda: ready(peer, client, args.preset), 25, 'strict ID group activation')
        runtime = json.loads(peer.trigger('trajectory_drive_status'))
        assert runtime['identification'] == 'none'
        assert runtime['drive_mode'] == ('POS_VEL' if peer.pos_vel_gravity else 'MIT')
        assert runtime['identification_action_version'] == 2
        assert not runtime['identification_busy']
        for kind in ('gravity', 'friction'):
            assert control(peer, 'get_status', kind)[kind] == 'off'
            assert control(peer, 'start_server', kind)[kind] == 'ready'
        assert not control(peer, 'get_status')['owner']
        assert runtime['gravity_table_version'] == 2
        shutdown = ['ros2', 'run', 'microros_stm32h723_bridge', 'trajectory_shutdown.py',
                    '--manager-pid', str(runtime['manager_pid'])]
        if args.reset:
            action = ActionClient(peer.node, Identification, ACTION)
            assert action.wait_for_server(timeout_sec=6)
            assert run_goal(peer, action, goal(peer), cancel=True)[0].result.stop_verified
            action.destroy()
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
