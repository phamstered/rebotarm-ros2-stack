#!/usr/bin/env python3
"""Exercise installed full-arm launch profiles with mock MCU only (isolated DDS)."""
import json
import math
import os
import re
import signal
from pathlib import Path
import subprocess
import tempfile
import time

# Import enforces isolated domain and localhost before ROS initialization.
import smoke_managed_trajectory as fixture
from ament_index_python.packages import get_package_prefix
from controller_manager_msgs.srv import ListControllers
from control_msgs.action import FollowJointTrajectory
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from trajectory_msgs.msg import JointTrajectoryPoint
import rclpy

fixture.ROOT = '/stm32'
fixture.MASK = 127


def check_arm_constraints(peer, drive):
    """Read the configured JTC, including the launch-time parameter file order."""
    names = [f'constraints.joint{i}.goal' for i in range(1, 7)]
    names += ['constraints.stopped_velocity_tolerance', 'constraints.goal_time']
    client = peer.node.create_client(GetParameters, '/arm_trajectory_controller/get_parameters')
    try:
        assert client.wait_for_service(timeout_sec=5)
        reply = fixture.result(client.call_async(GetParameters.Request(names=names)))
        values = [v.double_value for v in reply.values]
        expected = [0.1 if drive == 'MIT' else 0.05] * 6 + [0.1, 2.0]
        assert values == expected, (drive, values, expected)
        print(f'PASS {drive} joint1–6 goal={values[0]} rad, '
              f'velocity={values[6]} rad/s, deadline={values[7]} s', flush=True)
    finally:
        peer.node.destroy_client(client)


def check_mit_hold(peer, track, service):
    """Exercise actual gravity controller, hardware plugin and masked frames."""
    def holds():
        return [msg for _, drive, msg in peer.frames[first:] if drive == 'MIT' and msg.mode == 0]

    first = len(peer.frames)
    peer.trigger(service)
    fixture.wait_until(lambda: len(holds()) >= 20, 3, 'MIT HOLD frames')
    baseline = float(track.effort[2])
    assert baseline < -5.1, f'joint3 clipping in TRACK: {baseline}'
    assert all(abs(float(m.effort[2]) - baseline) < .01 for m in holds())
    # Test lossless per-cycle refresh without moving the mock MCU. Use only a
    # reduction in compensation, via a service in this isolated test domain.
    params = peer.node.create_client(SetParametersAtomically, '/gravity_compensation_controller/set_parameters_atomically')
    try:
        assert params.wait_for_service(timeout_sec=5)

        def set_model(x):
            # Independent static basis of the URDF. Alter a first moment
            # in the mock only. The other columns stay coupled.
            beta = [-.90628230555, -.004061656, .570050542, -.149171711, .142275654,
                    -.02365671, .07926433, .000000732, .002507799, -.000706373]
            beta[2] = x
            args = [Parameter('gravity_beta', value=beta),
                    Parameter('gravity_enabled', value=True),
                    Parameter('expected_gravity_params', value=[0.] * 11)]
            req = SetParametersAtomically.Request(parameters=[p.to_parameter_msg() for p in args])
            return fixture.result(params.call_async(req)).result.successful

        assert not set_model(float('nan'))
        assert set_model(.55)
        fixture.wait_until(
            lambda: all(baseline + .02 < float(m.effort[2]) < baseline + .21 for m in holds()[-10:]),
            3, 'fresh gravity on latched MIT HOLD')
    finally:
        peer.node.destroy_client(params)
    frames = holds()
    after_latch = [msg for _, drive, msg in peer.frames[first:] if drive == 'MIT']
    assert all(m.mode == 0 for m in after_latch[after_latch.index(frames[0]):])
    assert all(m.active_joint_mask == 127 and m.effort[6] == 0 for m in frames)
    assert all(not any(m.velocity) and list(m.position) == list(frames[0].position) for m in frames)
    assert all(float(m.effort[2]) < -.89 * abs(baseline) for m in frames)
    assert all(m.kp[2] == 20. and m.kd[2] == 2. for m in frames)
    assert not peer.errors, peer.errors[:5]
    print(f'PASS MIT {service}: {len(frames)} frames, joint3 {baseline:.3f} -> '
          f'{frames[-1].effort[2]:.3f} Nm, zero velocity, position latched', flush=True)


def check_manager_rate(peer, expected):
    client = peer.node.create_client(GetParameters, '/controller_manager/get_parameters')
    try:
        assert client.wait_for_service(timeout_sec=5)
        reply = fixture.result(client.call_async(GetParameters.Request(names=['update_rate'])))
        assert reply.values[0].integer_value == expected, (expected, reply.values[0])
    finally:
        peer.node.destroy_client(client)


def cpu_time(pid):
    # Linux manager process only, summed across threads. One logical CPU = 100%.
    fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
    return (int(fields[11]) + int(fields[12])) / os.sysconf('SC_CLK_TCK')


def main():
    hz = int(os.environ.get('REBOTARM_SMOKE_RATE_HZ', '100'))
    window = float(os.environ.get('REBOTARM_SMOKE_SECONDS', '1'))
    assert hz in (100, 200, 250) and 1 <= window <= 120
    rclpy.init()
    selection = os.environ.get('REBOTARM_SMOKE_COMPACT')
    assert selection in (None, '0', '1')
    compact = selection == '1'
    translator = None
    # Keep the original fast mock when unspecified. For a direct A/B run,
    # both paths use the firmware's 50 ms minimum control-status interval.
    peer = fixture.Peer(full_feedback=True, feedback_period=.004, compact=compact,
                        status_period=.05 if selection is not None else 0.)
    processes = []
    logs = []
    try:
        if compact:
            package = 'microros_stm32h723_bridge'
            executable = Path(get_package_prefix(package)) / 'lib' / package / 'compact_joint_state_bridge'
            translator = subprocess.Popen([executable], start_new_session=True)
            processes.append(translator)
            fixture.wait_until(lambda: peer.node.count_publishers('/stm32/joint_states') == 1,
                               5, 'compact feedback translator')
        client = peer.node.create_client(ListControllers, '/controller_manager/list_controllers')
        with tempfile.TemporaryDirectory(prefix='trajectory-profiles-') as tmp:
            for cycle, drive in enumerate(('MIT', 'POS_VEL', 'MIT', 'POS_VEL')):
                # Replay observed endpoint residuals: q2/q3 above 0; calibrated
                # gripper -0.131 mm. Only startup seeds may normalize these.
                def reset_position():
                    peer.model.position = [-.05, .0043869, .0028610, -.016, .022, .081, .512512]
                fixture.result(peer.executor.create_task(reset_position))
                profile = 'trajectory_mit' if drive == 'MIT' else 'trajectory_pos_vel'
                log = open(Path(tmp) / f'{cycle}-{profile}.log', 'w+')
                logs.append(log)
                args = ['ros2', 'launch', 'microros_stm32h723_bridge',
                        profile + '.launch.py', 'enable_gripper:=true', 'pos_vel_velocity_limit:=0.2']
                if 'REBOTARM_SMOKE_RATE_HZ' in os.environ:
                    args.append(f'control_rate_hz:={hz}')
                if drive == 'MIT' and cycle == 2:
                    package = Path(fixture.get_package_share_directory('microros_stm32h723_bridge'))
                    args.append('gains_file:=' + str(package / 'config/arm_gripper_mit_gains.yaml'))
                # Keep the old firmware's short grant for a complete cycle.
                if cycle == 1:
                    peer.model.first_frame_timeout = .5
                first_frame = len(peer.frames)
                started = time.monotonic()
                proc = subprocess.Popen(args, env=dict(os.environ, REBOTARM_CONTROL_TIMING="1"),
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                processes.append(proc)
                assert client.wait_for_service(timeout_sec=20)
                expected = {'joint_state_broadcaster', 'arm_trajectory_controller', 'gripper_trajectory_controller'}
                if drive == 'MIT': expected.add('gravity_compensation_controller')
                def ready():
                    response = fixture.result(client.call_async(ListControllers.Request()), 4)
                    return {c.name for c in response.controller if c.state == 'active'} == expected
                fixture.wait_until(ready, 35, profile + ' active controllers')
                # Exercise the scheduling-sensitive startup window as well as steady state.
                fixture.wait_until(lambda: f'{drive} controllers active:' in Path(log.name).read_text(),
                                   5, 'strict controller switch readback')
                launch_ms = (time.monotonic() - started) * 1000
                events = Path(log.name).read_text()
                snapshot = re.search(
                    rf'{drive} manager_pid=(\d+) graph_ms=\d+ match_ms=\d+ snapshot_ms=\d+', events)
                assert snapshot, 'no manager discovery timings'
                markers = [snapshot.group(), f'{drive} controllers preloaded', f'{drive} RT loop ready',
                           f'Drive {drive} verified', f'{drive} first hold published',
                           f'{drive} first hold acknowledged',
                           f'{drive} hold confirmed; starting trajectory controllers',
                           f'{drive} controllers active:']
                assert all(m in events for m in markers), markers
                order = [events.index(m) for m in markers]
                assert order == sorted(order), order
                if drive == 'POS_VEL':
                    # First measured hold from write(), not a previous JTC reference.
                    first = peer.frames[first_frame][2]
                    assert abs(first.position[0] + .05) < 1e-5
                    assert not any(first.position[1:3])
                fixture.wait_until(lambda: len(peer.frames) >= first_frame + 30, 3, 'startup frames')
                times = [t for t, mode, _ in peer.frames[first_frame:] if mode == drive]
                startup_gap = max(b - a for a, b in zip(times, times[1:]))
                assert startup_gap < .1, (drive, 'startup gap', startup_gap)
                check_manager_rate(peer, hz)
                check_arm_constraints(peer, drive)
                runtime = json.loads(peer.trigger('trajectory_drive_status'))
                assert int(snapshot.group(1)) == runtime['manager_pid']
                print(f'READY cycle={cycle+1} {snapshot.group()} launch_to_active_ms={launch_ms:.0f}', flush=True)
                assert runtime['ready'] and runtime['drive_mode'] == drive and not runtime['motion_inhibited']
                assert runtime['last_publish_seq'] and runtime['gap_end_seq'] and runtime['max_publish_gap_us'] > 0
                action = ActionClient(peer.node, FollowJointTrajectory,
                                      '/arm_trajectory_controller/follow_joint_trajectory')
                assert action.wait_for_server(timeout_sec=10)
                initial_stops = len(peer.stops)
                for target in (-.08, -.04):
                    goal = FollowJointTrajectory.Goal()
                    goal.trajectory.joint_names = ['joint' + str(i) for i in range(1, 7)]
                    point = JointTrajectoryPoint()
                    point.positions = [target, -.02, -.02, -.016, .022, .081]
                    point.time_from_start.sec = 2
                    goal.trajectory.points = [point]
                    handle = fixture.result(action.send_goal_async(goal))
                    assert handle.accepted
                    result = fixture.result(handle.get_result_async(), 10)
                    assert result.result.error_code == 0, result.result.error_string
                # Extend only the first paired MIT/POS_VEL runs for the long comparison.
                duration = window if cycle < 2 else 1.
                manager = runtime['manager_pid']
                cpu_start = cpu_time(manager)
                bridge_start = cpu_time(translator.pid) if translator else 0.
                start = time.monotonic()
                time.sleep(duration)
                end = time.monotonic()
                elapsed = end - start
                cpu = 100 * (cpu_time(manager) - cpu_start) / elapsed
                bridge_cpu = 100 * (cpu_time(translator.pid) - bridge_start) / elapsed if translator else 0.
                frames = [(t, msg) for t, mode, msg in peer.frames
                          if start <= t < end and mode == drive]
                assert len(frames) >= 60
                timing = json.loads(peer.trigger('control_timing'))
                assert timing['unit'] == 'us' and timing['clock'] == 'steady'
                assert timing['last_sequence'] and timing['last_publish_us'] > 0
                for key in ('read', 'read_lock', 'update_window', 'write', 'publish_lock',
                            'publish', 'feedback_callback', 'feedback_lock', 'feedback_age',
                            'read_period', 'publish_period'):
                    series = timing[key]
                    assert series['count'] >= 60, (key, series)
                    assert 0 <= series['p50'] <= series['p95'] <= series['p99'] <= series['max']
                gaps = [b[0] - a[0] for a, b in zip(frames, frames[1:])]
                gaps += [frames[0][0] - start, end - frames[-1][0]]
                rate = len(frames) / elapsed
                p99 = sorted(gaps)[math.ceil(len(gaps) * .99) - 1]
                print(f'MEASURE {drive} target={hz} duration={elapsed:.3f}s rx={rate:.2f}Hz '
                      f'p99={p99 * 1000:.3f}ms max={max(gaps) * 1000:.3f}ms '
                      f'cpu={cpu:.1f}% converter_cpu={bridge_cpu:.1f}% compact={int(compact)} '
                      f'callback_to_read_p99_us={timing["feedback_age"]["p99"]} '
                      f'write_p99_us={timing["write"]["p99"]}', flush=True)
                if duration >= 60 or hz != 100:
                    assert abs(rate / hz - 1) <= .05, (rate, hz)
                assert max(gaps) < .15
                if drive == 'MIT':
                    assert any(abs(m.effort[i]) > .001 for _, m in frames for i in range(6)), 'gravity never reached command'
                assert len(peer.stops) == initial_stops
                assert not peer.errors, peer.errors[:5]
                assert peer.model.fault_code == 0
                print(f'PASS cycle={cycle+1} {profile}: active={sorted(expected)}, 2 real JTC goals, '
                      f'startup_gap={startup_gap*1000:.1f}ms {rate:.1f} Hz max_gap={max(gaps)*1000:.1f}ms; no unintended DISABLE', flush=True)
                if drive == 'MIT':
                    check_mit_hold(peer, frames[-1][1], 'hold' if cycle == 0 else 'hold_for_switch')
                else:
                    peer.trigger('hold')
                    time.sleep(.3)
                peer.trigger('disable')
                fixture.wait_until(lambda: peer.model.disabled_verified and peer.model.enabled_joint_mask == 0)
                if drive == 'POS_VEL':
                    fixture.wait_until(lambda: 'POS_VEL explicit DISABLE received' in Path(log.name).read_text(),
                                       3, 'explicit shutdown receipt')
                action.destroy()
                # Release interfaces only after explicit, independently verified output-off.
                stops_after_disable = len(peer.stops)
                subprocess.run(['ros2', 'run', 'microros_stm32h723_bridge', 'trajectory_shutdown.py',
                                '--manager-pid', str(runtime['manager_pid'])], check=True, timeout=20)
                assert not fixture.result(client.call_async(ListControllers.Request()), 4).controller
                assert peer.model.disabled_verified and not peer.model.enabled_joint_mask
                assert not peer.model.lease_id and len(peer.stops) == stops_after_disable
                # Signal launch once; it forwards to its children. Signalling
                # its entire group as well sends two SIGINTs to Python/RSP.
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=20)
                assert proc.returncode in (0, 130, -signal.SIGINT)
                if drive == 'POS_VEL':
                    events = Path(log.name).read_text()
                    assert 'POS_VEL explicit DISABLE received' in events
                    assert 'Motion inhibited:' not in events
                fixture.wait_until(lambda: not client.service_is_ready(), 45, 'old manager exited')
                peer.reboot_fixture()

            # Lose every startup command while still receiving MCU status.
            # No motion controller may start on a service ACK alone.
            peer.model.first_frame_timeout = .5
            peer.drop_commands = True
            stops = len(peer.stops)
            log = open(Path(tmp) / 'lost-first-frame.log', 'w+')
            logs.append(log)
            proc = subprocess.Popen(['ros2', 'launch', 'microros_stm32h723_bridge',
                                     'trajectory_pos_vel.launch.py', 'enable_gripper:=true',
                                     f'control_rate_hz:={hz}'],
                                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            processes.append(proc)
            fixture.wait_until(lambda: 'POS_VEL startup stopped:' in Path(log.name).read_text(),
                               25, 'rejection after first frame loss')
            events = Path(log.name).read_text()
            assert 'POS_VEL first hold published' in events
            assert 'POS_VEL first hold acknowledged' not in events
            assert 'reason=lease revoked phase=awaiting_first_ack' in events
            assert 'expected_lease=' in events and ' lease=0 ' in events and 'firmware_seq=' in events
            state = json.loads(peer.trigger('trajectory_drive_status'))
            assert state['motion_inhibited'] and not state['ready'] and not state['first_pos_vel_ack']
            controllers = fixture.result(client.call_async(ListControllers.Request()), 4).controller
            assert 'POS_VEL controllers preloaded' in events
            assert 'starting trajectory controllers' not in events
            assert {c.name for c in controllers} == {
                'joint_state_broadcaster', 'arm_trajectory_controller', 'gripper_trajectory_controller',
                'arm_teleop_controller', 'gravity_compensation_controller', 'joint4_calibration_controller',
                'vla_position_controller'}
            assert all(c.state == 'inactive' and not c.claimed_interfaces for c in controllers)
            assert not peer.model.enabled_joint_mask and not peer.model.lease_id and len(peer.stops) == stops
            print('PASS dropped initial POS_VEL frames: lease revoked, all controllers inactive and unclaimed, no automatic DISABLE', flush=True)
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=20)
    except Exception:
        for log in logs:
            log.flush(); log.seek(0); print(log.read(), flush=True)
        raise
    finally:
        for proc in reversed(processes): fixture.terminate(proc)
        peer.close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
