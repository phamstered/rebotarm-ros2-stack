#!/usr/bin/env python3
"""Exercise installed full-arm launch profiles with mock MCU only (isolated DDS)."""
import json
import os
import signal
from pathlib import Path
import subprocess
import tempfile
import time

# Import enforces isolated domain and localhost before ROS initialization.
import smoke_managed_trajectory as fixture
from controller_manager_msgs.srv import ListControllers
from control_msgs.action import FollowJointTrajectory
from rcl_interfaces.srv import GetParameters, SetParameters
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
    params = peer.node.create_client(SetParameters, '/gravity_compensation_controller/set_parameters')
    try:
        assert params.wait_for_service(timeout_sec=5)

        def set_scales(joint3):
            param = Parameter('gravity_scales', value=[1., 1., joint3, 1., 1., 1.])
            req = SetParameters.Request(parameters=[param.to_parameter_msg()])
            return fixture.result(params.call_async(req)).results[0].successful

        assert not set_scales(float('nan'))
        assert set_scales(.9)
        fixture.wait_until(
            lambda: all(abs(float(m.effort[2]) - .9 * baseline) < .01 for m in holds()[-10:]),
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


def main():
    rclpy.init()
    peer = fixture.Peer(full_feedback=True)
    processes = []
    logs = []
    try:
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
                if drive == 'MIT' and cycle == 2:
                    package = Path(fixture.get_package_share_directory('microros_stm32h723_bridge'))
                    args.append('gains_file:=' + str(package / 'config/arm_gripper_mit_gains.yaml'))
                proc = subprocess.Popen(args,
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                processes.append(proc)
                assert client.wait_for_service(timeout_sec=20)
                expected = {'joint_state_broadcaster', 'arm_trajectory_controller', 'gripper_trajectory_controller'}
                if drive == 'MIT': expected.add('gravity_compensation_controller')
                def ready():
                    response = fixture.result(client.call_async(ListControllers.Request()), 4)
                    return {c.name for c in response.controller if c.state == 'active'} == expected
                fixture.wait_until(ready, 35, profile + ' active controllers')
                check_arm_constraints(peer, drive)
                runtime = json.loads(peer.trigger('trajectory_drive_status'))
                assert runtime['ready'] and runtime['drive_mode'] == drive and not runtime['motion_inhibited']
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
                start = time.monotonic()
                time.sleep(1.)
                frames = [(t, msg) for t, mode, msg in peer.frames if t >= start and mode == drive]
                assert len(frames) >= 60
                gaps = [b[0] - a[0] for a, b in zip(frames, frames[1:])]
                assert max(gaps) < .15
                if drive == 'MIT':
                    assert any(abs(m.effort[i]) > .001 for _, m in frames for i in range(6)), 'gravity never reached command'
                assert len(peer.stops) == initial_stops
                assert not peer.errors, peer.errors[:5]
                assert peer.model.fault_code == 0
                print(f'PASS cycle={cycle+1} {profile}: active={sorted(expected)}, 2 real JTC goals, '
                      f'{len(frames)} Hz max_gap={max(gaps)*1000:.1f}ms; no unintended DISABLE', flush=True)
                if drive == 'MIT':
                    check_mit_hold(peer, frames[-1][1], 'hold' if cycle == 0 else 'hold_for_switch')
                else:
                    peer.trigger('hold')
                    time.sleep(.3)
                peer.trigger('disable')
                fixture.wait_until(lambda: peer.model.disabled_verified and peer.model.enabled_joint_mask == 0)
                action.destroy()
                # Signal launch once; it forwards to its children. Signalling
                # its entire group as well sends two SIGINTs to Python/RSP.
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=20)
                assert proc.returncode in (0, 130, -signal.SIGINT)
                fixture.wait_until(lambda: not client.service_is_ready(), 45, 'old manager exited')
                peer.reboot_fixture()
    except Exception:
        for log in logs:
            log.flush(); log.seek(0); print(log.read(), flush=True)
        raise
    finally:
        for proc in processes: fixture.terminate(proc)
        peer.close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
