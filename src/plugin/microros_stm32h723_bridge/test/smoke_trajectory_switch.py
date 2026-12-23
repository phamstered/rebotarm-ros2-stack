#!/usr/bin/env python3
"""Full profile switch under one Humble Manager. Isolated simulated STM32 only."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

# Import guards enforce loopback and an isolated domain before ROS initialization.
from smoke_trajectory_profiles import fixture, check_arm_constraints
from controller_manager_msgs.srv import ListControllers
from trajectory_session import Observer
import rclpy


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--count', type=int, choices=range(2, 51), default=3)
    parser.add_argument('--start', choices=('MIT', 'POS_VEL'), default='MIT')
    parser.add_argument('--manager-profile', action='store_true',
                        help='Use the installed trajectory discovery profile on the launch subtree only')
    parser.add_argument('--arm-only', action='store_true', help='Six-axis arm without gripper')
    args = parser.parse_args()
    gripper = 'false' if args.arm_only else 'true'
    fixture.MASK = mask = 63 if args.arm_only else 127
    rclpy.init(args=[])
    peer = fixture.Peer(full_feedback=True)
    proc = None
    observer = Observer()
    controllers = peer.node.create_client(ListControllers, '/controller_manager/list_controllers')
    directory = Path(fixture.get_package_share_directory('microros_stm32h723_bridge'))
    tools = directory.parents[1] / 'lib' / 'microros_stm32h723_bridge'
    runtime = lambda: json.loads(peer.trigger('trajectory_drive_status'))
    launch_env = os.environ.copy()
    if args.manager_profile:
        profile = directory / 'config' / 'fastdds_trajectory.xml'
        assert profile.is_file()
        launch_env.pop('FASTDDS_DEFAULT_PROFILES_FILE', None)
        launch_env['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(profile)
    drive = args.start
    with tempfile.TemporaryFile(mode='w+') as log:
        try:
            proc = subprocess.Popen(['ros2', 'launch', 'microros_stm32h723_bridge',
                                     'trajectory_' + drive.lower() + '.launch.py', 'enable_gripper:=' + gripper,
                                     'pos_vel_velocity_limit:=0.2'], start_new_session=True,
                                    stdout=log, stderr=subprocess.STDOUT, env=launch_env)
            assert controllers.wait_for_service(timeout_sec=20)

            def active():
                states = fixture.result(controllers.call_async(ListControllers.Request()), 5).controller
                expected = {'joint_state_broadcaster', 'arm_trajectory_controller'}
                if not args.arm_only:
                    expected.add('gripper_trajectory_controller')
                if drive == 'MIT':
                    expected.add('gravity_compensation_controller')
                return {c.name for c in states if c.state == 'active'} == expected

            fixture.wait_until(active, 30, 'initial profile active')
            initial = runtime()
            pid = initial['manager_pid']
            assert initial['resident_switch'] and initial['launch_drive_mode'] == drive
            epoch = initial['control_epoch']
            for cycle in range(args.count + 1):
                assert proc.poll() is None and active()
                check_arm_constraints(peer, drive)
                state = runtime()
                assert state['manager_pid'] == pid and state['drive_mode'] == drive and state['ready']
                assert state['control_epoch'] == epoch and state['launch_drive_mode'] == args.start
                assert not state['prepared'] and not state['motion_inhibited']
                assert bool(state['lease_id']) == (drive == 'POS_VEL')
                assert peer.model.control_epoch == epoch and peer.model.enabled_joint_mask == mask
                assert not peer.errors, peer.errors[:4]
                start = time.monotonic()
                peer.trigger('hold_for_switch')
                observer.check(['stationary', drive, mask, state['motor_speed_limit']], time.monotonic()+6.)
                peer.trigger('disable')
                fixture.wait_until(lambda: peer.model.disabled_verified and not peer.model.enabled_joint_mask,
                                   4, 'confirmed disable')
                stopped = time.monotonic()
                sequence = peer.model.last_command_sequence
                if cycle == args.count:
                    break
                before = len(peer.frames)
                stops = len(peer.stops)
                drive = 'POS_VEL' if drive == 'MIT' else 'MIT'
                speed = .18 if drive == 'POS_VEL' else .2
                cmd = [sys.executable, str(tools / 'trajectory_switch.py'), '--manager-pid', str(pid),
                       '--drive', drive, '--speed', str(speed), '--gripper', gripper, '--support-confirmed',
                       '--boot-id', str(peer.model.boot_id), '--control-epoch', str(epoch), '--disable-sequence']
                if cycle == 0:
                    bad = subprocess.run(cmd + [str(sequence+1)], capture_output=True, text=True, timeout=15)
                    assert bad.returncode and 'DISABLE receipt changed' in bad.stderr, bad.stderr
                    assert peer.model.disabled_verified and not peer.model.enabled_joint_mask
                    assert peer.model.control_epoch == epoch and runtime()['active']
                    assert len(peer.frames) == before and len(peer.stops) == stops
                    print('PASS wrong stop rejected before mutation', flush=True)
                begin = time.monotonic()
                subprocess.run(cmd + [str(sequence)], check=True, timeout=50)
                ready = time.monotonic()
                epoch += 1
                assert len(peer.stops) == stops and len(peer.frames) > before
                assert all(k == drive and m.active_joint_mask == mask for _, k, m in peer.frames[before:])
                first = peer.frames[before][2]
                assert first.sequence == sequence + 1, (first.sequence, sequence)
                if drive == 'POS_VEL':
                    assert all(abs(v-speed) < 1e-6 for v in first.velocity_limit[:6 if args.arm_only else 7])
                print(f'PASS transition={cycle+1} pid={pid} target={drive} epoch={epoch} '
                      f'hold_stop_ms={(stopped-start)*1000:.1f} cli_ms={(ready-begin)*1000:.1f}', flush=True)
            subprocess.run([sys.executable, str(tools / 'trajectory_shutdown.py'),
                            '--manager-pid', str(pid)], check=True, timeout=25)
            assert not fixture.result(controllers.call_async(ListControllers.Request())).controller
            assert not peer.errors and not peer.model.fault_code and peer.model.disabled_verified
            print(f'PASS resident shutdown pid={pid} final={drive}', flush=True)
        except BaseException:
            log.seek(0)
            print(log.read()[-3500:], flush=True)
            raise
        finally:
            if proc and proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                proc.wait(15)
            observer.node.destroy_node()
            peer.close()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
