#!/usr/bin/env python3
"""Run the installed POS_VEL home command on a real JTC and an isolated simulated MCU."""
import importlib.util
import json
from pathlib import Path
import signal
import subprocess
import tempfile

import smoke_managed_trajectory as fixture  # Enforces localhost and isolated domain before rclpy.
from ament_index_python.packages import get_package_prefix
from controller_manager_msgs.srv import ListControllers
import rclpy

fixture.ROOT = '/stm32'
fixture.MASK = 127
PACKAGE = 'microros_stm32h723_bridge'


def main():
    tool = Path(get_package_prefix(PACKAGE)) / 'lib' / PACKAGE / 'trajectory_session.py'
    spec = importlib.util.spec_from_file_location('session', tool)
    session = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(session)
    rclpy.init()
    peer = fixture.Peer(full_feedback=True)
    proc = None
    try:
        client = peer.node.create_client(ListControllers, '/controller_manager/list_controllers')

        def ready():
            reply = fixture.result(client.call_async(ListControllers.Request()), 4)
            return {c.name for c in reply.controller if c.state == 'active'} == {
                'joint_state_broadcaster', 'arm_trajectory_controller', 'gripper_trajectory_controller'}

        session.request(['preflight', 'POS_VEL', 127, .2])
        assert session.request('hardware')['mode'] == 3
        assert session.request('motor')['disabled_verified'] and not peer.stops
        with tempfile.TemporaryDirectory(prefix='trajectory-home-') as directory:
            logfile = Path(directory) / 'profile.log'
            with logfile.open('w') as log:
                proc = subprocess.Popen(
                    ['ros2', 'launch', PACKAGE, 'trajectory_pos_vel.launch.py',
                     'enable_gripper:=true', 'pos_vel_velocity_limit:=0.2'],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                try:
                    assert client.wait_for_service(timeout_sec=20)
                    fixture.wait_until(ready, 35, 'POS_VEL active controllers')
                    # The default simulated position is -0.2 rad on joint1 and -1 rad on joint7.
                    assert abs(peer.model.position[0] + .2) < .001
                    first = len(peer.frames)
                    manager_pid = json.loads(peer.trigger('trajectory_drive_status'))['manager_pid']
                    assert session.request('runtime')['manager_pid'] == manager_pid
                    session.request(['ready', 'POS_VEL', 127, .2])
                    assert len(session.request('controllers')) == 7
                    assert session.request('components') == [['Stm32H723ArmSystem', 'label=active']]
                    assert ['joint1/position', '[available]', '[claimed]'] in session.request('interfaces')
                    command = ['ros2', 'run', PACKAGE, 'trajectory_home.py',
                               '--support-confirmed', '--manager-pid']
                    rejected = subprocess.run(command + [str(manager_pid + 1)],
                                              capture_output=True, text=True, timeout=15)
                    assert rejected.returncode != 0 and 'expected managed controller PID' in rejected.stderr, rejected
                    assert not peer.stops and abs(peer.model.position[0] + .2) < .001
                    outcome = subprocess.run(command + [str(manager_pid)],
                                             capture_output=True, text=True, timeout=90)
                    print(outcome.stdout, outcome.stderr, flush=True)
                    assert outcome.returncode == 0 and 'HOME_OK POS_VEL' in outcome.stdout
                    assert peer.model.disabled_verified and peer.model.enabled_joint_mask == 0
                    assert not peer.model.lease_id and peer.stops and not peer.errors, peer.errors
                    assert all(abs(q) <= .05 for q in peer.model.position[:6])
                    frames = peer.frames[first:]
                    assert any(-.18 < f.position[0] < -.02 for _, _, f in frames)
                    assert all(d == 'POS_VEL' and abs(f.position[6] + 1.) < .001 for _, d, f in frames)
                    print('PASS POS_VEL home with unchanged gripper and verified global DISABLE', flush=True)
                    subprocess.run(['ros2', 'run', PACKAGE, 'trajectory_shutdown.py',
                                    '--manager-pid', str(manager_pid)], check=True, timeout=30)
                    assert not fixture.result(client.call_async(ListControllers.Request()), 4).controller
                    proc.send_signal(signal.SIGINT)
                    proc.wait(timeout=20)
                except Exception:
                    print(logfile.read_text(), flush=True)
                    raise
    finally:
        if proc is not None:
            fixture.terminate(proc)
        peer.close()
        rclpy.shutdown()
    try:
        session.request('motor', 5)
    except RuntimeError as exc:
        assert 'no fresh progressing feedback' in str(exc), exc
    else:
        raise AssertionError('observer returned cached feedback after publisher shutdown')
    print('PASS shared observer rejects stale data', flush=True)


if __name__ == '__main__':
    main()
