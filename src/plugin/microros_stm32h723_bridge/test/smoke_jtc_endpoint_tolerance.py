#!/usr/bin/env python3
"""Exercise deployed endpoint criteria in real JTC, with no physical hardware."""
from collections import deque
import copy
import gc
from pathlib import Path
import subprocess
import tempfile
import time

from smoke_managed_trajectory import (
    Peer, description, terminate, result, wait_until, rclpy, yaml,
    ActionClient, FollowJointTrajectory, JointTrajectoryPoint)
from control_msgs.msg import JointTrajectoryControllerState


def main():
    config_dir = Path(__file__).resolve().parents[1] / 'config'
    config = yaml.safe_load((config_dir / 'arm_controllers.yaml').read_text())
    controller = 'arm_trajectory_controller'
    parameters = copy.deepcopy(config[controller]['ros__parameters'])
    # Only the joint list changes; consume the actual shipped arm constraints.
    parameters['joints'] = ['joint1']
    rclpy.init()
    peer = None
    process = None
    try:
        with tempfile.TemporaryDirectory(prefix='jtc-endpoint-') as tmp:
            for drive in ('MIT', 'POS_VEL'):
                # Endpoint criteria are independent per drive, not a cross-mode
                # handover test. Do not carry teardown DDS samples/sequence state
                # from the previous simulated firmware session into this one.
                # Release the preceding fixture before starting the simulated
                # 100 ms firmware watchdog. Only the most recent state is used
                # here. Keep errors and explicit stops for the entire session.
                gc.collect()
                peer = Peer()
                def reset_feedback():
                    assert not peer.model.enabled_joint_mask
                    peer.frames = deque(maxlen=100)
                    peer.feedback_position_override = None
                    peer.feedback_velocity_override = None
                    peer.model.position[0] = -.2
                result(peer.executor.create_task(reset_feedback))
                path = Path(tmp) / 'controller.yaml'
                path.write_text(yaml.safe_dump({
                    'controller_manager': {'ros__parameters': {
                        'update_rate': 100, 'robot_description': description(drive),
                        controller: {'type': 'joint_trajectory_controller/JointTrajectoryController'}}},
                    controller: {'ros__parameters': parameters}}))
                files = ['--params-file', str(path)]
                if drive == 'MIT':
                    files += ['--params-file', str(config_dir / 'arm_trajectory_mit.yaml')]
                with open(Path(tmp) / (drive + '.log'), 'w+') as log:
                    process = subprocess.Popen(['ros2', 'run', 'controller_manager',
                        'ros2_control_node', '--ros-args', *files],
                        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                    try:
                        began = time.monotonic()
                        wait_until(lambda: any(t > began and mode == drive for t, mode, _ in peer.frames),
                                   20, 'hardware ready')
                        spawn = subprocess.run(['ros2', 'run', 'controller_manager', 'spawner',
                            controller, '--controller-manager-timeout', '15'],
                            stdout=log, stderr=subprocess.STDOUT, timeout=25)
                        assert spawn.returncode == 0
                        action = ActionClient(peer.node, FollowJointTrajectory,
                                              f'/{controller}/follow_joint_trajectory')
                        assert action.wait_for_server(timeout_sec=10)
                        states = deque(maxlen=1)
                        subscription = peer.node.create_subscription(
                            JointTrajectoryControllerState, f'/{controller}/controller_state',
                            states.append, 10)
                        stops = len(peer.stops)
                        cases = [(0., .012210, True), (0., -.036631, True),
                                 (0., .0999, True), (0., -.0999, True),
                                 (0., .1001, False), (0., -.1001, False),
                                 (.0501, 0., drive == 'MIT'), (-.0501, 0., drive == 'MIT'),
                                 (.0499, 0., True), (-.0499, 0., True),
                                 (-.019476, 0., True), (.016078, -.056166, True)]
                        if drive == 'MIT':
                            cases += [(.0999, 0., True), (-.0999, 0., True),
                                      (.1001, 0., False), (-.1001, 0., False)]
                        for position_bias, velocity_bias, success in cases:
                            def inject():
                                peer.feedback_position_override = -.2 + position_bias
                                peer.feedback_velocity_override = velocity_bias
                            result(peer.executor.create_task(inject))
                            # Prove the injected measurement reached the actual
                            # controller before starting a short stationary goal.
                            states.clear()
                            wait_until(lambda: states and states[-1].actual.velocities and
                                       abs(states[-1].actual.velocities[0] - velocity_bias) < 1e-5 and
                                       abs(states[-1].actual.positions[0] - (-.2 + position_bias)) < 1e-5,
                                       label='JTC received injected endpoint feedback')
                            goal = FollowJointTrajectory.Goal()
                            goal.trajectory.joint_names = ['joint1']
                            point = JointTrajectoryPoint()
                            point.positions = [-.2]
                            point.velocities = [0.]
                            # Settle the injected offset without violating the
                            # independent simulated hardware velocity cap.
                            point.time_from_start.sec = 1
                            goal.trajectory.points = [point]
                            handle = result(action.send_goal_async(goal))
                            assert handle.accepted
                            done = result(handle.get_result_async(), 6)
                            expected = 0 if success else FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
                            assert done.result.error_code == expected, (
                                drive, position_bias, velocity_bias, done.result.error_code,
                                done.result.error_string)
                            assert len(peer.stops) == stops, 'endpoint outcome emitted DISABLE'
                            assert not peer.errors, peer.errors
                            print(f'PASS {drive}: position_error={position_bias} rad, '
                                  f'velocity_error={velocity_bias} rad/s, result={expected}', flush=True)
                        peer.trigger('disable')
                        wait_until(lambda: peer.model.disabled_verified and not peer.model.enabled_joint_mask,
                                   label='explicit cleanup stop')
                        action.destroy()
                        peer.node.destroy_subscription(subscription)
                    except BaseException:
                        log.flush(); log.seek(0); print(log.read(), flush=True)
                        raise
                    finally:
                        terminate(process)
                        process = None
                        peer.close()
                        peer = None
    finally:
        if process is not None:
            terminate(process)
        if peer is not None:
            peer.close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
