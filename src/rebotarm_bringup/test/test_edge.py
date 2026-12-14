"""Bring up the installed stack without a desktop, Gateway or motor hardware."""
import os
import signal
import subprocess
import time
import uuid
from pathlib import Path

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rebotarm_interfaces.action import RunTask
from rebotarm_interfaces.msg import ObjectArray
from rebotarm_interfaces.srv import ManageTask
from sensor_msgs.msg import JointState


def test_edge_without_desktop(tmp_path, monkeypatch):
    assert os.environ.get('ROS_DOMAIN_ID') == '193'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    monkeypatch.setenv('HOME', str(tmp_path))
    monkeypatch.syspath_prepend(str(Path(get_package_share_directory('rebotarm_perception')) / 'test'))
    from synthetic_table import SyntheticTable

    rclpy.init(args=[])
    node = rclpy.create_node('autonomous_observation_test')
    log = tmp_path / 'launch.log'
    with log.open('w') as out:
        launch = subprocess.Popen(
            ['ros2', 'launch', 'rebotarm_bringup', 'edge.launch.py'],
            stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
    action = ActionClient(node, RunTask, '/rebotarm/runtime/run')
    status = node.create_client(ManageTask, '/rebotarm/runtime/manage')
    try:
        assert action.wait_for_server(timeout_sec=20.), log.read_text()
        assert status.wait_for_service(timeout_sec=5.), log.read_text()
        clock = node.create_publisher(JointState, '/stm32/joint_states', qos_profile_sensor_data)
        table = SyntheticTable(node)
        detections = []
        node.create_subscription(ObjectArray, '/rebotarm/perception/objects', detections.append, 1)

        def publish():
            feedback = JointState()
            feedback.header.stamp = node.get_clock().now().to_msg()
            clock.publish(feedback)
            table.publish(feedback.header.stamp)

        node.create_timer(.04, publish)

        def wait(predicate, timeout=8.):
            end = time.monotonic() + timeout
            while not predicate():
                assert launch.poll() is None and time.monotonic() < end, log.read_text()
                rclpy.spin_once(node, timeout_sec=.1)

        def resolve(future):
            wait(future.done)
            return future.result()

        wait(lambda: detections and detections[-1].status == 'ok')
        # Verify that the default launched processes have no actuation endpoint.
        names = node.get_node_names()
        assert 'rebotarm_runtime' in names and 'rebotarm_perception' in names
        assert not {'controller_manager', 'move_group', 'easy_debug_bridge'} & set(names)
        topics = [name for name, _ in node.get_topic_names_and_types()]
        assert not any('joint_commands' in topic or 'joint_trajectory' in topic for topic in topics)
        assert not any('motor_control' in name for name, _ in node.get_service_names_and_types())

        command = str(uuid.uuid4())
        handle = resolve(action.send_goal_async(RunTask.Goal(kind='inspect', command_id=command)))
        assert handle.accepted
        result = resolve(handle.get_result_async())
        assert result.status == GoalStatus.STATUS_SUCCEEDED
        state = result.result.state
        assert state.command_id == command and state.phase == 'succeeded'
        assert state.terminal and not state.supervised
        wait(lambda: len({(d.generation, d.sequence) for d in detections if d.boxes}) >= 3
             and detections[-1].boxes)
        reply = resolve(status.call_async(ManageTask.Request(operation='observe', command_id=command)))
        assert reply.success and reply.state.revision == state.revision
        assert not resolve(action.send_goal_async(
            RunTask.Goal(kind='inspect', command_id=command))).accepted
        capture = detections[-1]
        pick = RunTask.Goal(kind='pick', command_id=str(uuid.uuid4()), confirmation='ARMED',
                            generation=capture.generation, sequence=capture.sequence,
                            object_id=capture.boxes[0].id)
        assert not resolve(action.send_goal_async(pick)).accepted
        assert list(tmp_path.rglob('tasks.db'))
    finally:
        try:
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGINT)
                launch.wait(timeout=12)
            end = time.monotonic() + 5
            while time.monotonic() < end:
                if not {'rebotarm_runtime', 'rebotarm_perception'} & set(node.get_node_names()):
                    break
                time.sleep(.05)
            else:
                raise AssertionError('Headless nodes remained after shutdown')
        finally:
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGKILL)
                launch.wait()
            action.destroy()
            node.destroy_node()
            rclpy.shutdown()
    assert launch.returncode == 0, log.read_text()
