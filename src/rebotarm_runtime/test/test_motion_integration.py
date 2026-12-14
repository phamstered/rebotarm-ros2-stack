"""C++ Runtime, Action and supervised service with only synthetic robot feedback."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rebotarm_interfaces.action import RunTask
from rebotarm_interfaces.srv import ManageTask

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "rebotarm_motion" / "test"))
from mock_robot import Robot


class RuntimeMotionTest(unittest.TestCase):
    def setUp(self):
        self.assertEqual(os.environ.get("ROS_DOMAIN_ID"), "187")
        self.assertEqual(os.environ.get("ROS_LOCALHOST_ONLY"), "1")
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.robot = Robot()
        self.addCleanup(self.robot.destroy_node)
        self.executor = MultiThreadedExecutor(num_threads=5)
        self.executor.add_node(self.robot)
        worker = threading.Thread(target=self.executor.spin, daemon=True)
        worker.start()
        self.addCleanup(worker.join, timeout=3)
        self.addCleanup(self.executor.shutdown)
        self.client = rclpy.create_node("motion_integration")
        self.addCleanup(self.client.destroy_node)
        self.service = self.client.create_client(ManageTask, "/rebotarm/runtime/manage")
        self.action = ActionClient(self.client, RunTask, "/rebotarm/runtime/run")
        self.addCleanup(self.action.destroy)
        self.home = tempfile.TemporaryDirectory()
        self.addCleanup(self.home.cleanup)
        plans = Path(self.home.name) / "plans"
        plans.mkdir()
        plan = dict(group_id="mock-only", label="test", preparation_duration_s=2., steps=[
            dict(id="a", label="one", positions=[.04, -.2, -.3, 0., 0., 0.],
                 motion_duration_s=0., hold_duration_s=4.),
            dict(id="b", label="two", positions=[.08, -.2, -.3, 0., 0., 0.],
                 motion_duration_s=2., hold_duration_s=0.)])
        (plans / "mock.json").write_text(json.dumps(plan))
        self.proc = subprocess.Popen([
            sys.argv[1], "--ros-args", "-p", "profile:=motion", "-p", f"plans:={plans}",
            "-p", "allow_remote_motion:=true"
        ], env=dict(os.environ, HOME=self.home.name))
        self.addCleanup(self.stop)
        self.assertTrue(self.service.wait_for_service(timeout_sec=12))
        self.assertTrue(self.action.wait_for_server(timeout_sec=8))
        time.sleep(4.5)  # Allow graph discovery, model validation and clock convergence.

    def stop(self):
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            self.proc.wait(timeout=5)

    def result(self, future, timeout=5):
        rclpy.spin_until_future_complete(self.client, future, timeout_sec=timeout)
        self.assertTrue(future.done())
        return future.result()

    def manage(self, op, key, session="browser"):
        request = ManageTask.Request(
            operation=op, session_id=session, command_id=key, kind="group",
            confirmation="ARMED", plan="mock", sent_at=self.client.get_clock().now().to_msg())
        return self.result(self.service.call_async(request))

    def wait_for(self, key, phase, heartbeat=False):
        end = time.monotonic() + 10
        while time.monotonic() < end:
            state = self.manage("observe", key).state
            if state.phase == phase or state.terminal:
                self.assertEqual(state.phase, phase, state.message)
                return state
            if heartbeat:
                self.manage("heartbeat", key)
            time.sleep(.15)
        self.fail(f"Expected {phase}, received {state}")

    def test_local_and_supervised_motion(self):
        goal = RunTask.Goal(command_id="local", kind="group", plan="mock")
        self.assertFalse(self.result(self.action.send_goal_async(goal)).accepted)
        goal.confirmation = "ARMED"
        handle = self.result(self.action.send_goal_async(goal))
        self.assertTrue(handle.accepted)
        self.assertFalse(self.manage("submit", "conflict").success)
        self.assertFalse(self.manage("cancel", "local").success)
        # No browser heartbeat. The 4 s hold outlasts a remote lease.
        state = self.result(handle.get_result_async(), 14).result.state
        self.assertEqual(state.phase, "succeeded", state.message)
        self.assertFalse(state.supervised)
        self.assertEqual(self.robot.executions, [.04, .08])
        self.assertFalse(self.result(self.action.send_goal_async(goal)).accepted)

        # A supervised owner disappears during the first hold. Observation
        # and somebody else's heartbeat cannot enable the second segment.
        self.assertTrue(self.manage("submit", "lost").success)
        self.assertFalse(self.manage("heartbeat", "lost", "other").success)
        lost = self.wait_for("lost", "canceled")
        self.assertTrue(lost.terminal and lost.supervised)
        self.assertEqual(self.robot.executions, [.04, .08, .04])
        self.assertFalse(self.manage("submit", "lost").success)
        self.assertEqual(self.manage("observe", "local").state.phase, "succeeded")

        self.assertTrue(self.manage("submit", "live").success)
        self.wait_for("live", "running", heartbeat=True)
        self.assertTrue(self.manage("pause", "live").success)
        self.wait_for("live", "paused", heartbeat=True)
        self.assertFalse(self.manage("resume", "live", "other").success)
        self.assertTrue(self.manage("resume", "live").success)
        self.assertTrue(self.wait_for("live", "succeeded", heartbeat=True).terminal)
        self.assertEqual(self.robot.executions, [.04, .08, .04, .04, .08])
        self.assertEqual(self.robot.planned, self.robot.executions)


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]], verbosity=2)
