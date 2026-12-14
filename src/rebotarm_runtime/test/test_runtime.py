"""ROS service, Action and crash recovery smoke. No actuators or control publishers."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

import rclpy
from rclpy.action import ActionClient
from rebotarm_interfaces.action import RunTask
from rebotarm_interfaces.msg import ObjectArray
from rebotarm_interfaces.srv import ManageTask


class RuntimeTest(unittest.TestCase):
    def setUp(self):
        self.assertEqual(os.environ.get("ROS_DOMAIN_ID"), "192")
        self.assertEqual(os.environ.get("ROS_LOCALHOST_ONLY"), "1")
        self.home = tempfile.TemporaryDirectory()
        self.addCleanup(self.home.cleanup)
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        self.node = rclpy.create_node("runtime_test")
        self.addCleanup(self.node.destroy_node)
        self.pub = self.node.create_publisher(ObjectArray, "/rebotarm/perception/objects", 1)
        self.client = self.node.create_client(ManageTask, "/rebotarm/runtime/manage")
        self.action = ActionClient(self.node, RunTask, "/rebotarm/runtime/run")
        self.addCleanup(self.action.destroy)
        self.launch()

    def launch(self):
        self.proc = subprocess.Popen([sys.argv[1]], env=dict(os.environ, HOME=self.home.name))
        self.addCleanup(self.stop, self.proc)
        self.assertTrue(self.client.wait_for_service(timeout_sec=15))
        self.assertTrue(self.action.wait_for_server(timeout_sec=10))

    @staticmethod
    def stop(proc):
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=5)

    def result(self, future):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5)
        self.assertTrue(future.done())
        return future.result()

    def manage(self, operation, command_id="", session="one", kind="inspect", stale=False):
        req = ManageTask.Request(operation=operation, command_id=command_id,
                                 kind=kind, session_id=session, confirmation="ARMED")
        if not stale:
            req.sent_at = self.node.get_clock().now().to_msg()
        return self.result(self.client.call_async(req))

    def emit(self, seq, generation=2):
        msg = ObjectArray(sequence=seq, generation=generation, status="empty")
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        self.pub.publish(msg)
        time.sleep(.10)

    def test_runtime(self):
        self.assertEqual(self.manage("observe").state.phase, "idle")
        self.assertFalse(self.manage("submit", "stale", stale=True).success)
        self.assertFalse(self.manage("submit", "bad", kind="group").success)
        self.assertFalse(self.manage("submit", "raw", kind="motor").success)
        self.assertTrue(self.manage("submit", "leased").success)
        self.assertFalse(self.manage("submit", "conflict").success)
        self.assertFalse(self.manage("cancel", "leased", "two").success)
        self.assertFalse(self.manage("heartbeat", "leased", "two").success)
        self.assertTrue(self.manage("heartbeat", "leased").success)
        end = time.monotonic() + 6
        while time.monotonic() < end:
            state = self.manage("observe").state
            if state.terminal:
                break
            time.sleep(.15)
        self.assertEqual(state.phase, "canceled")
        self.assertEqual(self.manage("heartbeat", "leased").state.phase, "canceled")
        self.assertFalse(self.manage("submit", "leased").success)
        self.assertFalse(self.manage("observe", "missing").success)
        goal = RunTask.Goal(command_id="autonomous", kind="inspect")
        handle = self.result(self.action.send_goal_async(goal))
        self.assertTrue(handle.accepted)
        self.assertFalse(self.manage("cancel", "autonomous").success)
        self.assertFalse(self.manage("heartbeat", "autonomous").success)
        time.sleep(3.25)
        invalid = ObjectArray(sequence=1, generation=1, status="ok")
        invalid.header.frame_id = "base_link"
        invalid.header.stamp.sec = -1
        self.pub.publish(invalid)
        self.emit(1)
        self.emit(1)
        self.emit(2, 3)
        self.emit(3, 3)
        self.assertTrue(self.manage("observe").state.busy)
        self.emit(4, 3)
        state = self.result(handle.get_result_async()).result.state
        self.assertEqual(state.phase, "succeeded")
        self.assertFalse(state.supervised)
        goal.command_id = "cancel-local"
        cancel = self.result(self.action.send_goal_async(goal))
        self.assertTrue(self.result(cancel.cancel_goal_async()).goals_canceling)
        self.assertEqual(self.result(cancel.get_result_async()).result.state.phase, "canceled")
        self.assertTrue(self.manage("submit", "interrupted").success)
        self.stop(self.proc)
        self.assertEqual(self.proc.returncode, 0)
        until = time.monotonic() + 5
        while self.client.service_is_ready() and time.monotonic() < until:
            time.sleep(.05)
        self.launch()
        self.assertEqual(self.manage("observe", "interrupted").state.phase, "failed")
        self.assertFalse(self.manage("submit", "interrupted").success)
        self.assertEqual(self.manage("observe", "autonomous").state.phase, "succeeded")
        self.assertEqual(self.manage("observe", "leased").state.phase, "canceled")
        self.assertTrue(list(Path(self.home.name).rglob("tasks.db")))


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]], verbosity=2)
