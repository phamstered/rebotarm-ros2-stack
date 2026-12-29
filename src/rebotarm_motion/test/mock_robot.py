"""Run the C++ backend against synthetic MCU, JTC, MoveIt and perception only."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
from ament_index_python.packages import get_package_share_directory
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers
from microros_stm32h723_bridge.msg import HardwareStatus
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rebotarm_interfaces.srv import SelectTarget
from rebotarm_interfaces.msg import TrackedTarget
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


ARM = [f"joint{n}" for n in range(1, 7)]
CONTROLLER = "arm_trajectory_controller"


def resource(package, path):
    return (Path(get_package_share_directory(package)) / path).read_text()


class Robot(Node):
    def __init__(self):
        super().__init__("move_group")
        self.callbacks = ReentrantCallbackGroup()
        self.positions = [0., -.2, -.3, 0., 0., 0.]
        self.moving_until = 0.
        self.executions = []
        self.selected = []
        self.released = []
        self.planned = []
        self.pending = None
        self.tracking = self.create_publisher(TrackedTarget, "/rebotarm/perception/target", 1)
        self._model()
        self.joints = self.create_publisher(JointState, "/stm32/joint_states", 10)
        self.broadcaster = self.create_publisher(JointState, "/joint_states", 10)
        self.jtc = self.create_publisher(
            JointTrajectoryControllerState, f"/{CONTROLLER}/controller_state", 10)
        self.hardware = self.create_publisher(HardwareStatus, "/stm32/status", 10)
        self.create_service(ListControllers, "/controller_manager/list_controllers",
                            self.controllers, callback_group=self.callbacks)
        self.create_service(SelectTarget, "/rebotarm/perception/select_target",
                            self.select, callback_group=self.callbacks)
        self.plan_server = ActionServer(self, MoveGroup, "/move_action", self.plan,
                                        callback_group=self.callbacks)
        self.execute_server = ActionServer(
            self, ExecuteTrajectory, "/execute_trajectory", self.execute,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=self.callbacks)
        self.create_timer(.025, self.publish)

    def _model(self):
        manager = "moveit_simple_controller_manager"
        finger = "gripper_finger_left_joint"
        robot = ET.fromstring(resource("rebotarm_gazebo", "urdf/rebotarm.urdf"))
        robot.extend(ET.fromstring(resource("rebotarm_moveit_config", "config/worktable.urdf")))
        params = {
            "robot_description": ET.tostring(robot, encoding="unicode"),
            "robot_description_semantic": resource("rebotarm_moveit_config", "config/rebotarm.srdf"),
            "moveit_manage_controllers": False,
            "moveit_controller_manager": f"{manager}/MoveItSimpleControllerManager",
            "trajectory_execution.allowed_start_tolerance": .01,
            f"{manager}.controller_names": [CONTROLLER],
            "debug_desk.gripper_position_scale": 1.,
            "debug_desk.gripper_position_offset": 0.,
            "debug_desk.gripper_lower": 0.,
            "debug_desk.gripper_upper": .05,
        }
        for name, joints in [(CONTROLLER, ARM), ("gripper_trajectory_controller", [finger])]:
            params[f"{manager}.{name}.type"] = "FollowJointTrajectory"
            params[f"{manager}.{name}.action_ns"] = "follow_joint_trajectory"
            params[f"{manager}.{name}.joints"] = joints
        for name in ARM + [finger]:
            prefix = f"robot_description_planning.joint_limits.{name}"
            params[f"{prefix}.max_velocity"] = .02 if name == finger else 2.
            params[f"{prefix}.max_acceleration"] = .04 if name == finger else 2.
            params[f"{prefix}.has_velocity_limits"] = True
            params[f"{prefix}.has_acceleration_limits"] = True
        for key, value in params.items():
            self.declare_parameter(key, value)

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        joints = JointState()
        joints.header.stamp = stamp
        joints.name = ARM
        joints.position = list(self.positions)
        joints.velocity = [.1 if time.monotonic() < self.moving_until else 0.] * 6
        joints.effort = [0.] * 6
        self.joints.publish(joints)
        self.broadcaster.publish(joints)
        state = JointTrajectoryControllerState()
        state.header.stamp = stamp
        state.joint_names = ARM
        state.actual.positions = state.desired.positions = joints.position
        state.actual.velocities = state.desired.velocities = joints.velocity
        self.jtc.publish(state)
        hw = HardwareStatus()
        hw.header.stamp = stamp
        hw.mode = HardwareStatus.MODE_TRACK
        hw.active_joint_mask = 63
        self.hardware.publish(hw)
        if self.pending and time.monotonic() > self.pending[0]:
            target = self.pending[1]
            target.mode = "uncertain"
            target.sequence += 1
            target.header.stamp = target.rgb_stamp = target.depth_stamp = stamp
            self.tracking.publish(target)
            self.pending = None

    def controllers(self, request, response):
        controller = ControllerState()
        controller.name = CONTROLLER
        controller.type = "joint_trajectory_controller/JointTrajectoryController"
        controller.state = "active"
        controller.claimed_interfaces = [
            joint + "/" + name for joint in ARM for name in ["position", "velocity"]]
        response.controller = [controller]
        return response

    def select(self, request, response):
        if request.release_target_id:
            self.released.append(request.release_target_id)
            response.success = True
            return response
        assert request.sequence == 7 and request.object_id == 1
        self.selected.append(request.generation)
        if request.generation == 22:
            time.sleep(.15)
        t = response.target
        t.generation = 20 if request.generation == 21 else request.generation
        t.sequence = 3
        t.object.id = request.object_id
        t.object.center.z = .08
        t.object.size.x = t.object.size.y = t.object.size.z = .04
        t.object.point_count = 100
        t.source_frame = "test_optical"
        t.source_to_target.rotation.w = 1.
        t.target_id = "uuid-" + str(request.generation)
        t.identity_valid = t.metric_ready = True
        t.mode = "rgbd"
        t.header.frame_id = "base_link"
        t.header.stamp = self.get_clock().now().to_msg()
        if request.generation == 23:
            t.header.stamp.sec -= 1
        t.rgb_stamp = t.depth_stamp = t.header.stamp
        if request.generation == 25:
            t.mode = "confirming"
            t.identity_valid = t.metric_ready = False
            self.pending = (time.monotonic() + .15, t)
        response.success = True
        return response

    def plan(self, handle):
        goal = handle.request.request
        assert goal.group_name == "arm" and handle.request.planning_options.plan_only
        q = [c.position for c in goal.goal_constraints[0].joint_constraints]
        self.planned.append(q[0])
        result = MoveGroup.Result()
        path = result.planned_trajectory.joint_trajectory
        path.joint_names = ARM
        for seconds, positions in [(0, goal.start_state.joint_state.position), (2, q)]:
            step = JointTrajectoryPoint()
            step.positions = list(positions)
            step.velocities = [0.] * 6
            step.accelerations = [0.] * 6
            step.time_from_start.sec = seconds
            path.points.append(step)
        result.error_code.val = 1
        handle.succeed()
        return result

    def execute(self, handle):
        path = handle.request.trajectory.joint_trajectory
        q = list(path.points[-1].positions)
        self.executions.append(q[0])
        result = ExecuteTrajectory.Result()
        if q[0] == .2:
            until = time.monotonic() + 4.
            while not handle.is_cancel_requested and time.monotonic() < until:
                time.sleep(.02)
            assert handle.is_cancel_requested
            # The action has canceled but independent joint feedback still
            # reports movement. Ownership must survive the 5 s stop timeout.
            self.moving_until = time.monotonic() + 6.5
            time.sleep(.12)
            result.error_code.val = -7
            handle.canceled()
        else:
            self.positions = q
            result.error_code.val = 1
            handle.succeed()
        return result


def run(binary):
    if os.environ.get("ROS_DOMAIN_ID") != "186" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("Isolated ROS domain 186, localhost only, required")
    rclpy.init()
    robot = Robot()
    executor = MultiThreadedExecutor(num_threads=5)
    executor.add_node(robot)
    worker = threading.Thread(target=executor.spin, daemon=True)
    worker.start()
    try:
        with tempfile.TemporaryDirectory() as tmp:
            # Synthetic perception exercises the full preview guard. There is
            # deliberately no gripper in this mock's MoveIt configuration.
            cfg = json.loads(resource("rebotarm_native_core", "config/visual_pick.json"))
            cfg.update(calibrated=True, scene_verified=True)
            path = Path(tmp) / "fixture.json"
            path.write_text(json.dumps(cfg))
            subprocess.run([binary, str(path)], check=True, timeout=62)
        assert robot.selected == [21, 22, 23, 24, 25], robot.selected
        assert sorted(robot.released) == [f"uuid-{n}" for n in robot.selected], robot.released
        assert robot.planned == [.05, .1, .05, .2], robot.planned
        assert robot.executions == robot.planned, robot.executions
    finally:
        executor.shutdown()
        worker.join(timeout=3)
        robot.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    run(sys.argv[1])
