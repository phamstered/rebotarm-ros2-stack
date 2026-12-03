#!/usr/bin/env python3
"""Opt-in physical JTC verification: only joint1 and joint7, no automatic DISABLE on errors."""
import argparse, json, math, os, signal, subprocess, threading, time
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.action import ActionClient
from ament_index_python.packages import get_package_share_directory
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from microros_stm32h723_bridge.msg import (
    MotorControlStatus,
    JointCommand,
    JointCommandMasked,
    JointCommandV2,
)

FEEDBACK_SPEED_BASE = 0.30
FEEDBACK_SPEED_TOLERANCE = 0.10
FEEDBACK_SPEED_TRIP = round(FEEDBACK_SPEED_BASE * (1 + FEEDBACK_SPEED_TOLERANCE), 6)

MASK = 65
NAMES = ["joint1", "gripper_finger_left_joint"]
SCALE = -0.008612826752
OFFSET = 0.004282757541


def plan_targets(initial, robot_limits, firmware_min, firmware_max, span=1.0):
    if (
        len(initial) != 2
        or not all(math.isfinite(v) for v in initial)
        or not math.isfinite(span)
        or not 0 < span <= 1.0
    ):
        raise ValueError("invalid test span or feedback")
    target = []
    for k, i in enumerate((0, 6)):

        def permitted(raw):
            q = raw if i == 0 else raw * SCALE + OFFSET
            return (
                robot_limits[k][0] <= q <= robot_limits[k][1]
                and firmware_min[i] + 0.01 <= raw <= firmware_max[i] - 0.01
            )

        if not permitted(initial[k]):
            raise ValueError("initial position outside test limits")
        preferred = 1 if i == 0 else -1
        candidates = [initial[k] + preferred * span, initial[k] - preferred * span]
        valid = [q for q in candidates if permitted(q)]
        if not valid:
            raise ValueError(
                "requested full span cannot fit joint" + str(i + 1) + " limits"
            )
        target.append(valid[0])
    return [target, list(initial)]


def motion_duration(current, target, speed=0.2):
    if (
        len(current) != 2
        or len(target) != 2
        or not all(math.isfinite(v) for v in current + target)
        or not 0 < speed <= 0.2
    ):
        raise ValueError("invalid timing input")
    # Slow the 1 rad test to ~20 s; retain the .2 command cap; feedback trip includes explicit 10% tolerance.
    return max(
        3, math.ceil(4 * max(abs(a - b) for a, b in zip(current, target)) / speed)
    )


class Bench:
    def __init__(self, out, joint1_track_kp=40.0):
        self.joint1_track_kp = joint1_track_kp
        self.samples = []
        self.sample_at = 0.0
        self.speed_events = []
        self.speed_trip = None
        self.out = out
        self.events = []
        self.status = None
        self.joints = None
        self.at = 0.0
        self.jat = 0.0
        self.frames = []
        self.disables = []
        self.violations = []
        self.baseline = None
        self.process = None
        self.logs = []
        self.node = rclpy.create_node("physical_jtc_joint1_joint7_bench")
        self.node.create_subscription(
            MotorControlStatus,
            "/stm32/motor_control_status",
            self.receive_status,
            qos_profile_sensor_data,
        )
        self.node.create_subscription(
            JointState,
            "/stm32/joint_states",
            self.receive_joints,
            qos_profile_sensor_data,
        )
        self.node.create_subscription(
            JointCommand,
            "/stm32/joint_commands",
            lambda m: self.disables.append((time.monotonic(), m.mode, m.sequence)),
            qos_profile_sensor_data,
        )
        self.node.create_subscription(
            JointCommandMasked,
            "/stm32/joint_commands_masked",
            lambda m: self.receive_frame("MIT", m),
            qos_profile_sensor_data,
        )
        self.node.create_subscription(
            JointCommandV2,
            "/stm32/joint_commands_v2",
            lambda m: self.receive_frame("POS_VEL", m),
            qos_profile_sensor_data,
        )
        self.stop_pub = self.node.create_publisher(
            JointCommand, "/stm32/joint_commands", qos_profile_sensor_data
        )
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin)
        self.thread.start()

    def event(self, kind, **data):
        row = dict(event=kind, time=time.time(), **data)
        self.events.append(row)
        print(json.dumps(row, default=float), flush=True)
        (self.out / "events.json").write_text(
            json.dumps(self.events, indent=2, default=float)
        )

    def receive_status(self, m):
        self.status = m
        self.at = time.monotonic()
        if m.enabled_joint_mask & ~MASK:
            self.violations.append("unselected axis enabled")

    def receive_joints(self, m):
        self.joints = m
        self.jat = time.monotonic()
        for name in NAMES:
            i = m.name.index(name)
            v = float(m.velocity[i])
            if abs(v) > 0.2:
                self.speed_events.append(
                    dict(
                        stamp=m.header.stamp.sec + m.header.stamp.nanosec / 1e9,
                        joint=name,
                        velocity=v,
                        position=float(m.position[i]),
                    )
                )
        if self.jat - self.sample_at >= 0.05:
            self.sample_at = self.jat
            self.samples.append(
                dict(
                    monotonic=self.jat,
                    stamp=m.header.stamp.sec + m.header.stamp.nanosec / 1e9,
                    names=list(m.name),
                    position=list(m.position),
                    velocity=list(m.velocity),
                    effort=list(m.effort),
                )
            )

    def receive_frame(self, drive, m):
        self.frames.append((time.monotonic(), drive, m))
        if m.active_joint_mask != MASK:
            self.violations.append("unexpected command mask")
        fields = (
            ["position", "velocity_limit"]
            if drive == "POS_VEL"
            else ["position", "velocity", "kp", "kd", "effort"]
        )
        if any(not math.isfinite(v) for k in fields for v in getattr(m, k)):
            self.violations.append("nonfinite command")
        if drive == "MIT" and any(abs(m.velocity[i]) > 0.200001 for i in (0, 6)):
            self.violations.append("MIT trajectory velocity exceeded .2rad/s")
        if any(getattr(m, k)[i] != 0 for k in fields for i in range(1, 6)):
            self.violations.append("unselected command field nonzero")
        if drive == "POS_VEL" and any(
            abs(m.velocity_limit[i] - 0.2) > 1e-6 for i in (0, 6)
        ):
            self.violations.append("incorrect speed cap")

    def wait(self, predicate, label, timeout=12, healthy=False):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if healthy:
                self.health()
                if self.process and self.process.poll() is not None:
                    raise RuntimeError(
                        "controller process exited " + str(self.process.returncode)
                    )
            if predicate():
                return
            time.sleep(0.01)
        raise RuntimeError("timeout: " + label)

    def health(self, allow_fault=False):
        if self.violations:
            raise RuntimeError(self.violations[-1])
        if (
            self.status is None
            or self.joints is None
            or time.monotonic() - min(self.at, self.jat) > 0.3
        ):
            raise RuntimeError("feedback stale")
        for m in (self.status, self.joints):
            age = (
                self.node.get_clock().now().nanoseconds
                - (m.header.stamp.sec * 10**9 + m.header.stamp.nanosec)
            ) / 1e9
            if not -0.05 <= age < 0.5:
                raise RuntimeError("source timestamp stale")
        if not all(
            math.isfinite(v)
            for v in list(self.joints.position) + list(self.joints.velocity)
        ):
            raise RuntimeError("nonfinite joint feedback")
        current = self.joints
        offenders = {
            n: float(current.velocity[current.name.index(n)])
            for n in NAMES
            if abs(current.velocity[current.name.index(n)]) > FEEDBACK_SPEED_TRIP
        }
        if offenders:
            self.speed_trip = dict(
                monotonic=time.monotonic(),
                stamp=current.header.stamp.sec + current.header.stamp.nanosec / 1e9,
                velocities=offenders,
                threshold_rad_s=FEEDBACK_SPEED_TRIP,
                base_rad_s=FEEDBACK_SPEED_BASE,
                tolerance_fraction=FEEDBACK_SPEED_TOLERANCE,
            )
            raise RuntimeError(
                f"feedback speed above {FEEDBACK_SPEED_TRIP:.2f} rad/s (base {FEEDBACK_SPEED_BASE:.2f} + {FEEDBACK_SPEED_TOLERANCE:.0%} tolerance): "
                + str(offenders)
            )
        if self.status.boot_id != self.boot:
            raise RuntimeError("MCU rebooted")
        if self.status.fault_code and not allow_fault:
            raise RuntimeError("firmware fault " + str(self.status.fault_code))
        if self.baseline:
            for i in range(1, 6):
                name = "joint" + str(i + 1)
                value = self.joints.position[self.joints.name.index(name)]
                if abs(value - self.baseline[name]) > 0.1:
                    raise RuntimeError("unselected joint moved " + name)

    def raw(self):
        return [self.joints.position[self.joints.name.index(n)] for n in NAMES]

    def call(self, name):
        client = self.node.create_client(
            Trigger, "/microros_stm32h723_hardware/" + name
        )
        try:
            if not client.wait_for_service(timeout_sec=3):
                raise RuntimeError("service missing " + name)
            future = client.call_async(Trigger.Request())
            self.wait(future.done, name, 3)
            reply = future.result()
            if not reply.success:
                raise RuntimeError(name + ": " + reply.message)
            return reply.message
        finally:
            self.node.destroy_client(client)

    def guard(self, phase, drive):
        p = subprocess.run(
            [
                "ros2",
                "run",
                "microros_stm32h723_bridge",
                "trajectory_drive_guard.py",
                phase,
                "--drive",
                drive,
                "--mask",
                "65",
                "--speed",
                ".2",
            ],
            capture_output=True,
            text=True,
            timeout=15,
        )
        if p.returncode:
            raise RuntimeError(p.stdout + p.stderr)

    def initial(self, execute):
        self.wait(
            lambda: self.status is not None and self.joints is not None,
            "initial feedback",
        )
        self.boot = self.status.boot_id
        self.health()
        if (
            self.status.mode != 3
            or self.status.enabled_joint_mask
            or self.status.lease_id
        ):
            raise RuntimeError("initial outputs are not off")
        if (
            self.status.protocol_version != 4
            or self.status.verified_joint_mask != 127
            or self.status.pos_vel_supported_mask & MASK != MASK
        ):
            raise RuntimeError("capability missing")
        if list(self.status.control_modes) != [1] * 7:
            raise RuntimeError("initial group must be verified MIT")
        self.baseline = {n: q for n, q in zip(self.joints.name, self.joints.position)}
        path = (
            Path(get_package_share_directory("rebotarm_gazebo")) / "urdf/rebotarm.urdf"
        )
        root = ET.parse(path).getroot()
        limits = {
            j.attrib["name"]: j.find("limit").attrib
            for j in root.findall("joint")
            if j.find("limit") is not None
        }
        self.limits = [
            (float(limits[n]["lower"]), float(limits[n]["upper"])) for n in NAMES
        ]
        initial = self.raw()
        self.targets = plan_targets(
            initial,
            self.limits,
            self.status.position_min,
            self.status.position_max,
            1.0,
        )
        for target in self.targets:
            for k, i in enumerate((0, 6)):
                q = target[k] if i == 0 else target[k] * SCALE + OFFSET
                if not self.limits[k][0] <= q <= self.limits[k][1]:
                    raise RuntimeError("outside installed URDF")
                if (
                    not self.status.position_min[i] + 0.01
                    <= target[k]
                    <= self.status.position_max[i] - 0.01
                ):
                    raise RuntimeError("outside firmware inset")
        self.event(
            "preflight",
            boot=str(self.boot),
            mask=MASK,
            targets_raw=self.targets,
            urdf_limits=self.limits,
            speed_cap=0.2,
            feedback_speed_base=FEEDBACK_SPEED_BASE,
            feedback_speed_tolerance=FEEDBACK_SPEED_TOLERANCE,
            feedback_speed_trip=FEEDBACK_SPEED_TRIP,
            span_rad=1.0,
            joint1_track_kp=self.joint1_track_kp,
            execute=execute,
        )
        if execute:
            check = subprocess.run(
                [
                    "ros2",
                    "run",
                    "microros_stm32h723_bridge",
                    "trajectory_drive_guard.py",
                    "--help",
                ],
                capture_output=True,
                text=True,
                timeout=8,
            )
            if check.returncode:
                raise RuntimeError(
                    "installed guard unavailable: " + check.stdout + check.stderr
                )
            self.wait(
                lambda: self.stop_pub.get_subscription_count() > 0, "disable subscriber"
            )
            message = JointCommand()
            message.mode = 3
            message.sequence = (self.status.last_command_sequence + 17) & 0xFFFFFFFF
            self.stop_pub.publish(message)
            self.wait(
                lambda: self.status.disabled_verified
                and self.status.mode == 3
                and not self.status.enabled_joint_mask
                and self.status.last_command_sequence == message.sequence,
                "explicit initial disable proof",
            )
            self.event("initial_disabled_verified", sequence=message.sequence)

    def start(self, drive, index):
        gains = (
            Path(get_package_share_directory("microros_stm32h723_bridge"))
            / "config/arm_gripper_mit_gains.yaml"
        )
        gains_data = yaml.safe_load(gains.read_text())
        gains_data["track"]["kp"][0] = self.joint1_track_kp
        gains = self.out / f"test-gains-{index}.yaml"
        gains.write_text(yaml.safe_dump(gains_data))
        params = dict(
            trajectory_drive_mode=drive,
            gains_file=str(gains),
            required_joint_mask=MASK,
            command_topic="/stm32/joint_commands",
            state_topic="/stm32/joint_states",
            status_topic="/stm32/status",
            gripper_position_scale=SCALE,
            gripper_position_offset=OFFSET,
            pos_vel_velocity_limit=0.2,
            state_timeout_ms=100,
        )
        hardware = (
            "<plugin>microros_stm32h723_bridge/MicroRosSystem</plugin>"
            + "".join(f'<param name="{k}">{v}</param>' for k, v in params.items())
        )
        joints = ""
        for name, (lo, hi) in zip(NAMES, self.limits):
            joints += f'<joint name="{name}"><command_interface name="position"><param name="min">{lo}</param><param name="max">{hi}</param></command_interface><command_interface name="effort"/><command_interface name="velocity"/><state_interface name="position"/><state_interface name="velocity"/><state_interface name="effort"/></joint>'
        description = f'<robot name="joint1_joint7_bench"><ros2_control name="bench" type="system"><hardware>{hardware}</hardware>{joints}</ros2_control></robot>'
        data = {
            "controller_manager": {
                "ros__parameters": {
                    "update_rate": 100,
                    "robot_description": description,
                    "test_jtc": {
                        "type": "joint_trajectory_controller/JointTrajectoryController"
                    },
                }
            },
            "test_jtc": {
                "ros__parameters": {
                    "joints": NAMES,
                    "command_interfaces": ["position", "velocity"],
                    "state_interfaces": ["position", "velocity"],
                    "constraints": {
                        "goal_time": 5.0,
                        "stopped_velocity_tolerance": 0.03,
                        "joint1": {"goal": 0.01},
                        NAMES[1]: {"goal": abs(SCALE) * 0.01},
                    },
                }
            },
        }
        path = self.out / f"params-{index}.yaml"
        path.write_text(yaml.safe_dump(data))
        log = open(self.out / f"controller-{index}.log", "w")
        self.logs.append(log)
        begin = time.monotonic()
        self.process = subprocess.Popen(
            [
                "ros2",
                "run",
                "controller_manager",
                "ros2_control_node",
                "--ros-args",
                "--params-file",
                str(path),
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        self.wait(
            lambda: any(t > begin and mode == drive for t, mode, _ in self.frames),
            "new managed command stream",
            20,
            True,
        )
        p = subprocess.run(
            [
                "ros2",
                "run",
                "controller_manager",
                "spawner",
                "test_jtc",
                "--controller-manager-timeout",
                "10",
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            timeout=25,
        )
        if p.returncode:
            raise RuntimeError("JTC spawner failed")
        self.guard("ready", drive)
        runtime = json.loads(self.call("trajectory_drive_status"))
        if (
            not runtime["ready"]
            or runtime["drive_mode"] != drive
            or runtime["joint_mask"] != MASK
        ):
            raise RuntimeError("runtime mismatch")
        self.event("mode_ready", drive=drive, runtime=runtime)

    def move(self, drive, target):
        action = ActionClient(
            self.node, FollowJointTrajectory, "/test_jtc/follow_joint_trajectory"
        )
        try:
            if not action.wait_for_server(timeout_sec=3):
                raise RuntimeError("JTC action missing")
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = NAMES
            duration = motion_duration(self.raw(), target)
            self.event(
                "target_planned",
                drive=drive,
                start_raw=self.raw(),
                target_raw=target,
                duration_seconds=duration,
                command_speed_cap=0.2,
            )
            point = JointTrajectoryPoint()
            point.positions = [target[0], target[1] * SCALE + OFFSET]
            point.velocities = [0.0, 0.0]
            point.time_from_start.sec = duration
            goal.trajectory.points = [point]
            pending = action.send_goal_async(goal)
            self.wait(pending.done, "goal acceptance", healthy=True)
            handle = pending.result()
            if not handle.accepted:
                raise RuntimeError("JTC rejected goal")
            future = handle.get_result_async()
            self.wait(future.done, "goal arrival", duration + 9, True)
            answer = future.result().result
            self.event(
                "goal_result",
                drive=drive,
                target_raw=target,
                actual_raw=self.raw(),
                result_code=answer.error_code,
                result_message=answer.error_string,
            )
            if answer.error_code:
                raise RuntimeError(
                    "JTC failed " + str(answer.error_code) + ": " + answer.error_string
                )
            error = [abs(a - b) for a, b in zip(self.raw(), target)]
            if max(error) > 0.01:
                raise RuntimeError("arrival error > .01 raw rad " + str(error))
            before = len(self.disables)
            begin = time.monotonic()
            while time.monotonic() - begin < 1.0:
                self.health()
                if max(abs(a - b) for a, b in zip(self.raw(), target)) > 0.01:
                    raise RuntimeError("arrival HOLD drift")
                time.sleep(0.01)
            if len(self.disables) != before:
                raise RuntimeError(
                    "unexpected legacy/DISABLE frame during arrival HOLD"
                )
            frames = [t for t, mode, _ in self.frames if t >= begin and mode == drive]
            gaps = [b - a for a, b in zip(frames, frames[1:])]
            if len(frames) < 70 or not gaps or max(gaps) > 0.1:
                raise RuntimeError("command stream cadence failed")
            self.event(
                "arrival_hold",
                drive=drive,
                target_raw=target,
                actual_raw=self.raw(),
                error_rad=error,
                frames_per_second=len(frames) / (time.monotonic() - begin),
                max_gap_ms=max(gaps) * 1000,
            )
        finally:
            action.destroy()

    def terminate(self):
        if self.process and self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait(timeout=3)
        self.process = None

    def switch_stop(self, drive):
        self.call("hold_for_switch")
        self.guard("stationary", drive)
        self.call("disable")
        self.guard("disabled", drive)
        self.event("explicit_switch_disabled", drive=drive)
        self.terminate()
        time.sleep(0.5)

    def healthy_hold(self, drive):
        """Keep the owned ControllerManager alive: its plugin owns the fixed target and lease."""
        self.health()
        if self.process is None or self.process.poll() is not None:
            raise RuntimeError("no live controller to maintain controlled hold")
        before = len(self.disables)
        self.call("hold_for_switch")
        self.guard("stationary", drive)
        held = self.raw()
        begin = time.monotonic()
        sequence = self.status.last_command_sequence
        while time.monotonic() - begin < 3.0:
            self.health()
            if self.process.poll() is not None:
                raise RuntimeError("controller exited during controlled hold")
            if self.status.enabled_joint_mask != MASK or not self.status.lease_id:
                raise RuntimeError("controlled hold lost enabled mask or lease")
            if len(self.disables) != before:
                raise RuntimeError("controlled hold emitted DISABLE")
            if max(abs(a - b) for a, b in zip(self.raw(), held)) > 0.01:
                raise RuntimeError("controlled hold drift exceeded .01rad")
            time.sleep(0.01)
        runtime = json.loads(self.call("trajectory_drive_status"))
        if (
            not runtime["ready"]
            or not runtime["hold_for_switch"]
            or runtime["motion_inhibited"]
            or runtime["drive_mode"] != drive
            or runtime["joint_mask"] != MASK
        ):
            raise RuntimeError("controlled hold runtime mismatch")
        frames = [t for t, mode, _ in self.frames if t >= begin and mode == drive]
        gaps = [b - a for a, b in zip(frames, frames[1:])]
        if (
            len(frames) < 210
            or not gaps
            or max(gaps) > 0.1
            or self.status.last_command_sequence == sequence
        ):
            raise RuntimeError("controlled hold command/ack progression stalled")
        # Persist ownership BEFORE leaving the controller running. Never claim fault injection passed here.
        result = dict(
            pid=self.process.pid,
            drive=drive,
            mask=MASK,
            boot_id=str(self.boot),
            fault=self.status.fault_code,
            lease=self.status.lease_id,
            enabled_mask=self.status.enabled_joint_mask,
            automatic_disable_frames=len(self.disables) - before,
            position_error=[abs(a - b) for a, b in zip(self.raw(), held)],
            frames_per_second=len(frames) / (time.monotonic() - begin),
            max_gap_ms=max(gaps) * 1000,
            runtime=runtime,
            instruction="Controller remains alive in fixed-position hold; verify stationary feedback and explicitly DISABLE before stopping it. Do not kill the process to release control.",
        )
        (self.out / "holding-controller.json").write_text(json.dumps(result, indent=2))
        self.event("controlled_hold", **result)

    def loss(self):
        self.health()
        before = len(self.disables)
        held = self.raw()
        self.call("hold")
        self.wait(
            lambda: self.status.mode == 0
            and self.status.lease_id == 0
            and self.status.enabled_joint_mask == MASK
            and self.status.fault_code == 11,
            "firmware lease loss HOLD",
            5,
        )
        for _ in range(200):
            self.health(allow_fault=True)
            if (
                len(self.disables) != before
                or self.status.enabled_joint_mask != MASK
                or self.status.mode != 0
                or self.status.fault_code != 11
            ):
                raise RuntimeError("loss did not retain energized HOLD")
            if max(abs(a - b) for a, b in zip(self.raw(), held)) > 0.01:
                raise RuntimeError("loss HOLD drift exceeded .01rad")
            time.sleep(0.01)
        self.event(
            "lease_loss_hold",
            fault=self.status.fault_code,
            lease=self.status.lease_id,
            enabled_mask=self.status.enabled_joint_mask,
            automatic_disable_frames=len(self.disables) - before,
            position_error=[abs(a - b) for a, b in zip(self.raw(), held)],
        )
        self.terminate()
        time.sleep(0.5)
        if len(self.disables) != before:
            raise RuntimeError("shutdown emitted DISABLE after fault HOLD")

    def close(self):
        self.executor.shutdown()
        self.thread.join(timeout=5)
        self.node.destroy_node()
        for log in self.logs:
            log.close()
        (self.out / "feedback-samples.json").write_text(
            json.dumps(self.samples, default=float)
        )
        (self.out / "speed-events.json").write_text(
            json.dumps(dict(events=self.speed_events, trip=self.speed_trip), indent=2)
        )


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--confirmed-safe", action="store_true")
    parser.add_argument("--output", required=True)
    parser.add_argument(
        "--joint1-track-kp",
        type=float,
        choices=[40.0, 80.0, 120.0, 160.0],
        default=40.0,
    )
    parser.add_argument(
        "--inject-command-loss",
        action="store_true",
        help="Explicit fault test: stop commands and leave fault 11 latched; recovery requires MCU reset on a supported arm.",
    )
    args = parser.parse_args(argv)
    if args.execute and not args.confirmed_safe:
        parser.error("physical execution requires explicit site confirmation")
    if args.inject_command_loss and not args.execute:
        parser.error("fault injection requires --execute and --confirmed-safe")
    return args


def finish_run(bench, inject_command_loss=False):
    if inject_command_loss:
        bench.loss()
    else:
        bench.healthy_hold("POS_VEL")
    bench.event(
        "passed",
        finish="command_loss_injected" if inject_command_loss else "controlled_hold",
        scope="physical ControllerManager/JTC/plugin/STM32, joint1/joint7 only; no MoveIt/UI execution",
    )


def main():
    args = parse_args()
    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=True)
    if (out / "events.json").exists():
        raise RuntimeError("refusing to overwrite existing run evidence")
    rclpy.init()
    bench = Bench(out, args.joint1_track_kp)
    try:
        bench.initial(args.execute)
        if not args.execute:
            return
        for index, drive in enumerate(("MIT", "POS_VEL", "MIT", "POS_VEL")):
            bench.start(drive, index)
            for target in bench.targets:
                bench.move(drive, target)
            if index < 3:
                bench.switch_stop(drive)
        finish_run(bench, args.inject_command_loss)
    except BaseException as error:
        # HOLD and cleanup precede diagnostics: formatting/storage failures cannot prevent them.
        held = False
        hold_error = None
        if bench.process:
            try:
                bench.call("hold")
                held = True
            except Exception as problem:
                hold_error = str(problem)
            finally:
                bench.terminate()
        latest = bench.frames[-1] if bench.frames else None
        frame = (
            None
            if latest is None
            else dict(
                drive=latest[1],
                mode=latest[2].mode,
                mask=latest[2].active_joint_mask,
                position=[float(v) for v in latest[2].position],
                velocity=[
                    float(v)
                    for v in getattr(
                        latest[2], "velocity", getattr(latest[2], "velocity_limit", [])
                    )
                ],
                kp=[float(v) for v in getattr(latest[2], "kp", [])],
                effort=[float(v) for v in getattr(latest[2], "effort", [])],
            )
        )
        bench.event(
            "failed",
            error=str(error),
            actual_raw=bench.raw() if bench.joints else None,
            last_frame=frame,
            hold_requested=held,
            hold_error=hold_error,
            speed_trip=bench.speed_trip,
            disable_frames_after_trip=sum(
                1
                for at, mode, seq in bench.disables
                if bench.speed_trip
                and at >= bench.speed_trip["monotonic"]
                and mode == 3
            ),
        )
        raise
    finally:
        bench.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
