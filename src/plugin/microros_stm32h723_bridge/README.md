# microros_stm32h723_bridge

ROS 2 Humble `hardware_interface::SystemInterface` for a seven-joint STM32H723 micro-ROS motor controller. The plugin receives `JointState` feedback and publishes fixed-size masked MIT or POS_VEL commands. Serial transport remains owned by `micro-ros-agent`.

The separately switchable `gravity_compensation_controller` reads arm position
and velocity and claims only effort commands. It combines Pinocchio gravity,
per-joint scale and torque bias, and optional Coulomb and viscous friction.
Friction defaults to off. The combined MIT feed-forward is bounded by the
per-axis effort limits in `config/arm_controllers.yaml`. See
[identification and runtime compensation](../../../docs/identification-compensation.md)
for applying selected rows of a live Desk report and checking the readback.

[Automatic gravity identification](../../../docs/gravity-identification.md)
supports two explicit seven-axis sessions. Both hold the gripper, use the
dedicated arm JTC and `gravity_identification_controller/identify`, and
require a fresh goal lease. Only MicroRosSystem publishes motor commands.
Use J2–J5 (mask 30) with the supplied model. All six arm axes move. Activation
does not start a trial and completion does not apply parameters.

- MIT (`identification:=gravity`) claims six effort outputs and sends masked
  commands with model feed-forward. Standard profile 6 explicitly allows
  0.055 rad for J1 and J3 only. Captures beyond 0.030 rad are flagged.
  Profiles 4 and 5 retain the configured limits.
- POS_VEL (`identification:=gravity_pos_vel`) uses a separate read-only
  controller and V2 position/positive speed limits. Profiles 7 and 8 require
  matching firmware identity and lease. Model checks do not cap motor torque.

Both pair model gravity at measured angles with effort from the same feedback
frame. To record traces, set `REBOTARM_DYNAMICS_TRACE_DIR` to a writable
absolute directory before starting the manager. See the linked guide for
the schemas and validation steps. The separate `/StartGravityID` action
requires exclusive `state_only:=true` and verified DISABLE.

Automatic gravity sessions require the TABLE_Z0_V2 route. The desktop and
the plugin check the approach and all 11 transitions against a horizontal
table through base_link (80 mm at planning samples, 60 mm during execution).
Only the fixed base is exempt. A low measured pose or outgoing reference
latches a hold on the managed gravity drive. Never request return in this
state. Verify the stop and support the arm before a supervised DISABLE.
After any contact, exclude the whole session from calibration. Ordinary
[MoveIt planning](../../../docs/worktable.md) has a separate fixed table.

After a pose timeout wait for the result and stop confirmation. A separately
confirmed return uses MIT RETURN or the dedicated POS_VEL JTC. The
[shutdown checks](../../../docs/trajectory-shutdown.md) verify both feedback
streams and the same lifecycle's stop sequence before releasing the complete
group of 20 MIT or 14 POS_VEL command interfaces.

Managed wide gravity also admits a measured start within 0.1 rad of the
supplied arm HOME on **all six axes** and within URDF hard limits. Only the
first segment can enter the sampling range from outside. The start remains
bound to the confirmed position within 0.003 rad. The 12 targets are unchanged.

After JTC success the controller can wait up to 5 s for the measured pose to
reach sampling accuracy (default 0.03 rad). It sends no extra trajectory.
Feedback lists out-of-tolerance joints and their target and measured angles.
Settling starts over after convergence. A persistent error aborts the trial,
as does exceeding the 0.1 rad goal band or leaving tolerance during capture.

The friction preset (`identification:=friction`) uses the standard managed MIT
trajectory and compensation controllers. Switching presets requires a
supported, verified stop and a fresh manager. No automatic MoveIt or sweep starts.
The original `friction_sweep` API requires symmetric travel. For a confirmed
small sweep, `friction_sweep_directional` verifies the direction against the
measured start and URDF limits. It keeps the symmetric plan if both directions
are available. With only one available direction, it moves 0.12 rad inward
and back twice at each speed. The start and endpoints must stay at least
0.01 rad from both limits. The default uses two speeds. For opt-in three-speed
short sweeps, `triple_friction_profile` selects the confirmed route and
`friction_sweep_triple` revalidates it. Symmetric sweeps use 0.08/0.14/0.20 rad/s.
Near a limit the speeds are 0.06/0.11/0.16 rad/s. When a shorter opposite
endpoint is available, the first motion goes 0.04 rad toward that endpoint
before measuring against the longer 0.12 rad side. See the
[route table](../../../docs/identification-compensation.md#三档小行程).
The optional wide paths require a
separately confirmed preview of the middle 90% of URDF travel intersected with
the existing limits. Standalone gravity inner selector 2 checks the six-axis preview, measured
approach and all 11 transitions against the loaded model. Its peak velocity
must be between 0.001 and 0.15 rad/s. The header-only `friction_sweep_wide`
checks one axis and returns to the measured seed after both speed passes.
Automatic gravity rejects low clearance without rerouting. The friction sweep does not use this check.
Both gravity paths check modeled effort before arming and while moving.
The task cap defaults to 10 Nm and accepts up to 28 Nm. For legacy poses
above 10 Nm use standalone wire mode 9 with `["TABLE_Z0_V2","3"]`.
Use `["TABLE_Z0_V2","0"]` for standard and `["TABLE_Z0_V2","2","URDF_90",preview]`
for wide travel, also in mode 9. Per-axis
`effort_limits` default to the MIT encoding range (28/10 Nm). The final
feed-forward always respects the lower of the task, configuration, encoding
and firmware caps (24.3/6.3 Nm).

The package also generates independent `JointCommandV2`, `MotorControlStatus`,
and `MotorControl` interfaces for POS_VEL tasks. Managed trajectory sessions select
MIT or POS_VEL explicitly; each write requires fresh matching mode and ownership
admission. POS_VEL uses the driver's position loop without gravity/effort control.
On POS_VEL startup and switch hold, if a measured motor position encodes one
float32 step beyond a firmware position limit, the plugin holds at the firmware
endpoint. A legal URDF endpoint (including values encoding to that same motor
float) uses the same inward projection. Interior trajectory goals, values
outside the URDF, larger motor overshoots and velocity-limit violations are
rejected. Measured joint states retain their original values.
Legacy MIT sessions require confirmed MIT modes and released V2 ownership. Loss of that admission latches
motion inhibition: the plugin stops publishing without issuing global DISABLE
or a wrong-protocol HOLD. The paired firmware owns watchdog HOLD and physical
fault protection; inhibition is not evidence of confirmed position holding.
Recovered status cannot replay old targets. Explicit output release remains
available while the hardware write loop is running; verify DISABLE, deactivate,
and activate a new lifecycle to resume. Joint feedback loss and invalid commands
also inhibit motion and retain their ROS error return. If the manager stops the
write loop after an error, use the existing external explicit DISABLE path for
intentional output release; service acceptance alone never proves release. See [the V2 contract and isolated MCU simulator](../../../docs/motor-control-v2.md)
for compatibility settings, service transactions, and test commands. Simulated
capabilities are not physical motor qualification.

For supported-arm tuning without a position controller, run:

```bash
./scripts/start_arm_teleop.sh \
  --position-controller=none --gravity=true --clean=true
```

## VLA position controller (scheme B)

`vla_position_controller` claims **position** interfaces only and subscribes to
`/vla/joint_chunk` (`VlaJointChunk`). It is mutually exclusive with
`arm_teleop_controller` / `arm_trajectory_controller`, and can run alongside
`gravity_compensation_controller`. On chunk timeout it holds the last command;
do not use a direct `/stm32/joint_commands` write as the primary VLA path.

Bring-up mock:

```bash
ros2 run microros_stm32h723_bridge mock_vla_chunk_publisher.py
```

See `docs/vla-integration.md` in the workspace root.

## Joint4 multi-pose calibration

The `joint4_calibration_controller` replaces the normal gravity controller
during calibration. It keeps URDF gravity feed-forward on all six joints and
adds a bounded soft hold to joint4 only after `begin_pose` is requested. Never
activate it together with `gravity_compensation_controller` because both claim
the same effort interfaces.

Support the arm, keep the emergency stop ready, and start the guarded mode:

```bash
./scripts/start_arm_teleop.sh --mode=calibration --clean=true
```

For each of at least four well-separated poses:

```bash
# Manually place and support the arm, then establish the joint4 reference.
ros2 service call /joint4_calibration_controller/begin_pose \
  std_srvs/srv/Trigger '{}'

# Wait until status element 7 has exceeded stable_duration (default 1.5 s).
ros2 topic echo /joint4_calibration_controller/status --once

ros2 service call /joint4_calibration_controller/capture_pose \
  std_srvs/srv/Trigger '{}'

# Support joint4 before removing its bounded soft-hold correction.
ros2 service call /joint4_calibration_controller/release_pose \
  std_srvs/srv/Trigger '{}'
```

`release_pose` is the explicit acknowledgement for a guarded pose failure: it
disables the soft hold, clears the latched pose fault/captured flags, and leaves
gravity feed-forward active. Physically support joint4 before calling it. A new
pose still requires a slow, explicit `begin_pose`.

The status array is ordered as `q4`, `dq4`, model gravity effort, soft-hold
correction, required effort, one-kilogram payload sensitivity, pose reference,
stable seconds, captured sample count, pose-active flag, safety-fault flag, and
pose-captured flag. A pose is rejected if joint4 exceeds 0.20 rad/s, moves more
than 0.12 rad from its reference, saturates the 1.5 N*m correction, or reaches
the total effort limit.

After collecting the poses, request both regressions:

```bash
ros2 service call /joint4_calibration_controller/fit std_srvs/srv/Trigger '{}'
```

The response reports a recommended `gravity_scale`, constant joint4 torque
bias, RMSE, and the camera-frame equivalent payload mass. These are suggestions
only: the controller does not rewrite the URDF or activate a fitted value. Use
poses spanning both small and large joint4 gravity moments. Repeating poses
after approaching from opposite directions reduces static-friction bias.

## Build

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select microros_stm32h723_bridge
source install/setup.bash
```

The target must provide ROS 2 Humble, ros2_control, Pinocchio, yaml-cpp, and micro-ROS Agent. The motor gain file is supplied through the hardware parameters in `urdf/rebotarm.micro_ros.xacro`; the gravity controller resolves its Pinocchio URDF independently.

## Mock test

Start the mock STM32 endpoint, then launch ros2_control without an agent:

```bash
ros2 run microros_stm32h723_bridge mock_stm32_node.py
ros2 launch microros_stm32h723_bridge stm32h723_bridge.launch.py start_agent:=false
```

The launch file defaults to `start_agent:=false` because real deployments use
the systemd-managed Agent. Never start both processes against the same serial
device.

Before deactivating the hardware, request a safe stop:

```bash
ros2 service call /microros_stm32h723_hardware/safe_stop std_srvs/srv/Trigger '{}'
ros2 topic echo /stm32/status
```

After the 3 s RETURN ramp, every configured joint with nonzero RETURN Kp must
simultaneously satisfy `abs(position) <= 0.05 rad` before the plugin requests
DISABLE. Both hardware descriptions and the plugin default use this tolerance.
The Teleop gripper has zero RETURN Kp and is excluded. Changes take effect at
hardware initialization. A joint outside tolerance keeps RETURN pending.
For an arm that is physically supported on site, an
explicit output release is available (the arm and gripper lose motor output):

```bash
ros2 service call /microros_stm32h723_hardware/disable std_srvs/srv/Trigger '{}'
```

Both paths must be followed by a fresh `MODE_DISABLE`, fault-free HardwareStatus
before terminating the publisher. DISABLE stays latched until hardware
reactivation, emits zero control fields and a fresh sequence on every frame.
Firmware fault latches are never cleared by these services. A stop timeout must
preserve the publisher and report the unconfirmed state.

The arm and gripper gain profiles use joint4 RETURN `Kp=45`, `Kd=2`; normal
TRACK/HOLD gains are independent of this tuning. With `Kp=15`, an unobstructed
near-HOME field test settled around -0.0494 rad, outside the former 0.03 rad
zero tolerance. An intermediate `Kp=30` test remained around -0.0349 rad.
Check for physical obstruction and gravity or payload calibration errors if
the arm stalls. Preserve the command process while RETURN is pending.

## Single-motor bring-up

For the first hardware test, configure firmware with `active_joint_mask=0x01` and connect only `joint1`. Do not launch the seven-joint hardware plugin; run the restricted topic-level test instead:

```bash
micro_ros_agent serial --dev /dev/ttyACM0 -b 921600
ros2 run microros_stm32h723_bridge single_motor_smoke_test.py \
  --target 0.05 --kp 2.0 --kd 0.2 --duration 2.0
```

The tool refuses targets outside ±0.10 rad, gains above its conservative smoke-test limits, and any firmware status whose active mask is not exactly `0x01`. Keep the motor unloaded and retain a physical emergency stop.

## Arm ros2_control bring-up

After the topic-level smoke test passes, start the dedicated bring-up profile while
the systemd Agent is running:

```bash
ros2 launch microros_stm32h723_bridge stm32h723_arm.launch.py
ros2 control list_hardware_interfaces
ros2 control list_controllers
```

This profile requires firmware whose active mask contains `0x3F` and exports
separate position, effort and velocity interfaces for joint1-6. The trajectory
controller claims position+velocity; its interpolated velocity is forwarded to
MIT velocity feed-forward only in TRACK while that interface is owned.
Position-only Teleop/VLA and the gripper retain zero velocity feed-forward.
Interface stop/start clears residual velocity; HOLD/RETURN/DISABLE always output
zero velocity. Legacy position+effort hardware profiles remain supported.

RETURN/HOLD gains match the legacy follower driver. The current TRACK defaults
are 40.0/3.0 for joint1-3 and 15.0/1.5 for joint4-6 (kp/kd); this change does not
tune gains or gravity calibration. IDLE is 0.0/1.0 for all six joints. The
independent gravity effort controller is disabled by default in the launch.
MIT feed-forward caps are 24.3 N·m on joint1–3 (DM4340P) and 6.3 N·m
on joint4–6 and the enabled gripper motor (DM4310). These are 90% of
peak ratings, not continuous ratings or bounds on total PD plus feed-forward.
A lower configured limit still applies. The six-axis gravity controller never
commands the gripper. Unused and teaching gripper slots remain zero.
Joint4 calibration uses 10/6.3 N·m and retains its 1.5 N·m correction bound.
State-only mode never loads this control path.

With matching firmware, a healthy MIT `~/hold` or `~/hold_for_switch` latches
position once, suppresses trajectory velocity and continues each new gravity
sample. The synchronous effort owner must write every control cycle. Reads
and ownership changes clear residuals. New effort cannot resume an interrupted
trajectory. Lost admission or stale JointState inhibits publication. The
firmware watchdog drops feed-forward after 100 ms without a valid command,
also on HOLD or RETURN. Check both firmware and ROS versions before enabling
the updated profile. See [controller details](../../../docs/controllers.md).

## Optional compact feedback

Only for matching compact firmware, source this overlay on the Agent's ROS
domain and start `ros2 run microros_stm32h723_bridge compact_joint_state_bridge`
before starting any feedback consumer or running its checks. The converter
receives `/stm32/joint_states_compact` and protocol-v4
`/stm32/motor_control_status`. It is the sole publisher of raw
`/stm32/joint_states` (best effort, depth one). It preserves source time,
including zero, and motor-side units. Leave the gripper calibration to the
hardware plugin or read-only republisher. Standard firmware requires no
converter. Never run both sources together. See the
[validation and rollback procedure](../../../docs/motor-control-v2.md#紧凑反馈与标准关节状态).

## Trajectory state publication

The real arm and gripper JTCs in `config/arm_controllers.yaml`, and the legacy
arm/gripper JTCs in `config/ros2_controllers.yaml`, target **100 Hz**
`controller_state` publication. The manager defaults to 100 Hz. Only managed
MIT and POS_VEL trajectories can opt in to `control_rate_hz:=200` or
`control_rate_hz:=250` at startup. Check the runtime parameter with
`ros2 param get /controller_manager update_rate` and follow the
[isolated test procedure](../../../docs/trajectory-scheduling.md#受管轨迹控制频率).
Action monitoring, gains, constraints and motion limits are unchanged.
This is a publication target, not a guaranteed measured receive rate: controller
scheduling, period quantization, realtime publisher contention and DDS delivery
can reduce it. It does not increase STM32 feedback or `/joint_states` rates.
Compare runtime parameters and timestamped measurements after controlled
reconfiguration; editing a YAML file does not refresh an already configured JTC.
Faster publication reduces asynchronous comparison latency but does not replace
time-aligned feedback comparison or change its existing safety thresholds.

## Managed trajectory arrival criteria

For a gravity identification session interrupted by an MCU reboot, see
[releasing a retired gravity group](../../../docs/trajectory-shutdown.md).
Only explicit reset recovery may prepare a full release against a different
boot's verified global DISABLE. The local `~/prepare_gravity_release` service
binds both sessions and the frozen publish sequence for up to two seconds.
It cannot send motor commands or reactivate the hardware. Normal shutdown
still requires an acknowledgement of the plugin's own stop.

The arm JTC in `arm_controllers.yaml` accepts an absolute endpoint velocity
error up to **0.1 rad/s** and a position error up to **0.05 rad** per arm joint.
For `trajectory_drive_mode:=MIT`, `stm32h723_arm.launch.py` loads
`arm_trajectory_mit.yaml` last to set only the six position goals to **0.1 rad**.
POS_VEL and legacy sessions retain the baseline. The goal deadline remains
**2 s**. This change affects endpoint acceptance only. It does not improve
physical accuracy or change command speed caps. The desktop Bridge still checks
the planned TCP endpoint before execution (position error ≤ 5 mm and orientation
error ≤ 0.02 rad) and validates planned jog increments.

With the [paired desktop and Bridge update](https://github.com/phamstered/rebotarm-debug-desk/pull/441),
Robot View can start another plan from the measured joints after a manual TCP
move or arm jog without a gripper target. This requires the same verified
managed MIT session at admission and completion, successful MoveIt execution
and fresh feedback confirming a stop for 200 ms (each arm joint ≤ 0.03 rad/s
in absolute speed). The separate pre-move speed check uses 0.05 rad/s.
When `tcp_arrival.diagnostic_only` is true, measured pose and jog errors are
diagnostic. Completion does not guarantee accurate tool placement. POS_VEL,
legacy clients or drives, combined TCP and gripper goals, and automated picking
retain their existing checks.

A successful MoveIt plan can still fail execution with `CONTROL_FAILED` when JTC
reports `GOAL_TOLERANCE_VIOLATED`. The recorded joint1 HOME errors of 0.016078 rad
and -0.056166 rad/s fall inside both profiles' JTC endpoint criteria.
MoveIt planning and start tolerances and the hardware RETURN threshold
are configured independently of these JTC endpoint criteria.

The gripper retains its independent **0.001 m/s** stopped threshold. Desired
terminal velocity must remain zero. Command speed caps, overspeed protection,
feedback freshness, collision checks, and HOLD behavior are unchanged; raw
measured velocity is neither filtered nor replaced. Motion still requires its
own continuous 200 ms stationary observation after Action success.

`jtc_endpoint_tolerance` runs actual Humble JTC and MicroRosSystem with an
isolated simulated MCU in ROS domain 232. It checks recorded speed values,
positive/negative velocity and position rejection boundaries, both drive modes,
and absence of implicit DISABLE. It does not establish physical settling or
noise performance. Installed YAML takes effect when the controller is safely
reconfigured/restarted; copying it does not update a running controller.

## Arm teleoperation

The bring-up launch activates `arm_teleop_controller` by default and
loads `arm_trajectory_controller` and `gravity_compensation_controller`
inactive. Start the relay to begin streaming leader joint1-6 commands:

The trajectory controller accepts partial goals, so a trajectory naming only
`joint1` holds the other five joints at their current positions. Its action is
`/arm_trajectory_controller/follow_joint_trajectory`.

```bash
./scripts/start_arm_teleop.sh \
  --start-controller=true --start-leader=true \
  --ros-domain-id=0 --leader-timeout=30
```

Enable gravity feed-forward alongside teleoperation with
`--position-controller=teleop --gravity=true`. The same effort controller can
run with trajectory control using `--position-controller=trajectory
--gravity=true`; these controllers do not conflict because they claim different
command interfaces. The legacy `--mode=gravity` option remains an alias for the
gravity-only invocation.

The helper checks `/leader/joint_states`, `/joint_states`, and the loaded
Controller before starting the relay. Keep the relay in one terminal and
verify the published command from another terminal.

It also requires fresh `/stm32/joint_states` and `/stm32/status`, recovers an
unconfigured HardwareInterface, verifies that all six position interfaces are
available and claimed, and waits for a real message on the plural command topic
`/arm_teleop_controller/commands`. Any failed stage stops startup instead of
leaving a controller-only process tree behind.

Startup is reported as nine self-check stages, beginning with the leader serial
driver and `/leader/joint_states`, then checking the systemd micro-ROS Agent,
STM32 mask/fault status, controllers, HardwareInterface, follower feedback,
relay output, `/stm32/joint_commands`, and the STM32 command-sequence
acknowledgement. The script prints an end-to-end path summary only after every
stage passes.

The command-subscriber gate uses direct discovery (`--no-daemon`) with bounded
retries after daemon restart. A missing subscriber still blocks startup. Status
acknowledgements use the explicit HardwareStatus message type and direct reads,
so a temporarily empty daemon type cache cannot be mistaken for missing firmware.

Leader initialization may take longer than 30 seconds, so its default timeout
is 90 seconds. Child launches run in dedicated process groups for reliable
cleanup. Before stopping an active ros2_control process, the helper requests
the hardware safe-stop service and waits for STM32 `MODE_DISABLE`; this avoids
triggering the firmware's latched command-loss fault during normal shutdown.
Cleanup preserves command processes if safe stop is rejected or unconfirmed.
Once acknowledged, child SIGINT/exit status 130 cannot interrupt the remaining
cleanup: relay, leader driver and controller groups are all reaped.
The bring-up host feedback timeout is 500 ms to tolerate occasional
micro-ROS serial/DDS scheduling gaps; the STM32 firmware retains its faster CAN
feedback and command-loss safety checks.

By default, the helper stops stale arm relay processes, restarts the leader
and controller processes that it owns, and refreshes the ROS 2 daemon before
launching. Pass `--clean=false` only when intentionally reusing an existing
runtime.

Use `--start-leader=false` (the default) when a separately managed leader
driver already publishes `/leader/joint_states`. With `true`, the helper starts
`robo_driver` in the `/leader` namespace with `lock:=disable` and stops only
that child process when the relay exits.

The helper also starts the joint1-6 ros2_control launch by default. If a
`ros2_control_node` process already exists, it is reused. Pass
`--start-controller=false` when Controller Manager is managed separately; the
script then fails instead of starting a second instance.

The relay consumes `/leader/joint_states` and streams a six-element
`Float64MultiArray` ordered as joint1 through joint6 to
`/arm_teleop_controller/commands`. Absolute mapping is enabled by default,
so follower encoder zeros and mapping offsets must be calibrated before startup.
Relay-side position rate limiting is 1.0 rad/s and starts from measured follower
state, while joint limits, deadbands, and leader timeout handling remain active.
The joint state broadcaster
explicitly publishes joint1 through joint6 in that order. Move the leader slowly
during initial testing and keep a physical emergency stop available.

## Read-only calibration view

Stop `rebotarm_moveit_config demo.launch.py` before starting the real follower
view; its mock Controller Manager otherwise publishes zero-valued joint states.
Start the STM32 Agent, then launch the bridge in state-only mode:

```bash
ros2 launch microros_stm32h723_bridge \
  stm32h723_arm.launch.py state_only:=true
```

This mode starts `robot_state_publisher` and republishes joint1-6 from
`/stm32/joint_states` to `/joint_states` in deterministic order. It does not
start Controller Manager, load MicroRosSystem, activate controllers, or publish
`/stm32/joint_commands`. Use it to compare the real follower pose with the URDF
before writing motor zero offsets.

## Gripper endpoint calibration

The STM32 gripper channel must be converted from its raw actuator position to
the prismatic metre unit used by `gripper_finger_left_joint`. Do not add the
gripper to ros2_control or enable a gripper controller before this conversion
is measured.

With the leader driver and micro-ROS Agent publishing, first confirm that the
STM32 is disabled and the gripper bit is present:

```bash
ros2 topic echo /stm32/status --once
# Expected: mode: 3, active_joint_mask includes 0x40, fault_code: 0
```

Run the read-only interactive tool and manually place each gripper at its
closed and open endpoints when prompted:

```bash
ros2 run joint_state_relay calibrate_gripper
```

Measure the actual single-finger travel with a ruler or caliper and rerun, for
example with a measured 20 mm travel:

```bash
ros2 run joint_state_relay calibrate_gripper --follower-travel-m 0.020
```

The output contains `gripper_position_scale` and
`gripper_position_offset` for `MicroRosSystem`, plus the `joint7_left` relay
mapping. The tool never publishes a command and refuses to capture while the
STM32 is not in `MODE_DISABLE`.

The calibrated 50 mm range currently used by this repository is:

```text
leader:       closed 0.005235988, open 0.945968455 rad
STM32 raw:    closed 0.497253418, open -5.308041573
ROS gripper:  closed 0.0, open 0.05 m
```

Start the first low-gain gripper teleoperation test explicitly:

```bash
./scripts/start_arm_teleop.sh \
  --position-controller=teleop --gripper=true \
  --gravity=false --start-leader=true --clean=true
```

Without `--gripper=true`, the existing six-joint behavior is unchanged. The
gripper command is published separately on
`/gripper_teleop_controller/commands`, limited to 0.02 m/s and clamped to
0–0.05 m. Gripper HOLD gains are 2.0/0.5 and TRACK gains are 100.0/3.0. Safe-stop applies zero
return stiffness to the gripper, so shutdown does not command it closed.

Return to trajectory control with:

```bash
ros2 control switch_controllers \
  --deactivate arm_teleop_controller \
  --activate arm_trajectory_controller --strict
```

Startup checks the actual ControllerManager process ROS domain before reusing it; a manager in another domain does not suppress this domain’s launch. An unreadable domain blocks startup.

Supervisor exit cleanup stops only the relay, leader and controller process
groups it started. Its safe-stop probe is limited to the selected ROS domain
and, during exit, its controller launch group. Once the desktop has already
confirmed DISABLE and stopped that manager, unrelated managers do not trigger
another service request. Exit cleanup does not repeat global executable-name
searches for robot_state_publisher, relay or leader processes. The desktop's
one-click path performs its own verified cleanup before using `--clean=false`.

The hardware adapter forwards the controllers' effort through the existing
effort limits without adding an integral correction. Gravity compensation
remains the responsibility of the gravity controller.

## Robot View gripper trajectories

The gripper is opt-in and remains a separate ros2_control controller from the
six-axis arm. Start the calibrated trajectory path with:

```bash
./scripts/start_arm_teleop.sh --position-controller=trajectory --gripper=true --gravity=true --start-leader=false
ros2 launch rebotarm_moveit_config real_move_group.launch.py enable_gripper:=true
```

`--gripper=true` requires the measured calibration and STM32 enable bit `0x40`;
it uses the existing gripper gain profile without changing gains. Trajectory
mode activates only `gripper_trajectory_controller`; teleop mode activates only
`gripper_teleop_controller`. Both own the same position interface, so
ros2_control refuses concurrent ownership. The gripper trajectory additionally
claims velocity for MIT feed-forward. Six-axis startup is unchanged when the
flag is omitted. VLA's arm controller cannot coexist with arm trajectory control.

The ROS gripper target is `gripper_finger_left_joint` in **metres of single-finger
travel**, not raw actuator radians or the full distance between fingers. The
right finger remains URDF mimic. The current measured range is 0–0.05 m;
MoveIt bounds it to 0.02 m/s and 0.04 m/s². Its node exposes the calibration read
from the expanded hardware xacro as `debug_desk.gripper_position_scale`,
`gripper_position_offset`, `gripper_lower`, and `gripper_upper` (all with the
`debug_desk.` prefix) for the Bridge's raw-feedback verification.

MoveIt groups `gripper` and `arm_with_gripper` accept joint targets; `arm` keeps
its six-axis IK and HOME. A joint goal for `arm_with_gripper` produces one plan
and coordinates the arm and gripper FollowJointTrajectory controllers. The
real MoveIt launch never starts or switches controllers. Without
`enable_gripper:=true`, its controller mapping remains arm-only.

Build with `pybind11-dev` and `python3-dev` (installed by rosdep). The installed
`stm32_state_republisher.py` entry point loads the adjacent `_stm32_feedback`
module. Rebuild the package with colcon after upgrading the script. The native
rclcpp executor reuses ordered message buffers and looks up joint indices again
whenever names change. Each process calls Python's `FeedbackClock` for every
sample, keeps its own `~/time_sync_status` and uses the same ROS parameters.
Both relays use best-effort volatile depth 1 for inputs and TF, reliable
transient-local depth 10 for normalized states.

`robot_feedback_republisher` converts live STM32 feedback to
`/robot_feedback/joint_states` at the admitted source rate. Robot state
publisher consumes the separate `/robot_feedback/tf_joint_states` stream,
which the same node limits to 20 Hz on a monotonic clock after timestamp
admission. This keeps gripper TF in metres while avoiding stale ros2_control
feedback after hardware deactivation. State-only mode still publishes its
public `/joint_states` relay, and that relay is also timestamp-gated.

Position control does not detect a successful grasp: obstruction or a missed
target must be reported as failure, not interpreted as grasp completion.
Automated tests use configuration checks or isolated ROS domains and never
move a physical gripper. Hardware trajectory/stop validation remains required
before production use.


### Full TCP pose planning validation

The existing flat seven-joint `arm_with_gripper` group also supports a full
`link6` position + orientation goal combined with a calibrated gripper joint
goal. MoveIt Humble discovers the `arm` KDL allocator by joint-set inclusion,
and combines its IK constraint sampler with the gripper joint sampler. No
seven-axis IK solver or SRDF group change is needed; the six-axis arm and
independent gripper controllers remain unchanged.

This behavior is checked against the actual MoveIt OMPL engine (planning
services only, no execution actions or hardware processes):

```bash
source install/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=226 python3 src/rebotarm_moveit_config/test/test_real_moveit_planning.py
```

The test requires an isolated ROS domain in 200–232 and uses simulated joint
feedback. It checks arm-only and combined full-pose targets using MoveIt FK,
checks the gripper endpoint, confirms runtime union-sampler allocation, and
verifies that a blocking Planning Scene obstacle is rejected. The resulting
trajectories are never sent to controllers. CI runs this test after building.

Source references: MoveIt Humble
[`RobotModel::setKinematicsAllocators`](https://github.com/moveit/moveit2/blob/humble/moveit_core/robot_model/src/robot_model.cpp)
and
[`ConstraintSamplerManager::selectDefaultSampler`](https://github.com/moveit/moveit2/blob/humble/moveit_core/constraint_samplers/src/constraint_sampler_manager.cpp).

### Healthy interruption versus communication loss

`~/hold` now freezes the control-thread position once and keeps sending bounded
MIT/POS_VEL hold frames while drive admission is healthy. Like `~/hold_for_switch`,
it ignores subsequent JTC references and reports `hold_for_switch=true`; a new
explicit hardware session is required before trajectory execution can resume.
It does not automatically DISABLE. Loss of mode/ownership/fresh feedback still
inhibits publication, leaving firmware protection authoritative; a real command
loss can still latch fault 11. Holding is confirmed from fresh stationary feedback,
not from the service response alone.

Both [arm JTC profiles](#managed-trajectory-arrival-criteria) use a finite 2 s
settling window. The real MoveIt launch retains execution-duration monitoring with 1.2
scaling and a 3 s margin, allowing JTC's settling result to arrive before MoveIt's
outer timeout. Gripper tolerances remain in metres and are unchanged. The real
launch explicitly disables its unconfigured Octomap updater using MoveIt's `~`
plugin marker; this does not provide depth-camera obstacle avoidance. Planning
scene collision objects and self-collision checks remain active.
