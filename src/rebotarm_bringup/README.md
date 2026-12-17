# Headless Jetson launch

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch rebotarm_bringup edge.launch.py
```

The default runs C++ Runtime in the `observe` profile and one perception
component. No controller, camera, micro-ROS agent, Gateway or desktop starts.
All input publishers must be on the same ROS domain and use compatible network
settings. Use a trusted, isolated ROS domain. No ROS service should be exposed
as an unauthenticated remote API.

## Inputs and startup

Reuse existing camera and state publishers. When these inputs are absent,
the following flags include their launch descriptions. Check for existing
publishers before enabling either flag to avoid duplicate TF or USB ownership.

| Argument | Default | Behavior |
|---|---|---|
| `perception` | `true` | Set false to use an existing perception node. |
| `state_only` | `false` | Start read-only STM32 feedback, robot description and TF. Requires the robot description packages and a running micro-ROS Agent. |
| `camera` | `false` | Start the Gemini 305 wrist driver. Requires `rebotarm_gazebo` launch files and `orbbec_camera`. |
| `serial_no`, `gemini_profile`, `gemini_fps` | empty, `full`, `30` | Forward camera options. Use `full` (1280×800) at 15 or 30 fps. Both `preview` (848×530) and `realtime` (640×480) require 30 fps. |
| `profile` | `observe` | Other profiles are `motion` and `calibration`. Choosing a profile never submits a task or activates a controller. |
| `visual_pick_config` | package default | Absolute path shared by local perception and Runtime. |
| `object_detection_config` | package default | Absolute path for the local detector. |
| `plans` | Runtime default | Optional absolute directory for preinstalled plans. |
| `allow_remote_motion` | `false` | Keep disabled unless a supervised remote deployment has been explicitly authorized. |

To check an existing, synchronized camera and TF setup, use a fresh identifier
for this read-only Action. The command waits for three fresh observations.
An empty table or a `no_table` result is a valid frame and does not establish
that an object can be grasped. Inspect `/rebotarm/perception/objects` to check
the actual detections.

```bash
ros2 action send_goal /rebotarm/runtime/run rebotarm_interfaces/action/RunTask \
  "{kind: inspect, command_id: '$(cat /proc/sys/kernel/random/uuid)'}"
ros2 topic echo --once /rebotarm/runtime/state
```

Motion and calibration require their own readiness checks, control ownership
and explicit authorization. Never switch the running profile or terminate a
Runtime supporting an arm to recover a task. Verify physical support, stop
confirmation and executor ownership first.

## Optional systemd user service

The example at `share/rebotarm_bringup/systemd/rebotarm-observe.service` in
the install prefix starts the default observer only. It expects a workspace at
`~/Project/rebotarm-ros2-stack`, domain 0 and local-only ROS participants.
Review those settings and the existing input publishers before use. Installation
of the package does not enable the service.

```bash
mkdir -p ~/.config/systemd/user
cp "$(ros2 pkg prefix --share rebotarm_bringup)/systemd/rebotarm-observe.service" ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable --now rebotarm-observe.service
journalctl --user -u rebotarm-observe.service -f
```

For startup before login, the service account needs a user manager available
at boot (for example via administrator-managed lingering). Stop and disable
the example with `systemctl --user disable --now rebotarm-observe.service`
before launching another Runtime in the same domain.

## Isolated test

Build both perception and bringup with `BUILD_TESTING=ON`, source the overlay
and run `colcon test --packages-select rebotarm_bringup --return-code-on-test-failure`.
The test launches the installed default configuration on local domain 193 in
a temporary home directory, publishes synthetic camera, TF and clock samples,
verifies the Action, denial of motion and duplicate IDs, and waits for shutdown.
No physical device or Mac client participates.
