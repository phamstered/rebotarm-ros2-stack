# rebotarm_perception

The C++17 component observes a wrist camera in the robot's ROS domain even when
no desktop or Gateway is present. It never publishes joint commands, starts
controllers or loads a camera driver. Source the stack overlay, ensure the
camera, time diagnostics and arm TF are running, then start perception.

```bash
ros2 launch rebotarm_perception perception.launch.py
ros2 topic echo --once /rebotarm/perception/objects
```

The standalone executable is `perception_node`. The equivalent loadable
component is `rebotarm_perception::PerceptionNode`. Reuse the already running
camera, robot TF and feedback relay, or use the explicit inputs of
`rebotarm_bringup edge.launch.py`. Never start a second publisher for the same
camera or TF edge. Use a trusted ROS domain.

## Inputs

| Default topic | Contract |
|---|---|
| `/cameras/left_arm/wrist/color/image_raw` | RGB8 or BGR8 |
| `/cameras/left_arm/wrist/aligned_depth_to_color/image_raw` | Registered 16UC1/mono16 mm or 32FC1 m |
| `/cameras/left_arm/wrist/color/camera_info` | Same optical frame and resolution, capture skew at most 50 ms |
| `/tf`, `/tf_static` | Transform into `base_link` at the color capture time |
| `/stm32/joint_states` | Source clock and liveness |
| `/stm32/microros_diagnostics` | Firmware synchronization status and generation when supported |

RGB, CameraInfo and aligned depth each have a bounded three-sample queue
with best-effort volatile QoS. Detection uses the newest mutually nearest
unconsumed pair within 50 ms. A pending capture can wait up to 150 ms for
its own TF. A clock reset discards queued observations and rebuilds the TF
listener. Capture age must stay below 500 ms with no more than 50 ms of lead.
The component retains the firmware clock and 200 ms convergence checks from
`rebotarm_native_core`. It cannot use an unsynchronized image as a target.

## Results and selection

- `/rebotarm/perception/objects` publishes `rebotarm_interfaces/msg/ObjectArray`
  with reliable, volatile, depth-one QoS. The header uses `base_link` and the
  RGB stamp. The array includes depth time, source frame, capture transform,
  a process/clock generation and a monotonic sequence. Only `ok` has boxes.
  `empty` or `no_table` have frame evidence but no usable objects.
  `clock_invalid`, `stale` and `error` invalidate observations.
- Call `/rebotarm/perception/select_target` with `rebotarm_interfaces/srv/SelectTarget`
  and an exact `generation`, `sequence` and `object_id` from a current array.
  Selection checks up to four recent captures and requires uninterrupted
  visibility. The new target UUID starts in confirmation. A second selection
  cannot replace it. Send only `release_target_id` with the matching UUID
  to release a target.
- `/rebotarm/perception/target` publishes `rebotarm_interfaces/msg/TrackedTarget`.
  Confirmation requires at least three matching RGBD frames. A confirmed
  target may continue as color-only after depth loss. A missing depth image
  has a zero depth stamp. An unverified surface or oblique RGB handoff
  blocks metric use. A stale RGB frame, changed clock or failed identity
  check requires a new selection. Monitor UUID, generation, advancing
  sequence, both stamps, `identity_valid` and `metric_ready` independently.
  A valid observation is not authorization to move.

## Configuration and tests

Both launch and component accept `object_detection_config` and
`visual_pick_config` paths. Defaults are under the installed
`rebotarm_native_core/config`. Review the calibrated table, ROI and camera
mount before use. New tracks require three detections. The default 5 mm
voxel grid can underestimate a small object's visible extent and cause RGB
selection to fail. Test a 3 mm grid on a recorded scene before considering
a site-specific change. Avoid touching, transparent or highly reflective objects.

Component parameters `max_width` (64–1280, default 320), `max_height`
(48–720, default 240) preserve aspect ratio. `detection_fps` (4–30, default 10)
limits tabletop detection. Selected-target tracking consumes available images
at up to approximately 30 Hz. Configuration changes require a fresh process.

`colcon test --packages-select rebotarm_perception --return-code-on-test-failure`
runs the unit tests and a localhost-only synthetic RGBD/TF setup on ROS domain
208. The fixture checks rotated and square objects, stale and mismatched input,
wrong IDs, explicit release, missing depth, loss of TF and clock generations.
The synthetic publisher is installed only for builds with tests enabled.
