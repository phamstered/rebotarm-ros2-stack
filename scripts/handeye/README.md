# Standalone POS_VEL hand-eye calibration

These scripts run on the Jetson using ROS 2 Humble and the installed STM32 message package. They do not use Robot Console, ros2_control, or MoveIt. `posvel_owner.py` owns `/stm32/motor_control` and sends `/stm32/joint_commands_v2` at 100 Hz in a separate process. `run.py` requests smooth six-axis joint paths through a private Unix socket, acquires stopped RGB/CameraInfo/TF, and solves a 30-sample PARK calibration (24 training / 6 independent validation).

Prerequisites: on-site support and clear motion area; fault-free disabled STM32 protocol 4; no other motor publishers; read-only state publisher and TF; camera stream; the same camera's manual calibration dataset as a view-prediction seed. Python must use the distro OpenCV/NumPy (`PYTHONNOUSERSITE=1`) rather than incompatible user-site NumPy 2.

The six-axis URDF range intersects firmware limits and shrinks by 0.01 rad. Startup only permits at most 0.0201 rad displacement from measured position to an in-range holding target. The restored origin must already be safe. Capture candidates stay within ±0.12 rad on joints 1–3 and ±0.35 rad on joints 4–6, and within 45 mm / 30° of origin. **There is no collision planner**; clear the complete interpolation corridor on site. The gripper receives no command.

Inputs: `config.json` holds `board`, `context`, and `source_key` (same schema as exported hand-eye data); `origin.json` is a previous capture containing named measured joints; `seed.json` is the same camera/board/context manual dataset; `limits.json` is `[six_lower_limits, six_upper_limits]` read from the URDF. Full original exports can be used for the seed. The runner checks seed camera intrinsics, dimensions, optical frame and optical/body transform against new capture.

```bash
source /opt/ros/humble/setup.bash
source ~/Project/rebotarm-ros2-stack/install/setup.bash
export PYTHONNOUSERSITE=1
export RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/Project/rebotarm-ros2-stack/src/joint_state_relay/config/fastdds_udp.xml
# Start read-only state/TF if absent. This does not load a controller.
ros2 launch microros_stm32h723_bridge stm32h723_arm.launch.py state_only:=true enable_gripper:=false
# In another terminal, create a fresh private run directory and start the owner:
mkdir -m 700 ~/handeye-run
python3 scripts/handeye/posvel_owner.py --socket ~/handeye-run/owner.sock \
  --log ~/handeye-run/owner.jsonl --limits limits.json --support-confirmed
# In another terminal (same ROS environment):
python3 scripts/handeye/run.py --owner-socket ~/handeye-run/owner.sock \
  --config config.json --origin origin.json --seed-dataset seed.json \
  --urdf src/rebotarm_gazebo/urdf/rebotarm.urdf --output ~/handeye-run --armed
```

The owner refuses competing publishers and pre-existing faults. Its only V1 DISABLE establishes proof **while already disabled**, before configuration. Once active it never automatically disables. A disconnected client, lost client heartbeat, or interrupted script requests protocol HOLD (zero position fields); the dedicated process continues refreshing the lease. A revoked lease, reboot or hardware fault stops commands and relies on firmware HOLD/protection; no automatic reacquisition/resume. SIGINT/SIGTERM request HOLD rather than exiting the active owner. Do not kill the owner while it supports the arm. A newly acquired session is required after a latched MCU fault.

Motion interpolation is quintic with peak velocity ≤0.1 rad/s; the driver cap is 0.2 rad/s. Arrival requires position error ≤0.03 rad; capture additionally requires fresh complete joint feedback, velocity ≤0.02 rad/s and position range ≤0.002 rad over ≥300 ms, plus image-time TF. Candidates are rejected if fewer than 70% board corners, coverage below 3%, margin below 2.5%, RMS above 0.8 px, max reprojection error above 2.5 px, or rotation less than 5° from a previous accepted sample. A seed predicts visibility only; no previous samples enter the new fit. No calibration is installed automatically.

Outputs: `report.html` (human-readable status, images and residuals), raw PNG images, annotated PNGs, `dataset.json`, `plan.json`, `events.jsonl`, `owner.jsonl`, `result.json`. Checkpoints survive failure. A started directory cannot replay old motion. `--resume-samples PREVIOUS_RUN` explicitly imports only accepted images/data into a new run directory, checks camera/board/context and fixed holdout roles, restores the origin and generates a fresh candidate list; it never replays previous commands. Capture starts only after confirmed protocol HOLD. A failed stopped-window capture is retried once without motion, then rejected; missing camera/TF or hardware evidence stops the run. Validation requires training and independent holdout maximum error ≤5 mm / 2°. A complete 30-point run may still fail accuracy validation; inspect the report.

Tests:
```bash
python3 -m unittest discover -s scripts/handeye -p test_geometry.py -v
python3 -m unittest discover -s scripts/handeye -p test_capture.py -v
python3 -m unittest discover -s scripts/handeye -p test_resume.py -v
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=219 HANDEYE_WORKSPACE="$PWD" python3 scripts/handeye/test_owner_ros.py
```
The latter uses a simulated MCU only, checks six-axis streaming/motion and continued HOLD after the client disconnects. Never change its ROS domain to the production domain.
