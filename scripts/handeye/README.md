# Standalone POS_VEL hand-eye calibration

These scripts run on the Jetson using ROS 2 Humble and the installed STM32 message package. They do not use Robot Console, ros2_control, or MoveIt. `posvel_owner.py` owns `/stm32/motor_control` and sends `/stm32/joint_commands_v2` at 100 Hz in a separate process. `run.py` requests smooth six-axis joint paths through a private Unix socket, acquires stopped RGB/CameraInfo/TF, and solves a 30-sample PARK calibration (24 training / 6 independent validation).

## 眼在手外 · 固定 D435i，标定板随 link6 移动

使用独立 ROS 2 节点和原有六轴 POS_VEL 发送进程。无需桌面端、Bridge、MoveIt 或 ros2_control。启动 D435i 仅提供相机内部 TF。标定前不要添加假设的基座到相机 TF。腕部流程见下方 [Eye in hand](#eye-in-hand)。

**现场准备**　固定相机和基座，把实测过的 ChArUco 板刚性安装在 link6 上，夹爪不参与保持。板、支架和线缆应在整个插值范围内有足够空间。起点必须已经能看到整板。程序不做自碰撞或环境碰撞规划，也不会驱动机械臂去找板。先排除故障并核对机械状态，在独立支撑、运动区清空且急停可用时才能进入带电步骤。

### 1. 准备环境和参数

在 Jetson 工作区根目录构建并在各终端加载相同的 ROS 环境。源码模式也可用 `python3 scripts/handeye/run.py` 和 `python3 scripts/handeye/posvel_owner.py`。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to rebotarm_calibration rebotarm_gazebo
source install/setup.bash
export PYTHONNOUSERSITE=1
export RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/src/joint_state_relay/config/fastdds_udp.xml"
export JOB="$HOME/d435i-calibration-01"
export URDF="$PWD/src/rebotarm_gazebo/urdf/rebotarm.urdf"
# 首个终端创建新目录一次。其余终端复用 JOB、URDF 和相同的 ROS_DOMAIN_ID。
mkdir -m 700 "$JOB"
cp scripts/handeye/d435i.json "$JOB/config.json"
```

核对 `config.json` 中的参数。模板按 12 × 9 格、15 mm 方格、11.25 mm 标记、DICT_5X5_250 的旧版 ChArUco 板填写。更换相机、基座、板或安装方式后更新 `source_key` 并重新标定。

- `board_reach_m` 是从 link6 坐标原点量到最远板角的距离上界，含支架偏置。请按实物测量并留余量。样例 0.30 m 只用于估计首次采样视野。
- `joint4_window_rad` 是该工位经核实的关节 4 可用区间，模板为 [-1.4, 1.4]。示例未经现场碰撞验证。与 URDF 和固件区间取交集后，两端再各内缩 0.01 rad。预检或运行中超界会拒绝继续，不能以放宽范围代替排除干涉。
- 使用 `/cameras/external/d435i/color/image_raw` 和 `color/camera_info`，禁止混用缩略图或腕部数据。机器人观测取 `/robot_feedback/joint_states` 和图像时刻的 `base_link ← link6`，相机只需 `d435i_link ← d435i_color_optical_frame`。

### 2. 只读预检

相机与只读状态发布器各在独立终端启动一次。已有对应节点时复用，避免重复发布。

```bash
ros2 launch rebotarm_gazebo external_d435i.launch.py
# 另一终端
ros2 launch microros_stm32h723_bridge stm32h723_arm.launch.py state_only:=true enable_gripper:=false
# 第三个终端，无需 owner
ros2 run rebotarm_calibration run.py --preflight --config "$JOB/config.json" \
  --urdf "$URDF" --output "$JOB/check"
```

检查 `check/report.html`、`origin-detected.png`、`origin.json`、`bootstrap.json` 和 `limits.json`。仅在预检成功且现场确认整个活动范围后继续。预检不连接电机进程，也不会发起控制动作。此时生成的候选只覆盖初始估计阶段。后续姿态取决于实测图像和固件范围。

### 3. 显式确认后采集

独立 owner 需要 STM32 已关闭输出、无故障、无租约、协议版本 ≥4 且没有其他控制发布者。**第一个命令会申请租约并给六轴上电保持**，必须确认支撑和起点，勿在有其他控制任务时使用。启动前已有的输出关闭状态会通过一次零控制字段的 DISABLE 核验。

```bash
mkdir -m 700 "$JOB/run"
ros2 run rebotarm_calibration posvel_owner.py --socket "$JOB/owner.sock" \
  --log "$JOB/run/owner.jsonl" --limits "$JOB/check/limits.json" --support-confirmed
# 保持 owner 终端运行。在另一终端确认起点、支架和路径后执行
ros2 run rebotarm_calibration run.py --config "$JOB/config.json" --urdf "$URDF" \
  --origin "$JOB/check/origin.json" --owner-socket "$JOB/owner.sock" \
  --output "$JOB/run" --armed
```

外置流程只从当前停稳姿态开始。`--origin` 用于与预检对照，检查配置、相机内参、安装、关节偏差（每轴 ≤0.01 rad）及标定板观测，不会自动恢复旧姿态。省略时以本次停稳观测为起点。仅有 `--armed` 的采集客户端才能连接 owner。

- **第一次标定**无需旧外参。先按末端位移加旋转造成的板角位移上界估计视野，在起点附近筛选最多 20 mm / 12° 的初始姿态。前 10 个合格样本中，仅用 8 个训练样本估计初值。其余姿态按实测初值投影整板，仍限制在起点 45 mm / 30°、前三轴 ±0.12 rad 和后三轴 ±0.35 rad 内。位移和角度约束针对候选终点，视野预测无法证明整段路径无干涉。
- **可选初值**可在预检和运行命令中都传入 `--seed-dataset 同一工位的dataset.json`。它的训练样本只供视野预测。正式求解只用本次数据和显式续采的数据。每第 5 个有效姿态固定为复验，共 24 个训练和 6 个复验。
- **故障与中断**时保留检查点。采集端断开时 owner 请求 HOLD，不自动 DISABLE 或回零。不可直接杀掉正在承重的 owner。丢板、停稳失败、TF/反馈异常、明显安装变化均停止外置采集。复核现场后，可使用新输出目录并加 `--resume-samples 上一轮目录` 续采。只导入同一工位已验收的样本，不重放旧轨迹。
- **结果**见 `run/report.html`。令 G 为基座到末端的位姿矩阵（base ← link6），C 为相机观测（optical ← board）。用 [OpenCV PARK](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html) 对 G 的逆和 C 求解 X。训练和独立复验分别检查 `inverse(G) × X × C` 在 link6 下的一致性，最大偏差均需 ≤5 mm / 2°。这是样本一致性指标，不代表绝对定位精度。
- `result.json` 的 `transform` 为 `base_link ← d435i_color_optical_frame`，`body_transform` 为 `base_link ← d435i_link`，`reference` 为 `link6 ← board`。矩阵均为 4×4 行优先、平移单位米。检查 `validated` 和报告，程序不自动发布生产 TF，不修改 URDF 或腕部外参。

## Eye in hand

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

## Shared owner and quality checks

The owner refuses competing publishers and pre-existing faults. Its only V1 DISABLE establishes proof **while already disabled**, before configuration. Once active it never automatically disables. A disconnected client, lost client heartbeat, or interrupted script requests protocol HOLD (zero position fields); the dedicated process continues refreshing the lease. A revoked lease, reboot or hardware fault stops commands and relies on firmware HOLD/protection; no automatic reacquisition/resume. SIGINT/SIGTERM request HOLD rather than exiting the active owner. Do not kill the owner while it supports the arm. A newly acquired session is required after a latched MCU fault.

Motion interpolation is quintic with peak velocity ≤0.1 rad/s; the driver cap is 0.2 rad/s. Arrival requires position error ≤0.03 rad; capture additionally requires fresh complete joint feedback, velocity ≤0.02 rad/s and position range ≤0.002 rad over ≥300 ms, plus image-time TF. Candidates are rejected if fewer than 70% board corners, coverage below 3%, margin below 2.5%, RMS above 0.8 px, max reprojection error above 2.5 px, or rotation less than 5° from a previous accepted sample. A seed predicts visibility only; no previous samples enter the new fit. No calibration is installed automatically.

Outputs: `report.html` (human-readable status, images and residuals), raw PNG images, annotated PNGs, `dataset.json`, `plan.json`, `events.jsonl`, `owner.jsonl`, `result.json`. Checkpoints survive failure. A started directory cannot replay old motion. `--resume-samples PREVIOUS_RUN` explicitly imports only accepted images/data into a new run directory, checks camera/board/context and fixed holdout roles, restores the origin only for eye-in-hand, and generates a fresh candidate list; it never replays previous commands. Capture starts only after confirmed protocol HOLD. A failed stopped-window capture is retried once without motion, then rejected; missing camera/TF or hardware evidence stops the run. Validation requires training and independent holdout maximum error ≤5 mm / 2°. A complete 30-point run may still fail accuracy validation; inspect the report.

Tests:
```bash
python3 -m unittest discover -s scripts/handeye -p test_geometry.py -v
python3 -m unittest discover -s scripts/handeye -p test_capture.py -v
python3 -m unittest discover -s scripts/handeye -p test_resume.py -v
python3 -m unittest discover -s scripts/handeye -p test_external.py -v
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=218 python3 scripts/handeye/test_external_ros.py
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=219 HANDEYE_WORKSPACE="$PWD" python3 scripts/handeye/test_owner_ros.py
```
The latter uses a simulated MCU only, checks six-axis streaming/motion and continued HOLD after the client disconnects. Never change its ROS domain to the production domain.
