# 构建与运行

在已 source ROS 2 Humble 的 shell 中操作。路径与主机角色见 [架构与包](./architecture)。

## 本地编译与测试

首次构建前安装工作区依赖，包含 PCL、OpenCV、SQLite 和 nlohmann JSON。外部 overlay 由现场提供，`ament_python` 构建类型由 colcon 和 setuptools 处理。新机器上若尚未初始化 rosdep，安装工具后先运行一次 `sudo rosdep init`，再更新索引。

```bash
sudo apt-get update
sudo apt-get install -y python3-colcon-common-extensions python3-setuptools python3-rosdep
rosdep update --rosdistro humble
rosdep install --from-paths src --ignore-src -y \
  --rosdistro humble \
  --skip-keys "stararm102_description micro_ros_agent ament_python"
```

以下命令按包顺序构建，每包最多两个编译任务。测试使用本机隔离域，运行前请确认 [CI 说明](./ci) 中列出的测试域空闲。

```bash
source /opt/ros/humble/setup.bash
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential \
  --symlink-install --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=221 colcon test --return-code-on-test-failure
colcon test-result --verbose
```

单包迭代：

```bash
colcon build --packages-select joint_state_relay
colcon build --packages-select microros_stm32h723_bridge
```

## 同步到远端并编译

```bash
./scripts/sync_and_build.sh
```

请先在两台远端机器安装上述依赖。脚本用 `rsync --delete` 同步 `src/` 和 `scripts/` 到 Jetson 与 Ubuntu，运行前请确认不会误删远端文件。两台机器依次编译，每次构建一个包，每包最多两个并行编译任务。任一远端编译失败时脚本停止并返回错误。

## 场景：仿真与规划（无需真机从臂）

| 场景 | 命令 | 说明 |
|------|------|------|
| Gazebo 从臂 | `./scripts/start_gazebo.sh`（无头：`--headless=True`） | Ubuntu；`ROS_DOMAIN_ID=1` |
| 从臂 RViz | `./scripts/start_follower_rviz.sh` | 可视化 |
| MoveIt mock demo | `ros2 launch rebotarm_moveit_config demo.launch.py` | 无 Gazebo / 无硬件 |
| MoveIt + Gazebo | `ros2 launch rebotarm_moveit_config gazebo_demo.launch.py` | 规划到仿真控制器（控制器名仍是 `arm_controller`） |

### Gazebo 约定

- 使用 `ign gazebo`（不要用 `gz sim`）：当前 gz_ros2_control 针对 ign-gazebo6
- 模型 spawn 用 `ign service`（不要用与 ign6 不兼容的 `ros_gz_sim create`）
- `LD_LIBRARY_PATH` 与 `IGN_GAZEBO_SYSTEM_PLUGIN_PATH` 需包含 `/opt/ros/humble/lib`
- URDF 中 `package://` 需替换为绝对路径（`scripts/prepare_urdf.py`）
- `base_link` 通过 world fixed joint 固定在世界原点

## 眼在手外 D435i 与腕部 Gemini 305 {#dual-camera}

在 Jetson 安装 Humble 的 `realsense2_camera` 和 [Gemini 305 驱动](gemini305-camera.md)。从工作区根目录运行 `colcon build --symlink-install --packages-select rebotarm_gazebo`，在两个终端分别加载 `source /opt/ros/humble/setup.bash` 和 `source install/setup.bash`，然后各执行一条命令。已启动的相机无需重复启动。

```bash
# 终端 1 · 左腕
ros2 launch rebotarm_gazebo left_wrist_camera.launch.py camera_backend:=gemini305 gemini_profile:=realtime
# 终端 2 · 外置
ros2 launch rebotarm_gazebo external_d435i.launch.py
```

双机示例使用腕部 `realtime` 档（640×480、30 fps）。也可改用 `preview`（848×530）或默认的 `full`（1280×800）。默认使用软件对齐。要在左腕启动时使用硬件对齐，追加 `gemini_align_mode:=hw`，详见[对齐模式与验证](gemini305-camera.md#d2c)。切换后请重新读取腕部 `CameraInfo`。

| 相机 | Topic 前缀 | 彩色与对齐深度的光学帧 |
|---|---|---|
| Gemini 305 | `/cameras/left_arm/wrist` | `gemini305_left_wrist_color_optical_frame` |
| D435i | `/cameras/external/d435i` | `d435i_color_optical_frame` |

两路分别提供 `color/image_raw`、`color/camera_info`、`aligned_depth_to_color/image_raw` 和 `aligned_depth_to_color/camera_info`。双机时腕部入口必须明确指定 `camera_backend:=gemini305`。若另接多台 D435i，外置入口要求用 `serial_no:=设备序列号` 指定一台，保留开头的零。多个实例不能共用同一个外置名称。

外置入口调用 [RealSense ROS 驱动](https://github.com/realsenseai/realsense-ros) 的 `rs_launch.py`，限定型号为 D435I。它在独立作用域中固定节点和帧名，启用单机彩色与深度同步、深度对齐及相机内部 TF。默认两路流均为 640×480、30 fps，带宽不足时可加 `fps:=15`。同步只作用于单台相机。以下为同等核心参数的原厂命令，和外置入口二选一。直接调用时由操作者确保只选中一台相机，指定纯数字序列号时使用 `serial_no:=_设备序列号`。

```bash
ros2 launch realsense2_camera rs_launch.py \
  camera_namespace:=cameras/external camera_name:=d435i device_type:=D435I \
  rgb_camera.color_profile:=640x480x30 depth_module.depth_profile:=640x480x30 \
  enable_color:=true enable_depth:=true enable_sync:=true align_depth.enable:=true \
  publish_tf:=true wait_for_device_timeout:=8.0
```

### Robot View 的 D435i 辅助画面

`external_d435i.launch.py` 同时拉起 `/cameras/external/d435i_preview`。此节点通过 `/cameras/external/d435i/color/preview` 提供 320×240 的 RGB 预览，供 AI 模式的「多画面」使用。使用系统 Python 的 `python3-numpy`、`rclpy` 与 `sensor_msgs`。直接运行上面的原厂命令只会启动相机驱动。

预览采用 `sensor_msgs/msg/Image` 和 `BEST_EFFORT + VOLATILE + KeepLast(1)`。有预览订阅者时才订阅外置彩色原图。新帧到达时读取最新一帧并缩图，保留采集时间戳和光学帧。定时器只检查订阅需求。来源不是 D435i 彩色光学帧、源图达到 500 ms、尺寸或编码不符合配置时跳过。无预览订阅者时释放原图订阅。

默认 `preview_fps:=30`。辅助预览进程通过 `nice -n 5` 降低 CPU 调度优先级，让腕部数据处理在争用时优先运行。如需减少辅助图的带宽和处理负载，可在启动外置相机时选 15 Hz。

```bash
ros2 launch rebotarm_gazebo external_d435i.launch.py preview_fps:=15
```

`preview_fps` 只控制辅助图的目标频率，按源图时间戳节流，支持 15 和 30。采集参数 `fps` 独立控制原始彩色和深度。原图为 15 fps 时预览不会补帧。负载较高时实际频率可能降低。

该图像只供观察，标定和数据采集继续使用 640×480 原图及对应 CameraInfo。不要直接将原图内参应用于缩小图。升级后需重新启动外置 D435i 的 launch。腕部相机无需重启。

```bash
ros2 topic info -v /cameras/external/d435i/color/preview
ros2 topic hz /cameras/external/d435i/color/preview
```

**外参边界**　D435i 只发布以 `d435i_link` 为根的相机内部变换。眼在手外标定前不发布 `base_link → d435i_link`，也不连接到 `camera_link` 或 `link6`。共用 `/tf_static` 时两台相机的子帧名称各自独立。标定完成前可以读取图像和内参，不能直接将它的点云用于基座坐标下的定位。

**眼在手外自动标定**　固定 D435i，将 ChArUco 板刚性安装在 link6 上。按 [ROS 2 独立标定步骤](https://github.com/phamstered/rebotarm-ros2-stack/blob/main/scripts/handeye/README.md) 核对标定板参数、最远板角距离和 joint4 活动区间。先用 `ros2 run rebotarm_calibration run.py --preflight` 配合配置、URDF 和输出目录执行只读检查。现场确认后，单独启动六轴 POS_VEL 发送进程和采集客户端。首次标定可从当前停稳姿态估计初值，直接使用原始 RGB 和图像时刻 TF，在 30 个姿态中留出 6 个独立复验。检查 HTML 报告中的 `base_link ← d435i_link` 机身变换。结果不会自动写入生产 TF。该流程没有碰撞规划，必须核对整段运动和附加标定板的空间。

以下检查应在每个数据话题上看到唯一的对应发布者。对齐深度的 `frame_id` 应与表中的光学帧一致。

```bash
for prefix in /cameras/left_arm/wrist /cameras/external/d435i; do
  for stream in color aligned_depth_to_color; do
    ros2 topic info -v "$prefix/$stream/image_raw"
    ros2 topic info -v "$prefix/$stream/camera_info"
  done
  ros2 topic echo "$prefix/aligned_depth_to_color/image_raw" sensor_msgs/msg/Image \
    --once --qos-reliability best_effort --field header
done
```

### 旧款 RealSense 腕部配置

Gemini 305 的独立 URDF 挂载及 2026-12-09 标定记录见 [相机文档](gemini305-camera.md)。仅在 RealSense 实际安装于左腕时使用 `left_wrist_camera.launch.py camera_backend:=realsense`。该路径固定 `camera_namespace=cameras/left_arm`、`camera_name=wrist`，开启彩色、深度、对齐深度和帧同步。Topic 前缀为 `/cameras/left_arm/wrist/`。`camera_link → left_arm/wrist_link` 的零位姿静态 TF 把 RealSense 光学帧接到 URDF 手眼外参。`link6 → camera_link` 使用 2026-09-12 标定四元数 `xyzw=[0.598366, 0.00397963, 0.801167, 0.00856162]`。真机动态 TF 来自 20 Hz 的 `/robot_feedback/tf_joint_states`，不是未配置硬件时可能冻结的 `/joint_states`。

## 场景：主从跟随（应用层）

| 位置 | 命令 |
|------|------|
| Jetson（仿真从臂） | `./scripts/start_jetson.sh --mode=gazebo` |
| Jetson（CAN 真机从臂） | `./scripts/start_jetson.sh --mode=real` |
| Ubuntu（配合 gazebo 模式） | `./scripts/start_gazebo.sh` |

## 场景：micro-ROS ros2_control 真机

前置：systemd `micro-ros-agent-stm32h723`（或等价 agent）已占用串口；固件 active mask 满足关节集合（臂 `0x3F`，含夹爪 `0x7F`）。

仓库里的 `systemd/micro-ros-agent-stm32h723.service` 是一台主机的示例：`User=jialiang`、`ROS_DOMAIN_ID=0`、固定 USB by-id 串口、波特率 921600。换机器要改用户和串口。arm launch 默认 `start_agent:=false`，避免再启一个 agent 抢同一串口。

```bash
# 带守卫的完整管线（默认 teleop 位置控制器）
./scripts/start_arm_teleop.sh --clean=true

# 轨迹控制器 + 重力前馈
./scripts/start_arm_teleop.sh \
  --position-controller=trajectory --gravity=true --clean=true

# 纯重力调参（无位置控制器；硬件先 inactive）
./scripts/start_arm_teleop.sh \
  --position-controller=none --gravity=true --clean=true

# Joint4 多姿态标定
./scripts/start_arm_teleop.sh --mode=calibration --clean=true

# 仅反馈、不启命令路径
ros2 launch microros_stm32h723_bridge stm32h723_arm.launch.py state_only:=true
```

开发用 mock（无 agent）：

```bash
ros2 run microros_stm32h723_bridge mock_stm32_node.py
ros2 launch microros_stm32h723_bridge stm32h723_bridge.launch.py start_agent:=false
```

单电机冒烟（固件 mask=`0x01`）：

```bash
ros2 run microros_stm32h723_bridge single_motor_smoke_test.py \
  --target 0.05 --kp 2.0 --kd 0.2 --duration 2.0
```

## 校准与诊断

| 工具 | 用途 |
|------|------|
| `scripts/measure_zero_offset.py` / `measure_gripper*.py` | 关节 / 夹爪映射 |
| `ros2 run joint_state_relay calibrate_gripper` | 主臂↔STM32 夹爪端点（只读采样） |
| `scripts/monitor_topics.sh` / `monitor_gripper.py` | 话题与夹爪监控 |
| `scripts/debug_gazebo_data_flow.sh` | Gazebo 数据流 |
| `scripts/sample_moveit_tracking_error.py` | MoveIt 跟踪误差采样 |
| `debug/` | Joint4 振动、通信、电机参数等诊断流水线 |

校准后更新对应 `joint_state_relay/config/*.yaml` 或硬件 xacro 中的 scale/offset，再 `colcon build` 并重启节点。

## SSH 约定

- Jetson：`ssh damiao`
- Ubuntu：`ssh ubuntu`
- 新脚本需 `chmod +x`

## Teleop discovery and signal shutdown

`start_arm_teleop.sh` selects the installed `joint_state_relay/config/fastdds_udp.xml` (source fallback before install) when no explicit `FASTRTPS_DEFAULT_PROFILES_FILE` or `FASTDDS_DEFAULT_PROFILES_FILE` exists. It uses UDPv4 for the processes it starts; it does not remove live `/dev/shm` files or change micro-ROS Agent systemd configuration. This avoids stale/deleted SHM lock files isolating an already-running desktop Bridge from newly started nodes. An explicitly supplied XML profile keeps precedence; UDP may have different camera bandwidth/CPU costs.

For `--profile=trajectory_mit` and `--profile=trajectory_pos_vel`, the installed `microros_stm32h723_bridge/config/fastdds_trajectory.xml` takes precedence over the bundled default when present. This profile keeps UDPv4 and uses 350 ms participant announcements for the supervisor and launch processes. Explicit deployment profiles still win. Rebuild `microros_stm32h723_bridge` to install the trajectory profile.

Rebuild `joint_state_relay` when updating this startup script:

```bash
colcon build --symlink-install --packages-select joint_state_relay
source install/setup.bash
```

The managed leader process now runs `ros2 run joint_state_relay leader_driver --ros-args -r __ns:=/leader -p lock:=disable`. This adapter uses the existing external `robo_driver.robo_driver.Arm_contorl` node and its cleanup method; the Star Arm SDK, serial path, joint mapping and local vendor changes stay external. Both leader and relay treat `KeyboardInterrupt` / `ExternalShutdownException` as expected ROS signal shutdown, clean the node/context, and propagate other failures. A native `RCLError` from a wait-set shutdown race is ignored only after `rclpy.ok()` confirms that the context has closed; the same error in a live context remains a failure. The prior safe-stop confirmation before process cleanup, STM32 fault/feedback checks and startup acknowledgements still apply. STM32 JointState timeout remains an error.

### Leader monitor feedback validation

If startup stops at `[3/9] Leader arm ROS feedback` with `NoneType * float`,
a Star Arm servo has no valid monitor angle. The managed `leader_driver` adapter
now clears cached `angle_monitor` values before each synchronous SDK request and
publishes only complete frames with finite numeric angles for all configured servos.
A missing reply, undiscovered servo or invalid angle drops the entire frame and
logs the affected servo IDs (throttled to once per two seconds). It never fills zeros
or refreshes the timestamp of cached feedback. Complete replies resume publication
automatically; persistent missing replies still fail the existing startup timeout.
Serial/SDK exceptions and invalid conversion results remain errors.

Check leader power, serial wiring/path and servo discovery when those warnings persist.
Rebuild/install `joint_state_relay` using the commands above; updating desktop files
alone does not update the running ROS node. The adapter retains the vendor constructor,
serial settings, joint names, angle conversion and cleanup. It only replaces monitor
feedback assembly. No torque or follower safety gates are changed. These checks prove
receipt during the SDK query, not hardware acquisition timestamps (the SDK does not
expose those timestamps).

Read-only / isolated checks (use a nonzero ROS domain, no serial hardware):

```bash
colcon test --packages-select joint_state_relay
colcon test-result --verbose
ROS_DOMAIN_ID=222 python3 src/joint_state_relay/test/smoke_lifecycle_signals.py
```

The signal smoke test substitutes a synthetic vendor module and exercises repeated SIGINT/SIGTERM for the actual installed leader/relay executables, plus genuine initialization failure propagation.

## 保存点位的真机 MoveIt 服务

已通过原启动流程激活真实轨迹控制器后，单独运行：

```bash
ros2 launch rebotarm_moveit_config real_move_group.launch.py
```

该入口不激活硬件、不切换控制器，只使用 OMPL。它复用 micro-ROS URDF、当前相机安装变换、SRDF，以及米制 `/joint_states`。默认只把轨迹交给已在运行的 `arm_trajectory_controller/follow_joint_trajectory`。夹爪轨迹控制器已经激活时：

```bash
ros2 launch rebotarm_moveit_config real_move_group.launch.py enable_gripper:=true
```

`enable_gripper:=true` 会把 `gripper_trajectory_controller` 加入 MoveIt 控制器表，并从展开后的硬件 xacro 读取夹爪 scale、offset 和 0–0.05 m 限位。规划组是 `arm`、`gripper`、`arm_with_gripper`。`arm_with_gripper` 可以同时做 `link6` 位姿和夹爪关节目标；没有单独的七轴 IK。六轴规划上限为 2 rad/s、2 rad/s²，默认缩放 1.0；夹爪为 0.02 m/s、0.04 m/s²。这是规划上限，不改 MIT 增益、固件限幅或重力补偿。起点容差 0.01 rad。`demo.launch.py` 仍只用于 mock。

规划副本已包含 [z=0 固定工作台](./worktable)。实机和仿真通过同一份工作台几何与 SRDF 检查活动连杆和两指。更新后按现场流程安全重启规划服务，核对运行中 `move_group` 的 URDF 与 SRDF。两种自动辨识会独立构造 MoveIt 场景，另见[桌面净空](./gravity-identification#桌面净空)。

环境碰撞依据 Planning Scene 中的已知障碍物；上位机显示 RGBD 点云不等于点云已注册为碰撞环境。可在无硬件的隔离域运行真实规划/障碍物拒绝验证：

```bash
ROS_DOMAIN_ID=226 python3 src/rebotarm_moveit_config/test/test_real_moveit_planning.py
```

测试启动自己的 move_group，只调用状态有效性与规划服务，不发送执行目标；退出时清理临时进程。

## 真机轨迹速度前馈与启动连续性

部署时同时更新 `stm32h723_arm.launch.py`、`arm_controllers.yaml` 和 `arm_trajectory_mit.yaml`。显式 MIT 轨迹的六轴终点位置容差为 0.1 rad，POS_VEL 与 legacy 仍为 0.05 rad。详见 [JTC 终点容差](./controllers#jtc-终点容差)。

真机 arm profile 的 joint1–joint6 导出 position、effort、velocity 命令接口；启用夹爪时 `gripper_finger_left_joint` 同样导出这三类命令。`arm_trajectory_controller` 与 `gripper_trajectory_controller` 认领 position+velocity，重力控制器仍只认领 effort。JTC 插值速度仅在 TRACK 且该速度接口已认领时发到 STM32。Teleop、VLA 和夹爪 position 控制器不认领 velocity，前馈速度保持 0。velocity 接口停止或重新启动时清零残值，HOLD/RETURN/DISABLE 的目标速度恒为 0。旧 position+effort profile 仍兼容，速度只来自已认领的 velocity 接口。MIT 力矩按增益文件与电机逐轴上限中较小值转发。首次启动更新后的配置前核对固件是否支持 24.3/6.3 N·m 逐轴限幅及主动 HOLD 前馈，详见 [控制器](./controllers#mit-前馈力矩与主动-hold)。

更新插件、xacro 和 arm_controllers.yaml 后，需要按既有安全停机流程重启控制栈并重新激活 JTC，仅编译不改变运行中的接口。不要在机械臂维持输出时直接替换/重启进程。与 Desk 的启动连续性门禁配对使用：参考与实测位置大静差会拒绝新点位，不伪造实际起点、不放宽碰撞/起点校验。当前增益与重力模型参数未自动改变；是否改善低速黏滑须用相同点位、负载和监控采集复核。

软件链路隔离验证（仅模拟 MCU，禁止生产 Domain）：

```bash
ROS_DOMAIN_ID=229 python3 src/plugin/microros_stm32h723_bridge/test/smoke_trajectory_velocity.py
```

该测试启动自己的 mock STM32 与真实 JTC/硬件插件，确认速度非零、切回 Teleop 清零、重新激活无残值及 DISABLE 清零；退出仅清理自建进程。隔离测试通过不代表真机振动已经消除。


## RViz 手眼标定（Humble）

`moveit_calibration` 的 ROS 2 分支 `3f9d48e` 在没有 MoveGroup 场景消息时点击采样，
会进入 MoveIt 2.5.9 的 scene-only 状态等待路径，用 ROS Time 比较尚为 System Time 的初始值并导致 RViz 退出。
本仓库维护 `scripts/patches/moveit-calibration-humble-sampling.patch`，修改外部插件的采样与状态读取路径；
配套 `moveit-calibration-humble-unused-slot.patch` 删除未实现、未连接的 Qt 槽声明，避免生成的 moc 引用缺失符号。
TF 生命周期补丁让监听线程退出后再释放 Buffer，显示对象初始化补丁让尚未初始化的 RViz 面板也可安全析构；这两项覆盖采样窗口退出路径。
补丁会启动 JointState 监听，验证完整、新鲜、有限值的反馈及有效规划组；失败时不追加 TF 或关节样本。
自动规划也使用同一状态检查。手动采样无需 MoveGroup 服务，自动运动仍需要正常的规划服务及控制器。

在 Jetson 上应用与编译（保留外部工作区已有的 Humble 兼容改动）：

```bash
python3 scripts/apply_handeye_humble_patch.py ~/moveit_calibration_ws/src/moveit_calibration --dry-run
python3 scripts/apply_handeye_humble_patch.py ~/moveit_calibration_ws/src/moveit_calibration
source /opt/ros/humble/setup.bash
source ~/moveit_calibration_ws/install/setup.bash
(cd ~/moveit_calibration_ws && CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon build --executor sequential --packages-select moveit_calibration_gui)
colcon build --packages-select rebotarm_moveit_config
source install/setup.bash
ros2 launch rebotarm_moveit_config handeye_rviz.launch.py
```

补丁应用前先完整检查所有待应用文件；不兼容版本直接拒绝，重复执行不重复修改，已有采样补丁时只补齐缺失补丁。原文件备份在外部仓库
`.handeye-patch-backups/` 下，不会提交或覆盖用户其它改动。运行中的 RViz 需关闭并重新启动才能加载新库。

专用启动文件只启动 RViz，显式传递 URDF/SRDF，解决标定 Frame 下拉框因缺少语义模型而为空的问题。
默认复用 `moveit.rviz`；首次使用时通过 RViz 的 Add 添加 HandEyeCalibration 显示插件，也可用 `rviz_config:=<已保存的标定配置>` 载入自己的配置。
默认 `joint_states_topic:=/robot_feedback/joint_states`，与真机反馈保持一致；仿真需明确指定自己的测量 Topic。
当前入口按实机时间运行（`use_sim_time=false`）。它不会启动 Trajectory、MoveGroup 或发送运动。
标定时选 Eye-in-hand、机器人基座 `base_link`、末端 `link6`、Sensor 为图像 CameraInfo 对应的光学帧，
Object 为实际检测出的 `handeye_target`。选择规划组 `arm`。所有关节需持续发布；缺失或过期提示应先排查反馈，不能用增大超时掩盖。

仅在安装了外部标定插件的 ROS 环境运行实际 Qt 采样回归：

```bash
cmake -S src/rebotarm_moveit_config/test/handeye_sampling_smoke -B /tmp/handeye-sampling-smoke
cmake --build /tmp/handeye-sampling-smoke -j2
ROS_DOMAIN_ID=226 ROS_LOCALHOST_ONLY=1 ctest --test-dir /tmp/handeye-sampling-smoke --output-on-failure
```

若 Jetson 上存在多套 OpenCV，配置测试时须用 `-DOpenCV_DIR=<插件编译所用 OpenCV 的 cmake/opencv4 目录>`
指向同一版本，避免混用系统头文件与插件导出的 ArUco 头文件。该路径可从外部插件构建的 `CMakeCache.txt` 核对。

该测试只在隔离域 226 发布合成关节/TF，不连接生产控制器；覆盖无场景服务、缺失/不完整/过期/非有限值/未来时间戳反馈，
以及成功采样、恢复、删除和清空。普通 CI 运行补丁应用与启动配置测试，不声称验证了未安装的外部 GUI 插件。

## 升级辨识接口

需配套安装 Humble 的 MoveIt Core、MoveIt 消息与工作区依赖，同时构建 `rebotarm_moveit_config` 和 `microros_stm32h723_bridge`。物理 URDF、规划配置和 SRDF 必须来自同一版本。更新 ROS 接口后重新构建 Bridge 和桌面，核对接口版本 2。旧专用模式、控制器、启动参数和 Action 不能与新版混用。

仅在现场已核验安全、关闭输出且旧控制进程完全退出后升级。旧的生成接口会使 Python 或原生类型支持加载错误。在默认分包工作区根目录运行下面的迁移命令，然后按本页流程构建并在干净终端加载新 overlay。

```bash
python3 src/plugin/microros_stm32h723_bridge/scripts/prepare_identification_build.py --archive
```

该命令仅在检测到旧接口时，将该插件原有的 build 和 install 分包目录移动到 `log/before-identification-v2-*`，可重复执行。`scripts/sync_and_build.sh` 在构建前调用该检查。合并安装或非常规链接布局请使用全新的构建和安装目录。构建成功不代表当前运行的进程已切换。
