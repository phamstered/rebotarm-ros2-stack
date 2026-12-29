# 架构与包

本文档从仓库 `src/` 的实现归纳栈结构。历史「仅主从遥操」叙述若与代码冲突，以代码为准。

[Jetson Robot Runtime](./runtime) 在应用层提供本地任务入口。相机和 TF 进入独立感知节点。Runtime 记录任务归属并调用运动或标定适配器，桌面可通过 Gateway 查询或提交监督任务。

## 分层视图

```
应用 / 命令源
  · MoveIt2 (move_group → FollowJointTrajectory)
  · joint_state_relay (leader → follower；mode: gazebo | real | ros2_control)
  · 直接话题/action（arm_teleop / trajectory / 标定服务）
        │
        ▼
ros2_control 控制器层（controller_manager）
  · JointTrajectoryController / JointGroupPositionController
  · JointStateBroadcaster
  · GravityCompensationController（effort-only）
  · Joint4CalibrationController（与重力控制器互斥）
        │  接口名匹配：jointN/position · jointN/velocity · jointN/effort
        ▼
硬件后端（三选一，勿混用同一物理臂）
  · Gazebo: ign_ros2_control / mock_components
  · micro-ROS: microros_stm32h723_bridge/MicroRosSystem
  · CAN 直驱: rebotarm_hw_driver（绕过 ros2_control 插件，吃 /joint_commands）
        │
        ▼
物理 / 仿真
  · Ignition Gazebo 6 · STM32H723（agent 串口）· can0 MIT 电机
```

**主从跟随**只是「应用 / 命令源」里的一种：`joint_state_relay` 把主臂 `joint_states` 映射后写入从臂后端。同一后端也可由 MoveIt、轨迹 action、重力标定脚本驱动。

## 设备拓扑（部署参考）

| 设备 | 角色（代码中的用法） |
|------|----------------------|
| Jetson ORIN Nano | 主臂串口驱动；CAN 或 micro-ROS 从臂；relay / `start_arm_teleop.sh` |
| Ubuntu 22.04 AMD64 | Gazebo Fortress 仿真从臂（`ROS_DOMAIN_ID=1`） |
| 开发机 | `scripts/sync_and_build.sh` 同步与远端编译 |

连接：主臂串口；从臂 `can0`（CAN 路径）或 `/dev/ttyACM0` + `micro-ros-agent`（micro-ROS 路径）。仿真场景用 `domain_bridge` 跨 DDS domain。

## `src/` 包（实现真相）

| 包 | 类型 | 职责（对齐代码） |
|----|------|------------------|
| **`rebotarm_gazebo`** | ament_cmake | B601 URDF/Xacro、meshes、Gazebo 世界、`ros2_controllers.yaml`、`rebotarm_gazebo.launch.py`、RViz / gz↔ROS 桥脚本 |
| **`rebotarm_moveit_config`** | ament_cmake | MoveIt2：SRDF、OMPL、KDL、`demo.launch.py`（mock）、`gazebo_demo.launch.py`、控制器与限位 YAML |
| **`microros_stm32h723_bridge`** | ament_cmake（`src/plugin/`） | `hardware_interface::SystemInterface` 插件；自定义 msg；Pinocchio 重力库；三个 `controller_interface` 插件（重力、Joint4 标定、VLA position）；arm / bridge launch；mock / smoke 脚本、只读状态转发器 |
| **`rebotarm_hw_driver`** | ament_python | 经 `reBotArm_control_py` 的 CAN MIT 从臂节点：订阅 `/joint_commands`，发布 `joint_states`，内建 RETURN/HOLD/TRACK 与重力前馈 |
| **`joint_state_relay`** | ament_python | 主→从映射与限速；三种 mode；`domain_bridge`；`calibrate_gripper` |

辅助目录（非独立 ROS 包）：`scripts/`（启动与校准）、`debug/`（振动/通信诊断）、`systemd/`（micro-ROS agent 单元）、`specs/`。

## micro-ROS 桥：硬件与控制器

插件注册（pluginlib）：

| 类 | 基类 | 作用 |
|----|------|------|
| `microros_stm32h723_bridge/MicroRosSystem` | `SystemInterface` | 7 槽位 MIT：读 `/stm32/joint_states`，写 `/stm32/joint_commands`；模式 HOLD/TRACK/RETURN/DISABLE；`safe_stop` 服务 |
| `…/GravityCompensationController` | `ControllerInterface` | 只占 **effort** 命令接口；Pinocchio 重力及可选的实测速度摩擦前馈 |
| `…/Joint4CalibrationController` | `ControllerInterface` | 多姿态回归（gravity_scale / 偏置 / camera_link 等效质量）；与重力控制器 **互斥** |
| `…/VlaPositionController` | `ControllerInterface` | 订阅 `/vla/joint_chunk`，只写 joint1–6 position；与 teleop / trajectory **互斥** |

受管 MIT 和 POS_VEL 共用 `activate_pos_vel.py` 编排。它核验本次启动的 Manager 和未激活硬件，串行加载控制器到 inactive，确认写循环推进后请求一次硬件激活。插件沿用同一控制循环发布实测位置保持帧。待固件收帧确认后，辅助进程用一次严格切换激活关节状态广播器和所需 JTC，MIT 预设同时激活重力补偿。辅助进程只调用服务，不发布电机命令。详见 [模式切换状态机](./trajectory-session)、[启动调度](./trajectory-scheduling) 和 [启动与日志](./motor-control-v2#pos-vel-启动与日志)。

`stm32h723_arm.launch.py` 用 launch 参数组合位置控制器与重力/标定。两个只读转发节点保留 `stm32_state_republisher.py` 进程入口及各自的反馈时钟。`_stm32_feedback` 扩展通过 rclcpp 单线程执行器收发消息，复用关节排序和输出缓冲区，逐帧由 Python `FeedbackClock` 判定源时间。动态 TF 不直接订阅 `/stm32/joint_states`：`robot_feedback_republisher` 先做时间戳准入，再发布未降频的 `/robot_feedback/joint_states`，以及按单调时钟限到 **20 Hz** 的 `/robot_feedback/tf_joint_states`。`robot_state_publisher` 把 `/joint_states` 重映射到后者，并设置 `ignore_timestamp=true`（只绕过 RSP 自己的旧 epoch 节流，不绕过 republisher 的准入）。ros2_control 的 `/joint_states` 在硬件 unconfigured 时可能停在最后一次位置，不能用于相机点云的实时 TF。准入规则与 `~/time_sync_status` 见 [数据采集质量](./data-collection)。

[重力辨识](./gravity-identification)的受管模式下，Desk Bridge 将目标交给 `gravity_identification_controller`。MIT 插件独占六轴 effort，POS_VEL 插件只读。专用 JTC 换姿，按同一帧实测角与反馈力矩拟合。仅 MicroRosSystem 发送掩码 MIT 或 V2 命令，可选择在后台记录控制与采样过程。独立的 `/StartGravityID` 只用于旧版独占环境。

受管大行程由桌面预览、控制器独立复核。仅首段允许从[六轴 HOME 附近](./gravity-identification#大行程从-home-附近起步)直接进入采样区间。Bridge 传递已确认的实测起点和原范围，无需 MoveIt 提供在线 HOME，也不更改 JTC 容差。

[自动摩擦辨识](./identification-compensation)使用插件安装的轨迹生成库，由 Desk Bridge 根据实测起点生成单轴轨迹并经当前受管 MIT JTC 下发。小行程默认两档，优先对称往返，只有一侧可用时核对起点和方向再生成单侧轨迹。可选三档由 Bridge 与轨迹库按已确认的起点、实际反馈和限位核对双侧、偏置或单侧方案。三档不与大行程混用。两条路径均可选大行程。重力节点按已加载的六轴 URDF、摩擦轨迹库按测试轴限位，分别重算有效范围并核对已确认的预览。桌面端从带源时间的 JointState 进行正反向配对。参数应用通过控制器的原子参数服务及回读完成，STM32 协议保持不变。

硬件 `write()` 转发当轮控制器力矩并按协议槽位限幅，无轨迹积分补偿。常规重力前馈来自 `gravity_compensation_controller`，标定由独立的互斥控制器计算。显式 MIT HOLD 仍可逐帧更新重力，见 [控制器](./controllers#mit-前馈力矩与主动-hold)。

| 参数 | 取值 | 效果 |
|------|------|------|
| `position_controller` | `teleop` / `trajectory` / `none` | 激活 teleop、轨迹，或纯 effort 调参 |
| `enable_gravity_controller` | bool | 与位置控制器可并存（不同接口） |
| `enable_joint4_calibration` | bool | 加载标定控制器（通常 inactive，由守卫脚本激活） |
| `enable_gripper` | bool | 导出夹爪 position/velocity/effort；`required_joint_mask` 0x7F vs 0x3F |
| `state_only` | bool | 不启 ros2_control 命令路径；`stm32_state_republisher` 发布 `/joint_states`。`robot_feedback_republisher` 在普通模式和 state-only 下都会运行 |

消息契约：`JointCommand.msg`（`sequence`、`mode`、固定 `float32[7]` 的 position / velocity / kp / kd / effort）与 `HardwareStatus.msg`（`last_command_sequence`、`mode`、`active_joint_mask`、`fault_code`）。

## 关节中继三种 mode

| `mode` | 配置文件 | 输出 |
|--------|----------|------|
| `gazebo` | `relay.yaml` | `FollowJointTrajectory` → Gazebo `arm_controller` / `gripper_controller` |
| `real` | `relay_real.yaml` | `sensor_msgs/JointState` → `/joint_commands`（CAN 驱动） |
| `ros2_control` | `relay_microros_arm.yaml` | `Float64MultiArray` → `/arm_teleop_controller/commands`（及夹爪 teleop） |

映射：`follower = sign * leader + offset`；leader `joint7_left` → `gripper_finger_left_joint`。仿真跨机时 `domain_bridge`：domain 0 `/joint_states` → domain 1 `/leader/joint_states`。

## MoveIt 与仿真

默认规划和真实 `move_group` 的 URDF 均在 `base_link` 下固定[工作台碰撞盒](./worktable)，顶面 z=0。SRDF 仅免检工作台与固定底座。物理模型与辨识所用的惯量不变，自动重力路径另有独立净空检查。

- **独立规划验证**：`rebotarm_moveit_config/demo.launch.py` → `mock_components/GenericSystem`
- **仿真规划**：`gazebo_demo.launch.py` 包含 `rebotarm_gazebo.launch.py` + `move_group`
- **真机规划**：`real_move_group.launch.py` 只起 `move_group`，不创建硬件、不切换控制器。六轴规划上限 **2 rad/s、2 rad/s²**，默认缩放 1.0；夹爪 **0.02 m/s、0.04 m/s²**。`enable_gripper:=true` 时同时映射 `gripper_trajectory_controller`
- Gazebo 控制器：`arm_controller` + `gripper_controller`（`JointTrajectoryController`，`update_rate` 500 Hz，`state_publish_rate` 200 Hz）。`start_gazebo.sh` 会额外 spawn `gripper_controller`
- SRDF 规划组：`arm`（六轴 KDL 与 HOME）、`gripper`、`arm_with_gripper`（扁平七关节，无单独七轴 IK）。`arm_with_gripper` 的 `link6` 位姿目标由 MoveIt 按关节集合包含关系复用 `arm` 的 KDL，再与夹爪关节采样组合
- `moveit_controllers.yaml` 的执行目标名是 **`arm_trajectory_controller`**。Gazebo / MoveIt demo 的 ros2_control 控制器仍叫 **`arm_controller`**，两边名字并不相同

## 技术栈

- ROS 2 Humble · ros2_control · controller_manager
- Ignition Gazebo 6 (Fortress) · gz_ros2_control
- MoveIt2（OMPL · KDL · MoveItConfigsBuilder）
- Pinocchio（重力与标定）
- micro-ROS Agent（串口 XRCE-DDS；本仓库不包含固件）
- 可选外部：`stararm102_description` / `robo_driver`（主臂，Jetson overlay）


拖动示教使用 `position_controller=teaching`：六轴只接受重力控制器的 effort（默认纯重力，启用摩擦时也包含摩擦前馈），夹爪保持零主动输出并提供标定反馈。硬件校验专用增益，拒绝七轴 position/velocity 及夹爪 effort 控制器接管；不启动夹爪 JTC。桌面通过只读适配器核验 `drag_teaching` / `manual_teaching_gripper` 标记、控制器与反馈，保存七轴实测姿态；不发送夹爪运动目标。

示教沿用同一 `MicroRosSystem` MIT 准入：发现 V2 状态后，必须持续获得新鲜、已验证的 MIT 模式，且没有 V2 owner/lease。POS_VEL、切换中、故障或 V2 状态失效时拒绝控制器接管并锁存运动禁止，停止发布而不自动覆盖下位机为 DISABLE；实际 HOLD/物理保护由固件执行并需反馈核验。状态恢复不重放旧轨迹。MIT 示教 Kp=0 时 HOLD 不代表位置锁定，详见 [异常保持边界](motor-control-v2.md#hold-与异常处理的边界)。部署确认支持 V2 的固件时，可使用 `require_motor_control_status:=true` 从启动起强制要求该状态；示教不会自动改写驱动模式或取得 V2 租约。

## Docker runtime

Humble 容器使用 host 网络及独立 PID 命名空间，构建目录与 host 分离。部署与权限边界见 [Docker 运行说明](docker.md)。
