# 控制栈与后端

从臂有 **三条硬件/仿真后端**；其上是共享的 ros2_control 控制器概念（或 CAN 路径上的等价逻辑）。选后端时不要对同一物理臂混开两条命令通路。

## 后端总览

| 后端 | 入口包 | 命令如何到达电机 / 仿真 | 典型启动 |
|------|--------|-------------------------|----------|
| **Gazebo** | `rebotarm_gazebo` | `JointTrajectoryController` → `ign_ros2_control` | `./scripts/start_gazebo.sh` |
| **CAN MIT** | `rebotarm_hw_driver` | `/joint_commands`（JointState）→ Python MIT 环（含重力） | `./scripts/start_jetson.sh --mode=real` |
| **micro-ROS** | `microros_stm32h723_bridge` | ros2_control `MicroRosSystem` → `/stm32/joint_commands` → agent → STM32 | `stm32h723_arm.launch.py` / `./scripts/start_arm_teleop.sh` |

关节中继只是命令源适配器，配置见：

- Gazebo：`joint_state_relay/config/relay.yaml`（`mode: gazebo`）
- CAN：`relay_real.yaml`（`mode: real`）
- micro-ROS teleop：`relay_microros_arm.yaml`（`mode: ros2_control`）

## 受管辨识预设

| 模式 | 机械臂位置与速度 | 六轴 effort | 夹爪 |
|---|---|---|---|
| 重力辨识 · MIT | `gravity_id_arm_controller` | `gravity_identification_controller` | `gravity_id_gripper_controller` 保持当前位置，必须配置 |
| 重力辨识 · POS_VEL | `gravity_id_arm_controller` | 无。`gravity_identification_controller` 只读取状态 | `gravity_id_gripper_controller` 保持当前位置，必须配置 |
| 摩擦辨识 · MIT | `arm_trajectory_controller` | `gravity_compensation_controller` | 配置后由 `gripper_trajectory_controller` 保持 |

三个预设都启用 `joint_state_broadcaster`。激活只建立保持，需在辨识页单独确认运动。重力模式只加载表中对应控制器和广播器，专用 JTC 接收整臂目标，普通 MoveIt、遥操和 J4 标定入口无法复用这些控制器。ROS 内部只允许可信的任务源访问控制接口。不要向专用 JTC 另发目标。MIT 重力控制器使用 `gravity_id/source_time`。POS_VEL 仅允许 `PosVelGravityIdentificationController` 读取 `gravity_id/pos_vel_source_time` 与 `gravity_id/pos_vel_velocity_limit`，不认领命令接口。两者按源时间关联同一帧的角度、速度和实测力矩。STM32 消息和固件无需更改。

自动重力的两个预设均须核对 `gravity_table_version=2`。硬件插件逐周期检查六轴实测与参考的桌面净空。触发后 `gravity_table_hold=true` 和 `hold_for_switch=true` 阻止后续运动。此时先核验停止、可靠支撑后失能，不走回零退出。详见[净空模型及适用范围](./gravity-identification#桌面净空)。

见[模式切换](./trajectory-session)、[自动重力辨识](./gravity-identification)和[摩擦往返与参数应用](./identification-compensation)。

## Gazebo 路径

1. Ubuntu：`start_gazebo.sh`（`ROS_DOMAIN_ID=1`，ign gazebo 6 + controller_manager）
2. 可选 Jetson：`start_jetson.sh --mode=gazebo` + domain bridge + relay
3. 或纯规划：`ros2 launch rebotarm_moveit_config gazebo_demo.launch.py`

控制器（`rebotarm_gazebo/config/ros2_controllers.yaml`）：`arm_controller`、`gripper_controller`、`joint_state_broadcaster`。

约定：用 `ign gazebo`（非 `gz sim`）；模型 spawn 用 `ign service`；`prepare_urdf.py` 处理 `package://`。

## CAN 路径（`rebotarm_hw_driver`）

- **不是** ros2_control 插件：节点直接连 `RobotArm` / `Gripper`（`reBotArm_control_py`）
- 订阅 `/joint_commands`，发布 `joint_states`
- 控制环内：RETURN → HOLD → TRACK / IDLE；Pinocchio 风格重力（joint4 有缩放）；夹爪 m↔电机 rad
- 总线：`can0` @ 1 Mbps（`start_jetson.sh --mode=real` 会尝试拉起）

适合沿用现有 CAN 从臂、暂不接入 `MicroRosSystem` 的部署。

## micro-ROS 路径（推荐统一 ros2_control）

```
命令源（MoveIt / teleop / trajectory / 标定）
        │
        ▼
controller_manager @ 100 Hz (default)
  position → arm_teleop_controller | arm_trajectory_controller
  effort   → gravity_compensation_controller | joint4_calibration_controller
        │
        ▼
MicroRosSystem.read/write
  合成 MIT：position + velocity（仅轨迹接口持有且 TRACK）+ kp/kd(模式) + effort
        │  JointCommand / JointState / HardwareStatus
        ▼
micro-ros-agent (serial, 常由 systemd 托管)
        ▼
STM32H723 固件（rebotarm-executor）
```

### 控制器矩阵（`arm_controllers.yaml`）

| 控制器 | 类型 | 接口 | 默认 |
|--------|------|------|------|
| `joint_state_broadcaster` | JointStateBroadcaster | state pos/vel/eff | 激活（正常控制） |
| `arm_teleop_controller` | JointGroupPositionController | cmd position · j1–6 | 默认激活 |
| `arm_trajectory_controller` | JointTrajectoryController | cmd position + velocity · 允许 partial goal | 默认可 inactive |
| `gripper_teleop_controller` | JointGroupPositionController | 夹爪 position | `enable_gripper:=true` 且 teleop 时激活 |
| `gripper_trajectory_controller` | JointTrajectoryController | 夹爪 position + velocity | `enable_gripper:=true` 且 trajectory 时激活；与夹爪 teleop 互斥 |
| `gravity_compensation_controller` | 自定义 | **仅** effort | 可选 |
| `joint4_calibration_controller` | 自定义 | effort + 多 Trigger 服务 | 标定模式；与重力互斥 |
| `vla_position_controller` | 自定义 | **仅** position · j1–6 | VLA scheme B；与 teleop/trajectory 互斥；可与重力并行 |

### 轨迹启动顺序

受管 POS_VEL 和 MIT 在硬件 inactive 时预加载控制器，再核对 Manager 和写循环、激活硬件。等待 STM32 确认实测位置保持帧期间，控制器保持 inactive。确认后一次严格切换，MIT 同时激活重力补偿。详细步骤见[模式切换状态机](./trajectory-session)、[启动调度](./trajectory-scheduling)和[只读检查](./trajectory-session#受管轨迹的只读检查)。若日志出现 `POS_VEL startup stopped`，请查看此前的[驱动拒绝原因与租约记录](./motor-control-v2#pos-vel-启动与日志)。控制器缺失可能是启动被阻止的结果。受管 MIT 和 POS_VEL 的硬件激活结果不明时，启动脚本都不会自动重试激活。

用户确认回零后，MIT 由硬件插件生成 RETURN 指令，[POS_VEL 使用六轴 JTC](./trajectory-home)。确认关闭后先[停用和卸载受管控制器](./trajectory-shutdown)，再退出 Manager。

### JTC 终点容差

真机 `arm_trajectory_controller` 按每个关节的绝对误差核验到位。启动时，`stm32h723_arm.launch.py` 先加载 `arm_controllers.yaml`，仅在显式选择 MIT 轨迹时追加 `arm_trajectory_mit.yaml`。两套固定轨迹入口也使用这条加载路径。

| 驱动 | joint1–joint6 位置误差 | 终点速度误差 | 允许的额外到位时间 |
| --- | ---: | ---: | ---: |
| MIT | 0.1 rad | 0.1 rad/s | 2 s |
| POS_VEL 或 legacy | 0.05 rad | 0.1 rad/s | 2 s |

夹爪的终点容差仍为 0.001 m 和 0.001 m/s。以上参数不改变路径限制、硬件回零、MoveIt 起点检查或桌面端的停稳条件。即使各关节都通过 JTC 判据，末端仍可能超差。

变更需在安全退出原控制会话后重新启动相应模式才生效。可用 `ros2 param get /arm_trajectory_controller constraints.joint3.goal` 只读核对运行值。

### Robot View 的 TCP 复核

执行前，Bridge 仍通过正向运动学核对计划终点。TCP 位置误差须 ≤ 5 mm，姿态误差须 ≤ 0.02 rad。点动还须满足计划增量限制。

更新[配套桌面端和 Bridge](https://github.com/phamstered/rebotarm-debug-desk/pull/441)（该版 Bridge 构建号 `5308345610a8`）后，Robot View 的独立手动 TCP 目标和机械臂点动可从停稳后的实测位置继续规划。只有同时满足以下条件，实测位姿和点动增量超差才仅作诊断，不会单独触发 HOLD。

- 请求标记 `tcp_context` 为 `robot_view`，且不带夹爪目标。
- 受理与停稳时均核验为同一受管 MIT 会话。
- MoveIt 执行成功，新鲜反馈显示六轴速度绝对值连续 200 ms 均 ≤ 0.03 rad/s。启动检查使用的 0.05 rad/s 与此不同。

此时终态的 `tcp_arrival.diagnostic_only` 为 `true`。执行完成不代表末端精确到位，请查看 Robot View 左上角的实测偏差。

POS_VEL、旧版客户端或驱动、带夹爪的 TCP 目标及自动抓取仍按原规则核验。JTC 拒绝、MoveIt 执行失败和停稳未确认都不能按成功处理。

### JTC 状态发布目标

真实 `arm_controllers.yaml` 的 `arm_trajectory_controller` 与
`gripper_trajectory_controller` 均将 `state_publish_rate` 设为 **100 Hz**。
旧 micro-ROS `ros2_controllers.yaml` 的 arm/gripper 控制器以及 MoveIt 参考配置
的 arm 控制器同步使用该目标；Gazebo 仍保持独立的 500 Hz 控制环与 200 Hz 状态发布目标。

`controller_manager.update_rate` 默认 **100 Hz**，[受管轨迹](./trajectory-scheduling#受管轨迹控制频率)可在启动前单独选择 200 或 250 Hz。状态发布率只控制
`<controller>/controller_state` 的发送节奏，不会提高控制环频率、STM32 采样率或
`/joint_states` 的发布率，也不改变 `action_monitor_rate`、增益、约束或运动限值。
100 Hz 是配置目标，实际接收率可能因周期量化、调度、实时发布锁竞争及 DDS 传输而降低，
需要分别核对运行参数与带时间戳的实测频率；仅修改文件不会更新已配置的控制器。

提高发布率可以减少异步反馈比较中的等待，但不能保证两条反馈在同一时刻采样。
仍需按时间戳对齐数据，并保留现有一致性算法、误差门限与安全门。
生产重新配置应走受控 Controller 生命周期与既有安全流程，不直接重启维持输出的控制栈。

### 安全与运维要点

- 标准固件直接提供 `/stm32/joint_states`。仅紧凑固件需要先启动[独立转换节点](./motor-control-v2#紧凑反馈与标准关节状态)，确认唯一发布者、七轴反馈和时钟健康后再执行控制器预检。
- 串口只由 **一个** agent 占用；launch 默认 `start_agent:=false`
- deactivate 前：`ros2 service call /microros_stm32h723_hardware/safe_stop std_srvs/srv/Trigger {}`
- 单电机冒烟：固件 mask `0x01` + `single_motor_smoke_test.py`（不要直接上七关节插件）
- 纯重力调参：`--position-controller=none --gravity=true`
- Joint4 标定：`--mode=calibration`；服务 `begin_pose` / `capture_pose` / `release_pose` / `fit` / `reset`
- MIT 增益文件：默认 `arm_mit_gains.yaml`（RETURN/HOLD/TRACK/IDLE）。`--gripper=true` 改用 `arm_gripper_mit_gains.yaml`（夹爪 RETURN kp=0）。纯重力或 Joint4 标定且无位置控制器时用 `gravity_mit_gains.yaml`（各模式 kp=0）
- 硬件不叠加轨迹积分。只在启用 `gravity_compensation_controller` 时计算六轴重力前馈

### MIT 前馈力矩与主动 HOLD

| 电机 | 轴 | 峰值参考 | 默认前馈绝对值上限 |
| --- | --- | ---: | ---: |
| DM4340P | joint1–3 | 27 N·m | 24.3 N·m |
| DM4310 | joint4–6，启用的夹爪电机 | 7 N·m | 6.3 N·m |

90% 只是电机侧前馈上限，不代表持续输出能力。电机还会叠加位置和速度反馈力矩。
保持原有 Kp/Kd 和轨迹到位判据，调试时还需核验负载、温升和驱动保护。

- 控制器对模型力矩乘以 `gravity_scales` 再加 `torque_biases`，再叠加逐轴可选的[摩擦前馈](./identification-compensation)，按关节名称限制输出。控制器读取六轴位置和速度，摩擦默认关闭。开启后按实测速度渐入，单轴摩擦增量限制为 0.3 N·m，适用于使用该控制器的 MIT 模式。插件按协议槽位再次限幅。较小配置或零值继续生效，负数及非有限上限拒绝加载。
- MIT 轨迹、Teleop、VLA、纯重力和拖动示教使用相同的六轴前馈上限。带夹爪和通用 MIT 增益文件的第七槽为电机轴力矩，夹爪开度换算只作用于位置和速度。六轴重力控制器不写夹爪。无夹爪档、纯重力档和示教的第七槽力矩上限为零。
- Joint4 标定独立采用 10/6.3 N·m，保留最大修正 1.5 N·m，拟合前按收紧后的上限判断饱和。重力辨识、单电机测试仍走各自的限制。POS_VEL 不允许 effort。
- 配套固件支持主动 MIT HOLD 逐帧更新力矩。显式 `~/hold`、`~/hold_for_switch` 锁存位置、速度置零，继续使用当轮重力前馈，不自动恢复旧轨迹。同步控制器须每轮写 effort，未更新或切换接口时旧值清零。
- 普通启动阶段的 HOLD 在目标改变或收到非零 effort 时转入 TRACK，保留拖动示教和纯重力的运行方式。JTC 正常到位维持末点 TRACK。显式 HOLD 优先级更高，不会被新 effort 切回 TRACK。
- 升级前核对配套固件。旧版可能拒绝大于 10 N·m 的帧或丢弃 HOLD 前馈。断流、故障及输出关闭时不得依靠旧力矩保持，详见 [异常处理边界](./motor-control-v2#hold-与异常处理的边界)。

包内说明：`src/plugin/microros_stm32h723_bridge/README.md`。

POS_VEL 使用独立 [Motor Control V2](./motor-control-v2) 消息与配置事务。
旧控制器保持 MIT；发现 V2 固件后，启动与写入均要求实际 MIT 读回且 V2 owner/lease 已释放。
运行中门禁失效会锁存 DISABLE，状态恢复不会自动重发旧目标。

## MoveIt 如何接到后端

`rebotarm_moveit_config` 的 `moveit_controllers.yaml` 把规划结果交给 **`arm_trajectory_controller`** 的 `FollowJointTrajectory`。这与 Gazebo / MoveIt demo 里的 **`arm_controller`** 不是同一个名字。

- **demo**：mock hardware（`mock_components/GenericSystem`），其 `ros2_controllers.yaml` 仍定义 `arm_controller`
- **gazebo_demo**：Gazebo 的 `arm_controller` / `gripper_controller`（控制环 500 Hz，状态发布目标 200 Hz）
- **真机 micro-ROS**：`real_move_group.launch.py` 只启动 `move_group`。默认执行 `arm_trajectory_controller/follow_joint_trajectory`；`enable_gripper:=true` 时再加入已激活的 `gripper_trajectory_controller`。它不 spawn、不切换控制器
- 六轴规划上限 **2 rad/s、2 rad/s²**，默认速度/加速度缩放 **1.0**；夹爪 **0.02 m/s、0.04 m/s²**。这是规划上限，不改固件限幅、MIT 增益或重力补偿。起点容差 0.01 rad
- SRDF 组：`arm`（六轴 IK 与 HOME）、`gripper`（关节目标）、`arm_with_gripper`（七关节关节目标，或 `link6` 位姿加夹爪关节）。没有单独的七轴 IK；Humble 按关节集合包含关系复用 `arm` 的 KDL

controller 与 hardware **无显式绑定**，靠关节名 + 接口类型匹配，见 [ros2_control 关联机制](./ros2_control_association)。

## 如何选择

| 目标 | 建议后端 |
|------|----------|
| 仿真轨迹 / 可视化 / MoveIt 联调 | Gazebo（± MoveIt） |
| 快速验证规划配置、无硬件 | MoveIt `demo.launch.py` |
| 统一 ros2_control、重力、标定、与固件协议 | **micro-ROS 桥** |
| 现有 CAN 栈、Python MIT 环 | `rebotarm_hw_driver` |
| 主臂带动从臂 | 任一后端 + `joint_state_relay` 对应 mode |

## 主从遥操（应用层之一）

遥操不是独立「产品模式」，而是：

1. 主臂发布 `joint_states`（可选 `/leader` namespace）
2. `joint_state_relay` 做映射、死区、限速、超时
3. 写入上述某一后端的命令接口

micro-ROS 一键守卫启动：`./scripts/start_arm_teleop.sh`（九段自检：主臂、agent、STM32 mask、controllers、hardware、反馈、relay、命令序列 ack）。可同时 `--gravity=true`、`--gripper=true`，或切换 `--position-controller=trajectory`。

## VLA（scheme B）

外部推理发布 `/vla/joint_chunk`（`VlaJointChunk`）→ `VlaPositionController` 写 position，可选 `gravity_compensation_controller` 写 effort → `MicroRosSystem` 合成 MIT。不要把直接写 `/stm32/joint_commands` 作为主路径。详见 [VLA integration](./vla-integration) 与 [VLA 使用指南](./vla-usage)。



### RETURN 收敛与 supervisor 退出

六轴和带夹爪的 MIT 配置均使用 joint4 RETURN Kp=45、Kd=2。早期在 0.03 rad 回零容差下，joint4 在 Kp=15 和 Kp=30 时分别停在约 −0.0494 和 −0.0349 rad，Kp=45 时约为 −0.0242 rad。当前把回零容差改为 **0.05 rad**，保留原有增益和力矩上限。

`start_arm_teleop.sh` 的退出 trap 只停止本次创建的 relay、leader 与控制器进程组，不再按全局可执行文件名称清理其他实例。启动时仅复用当前 ROS 域的 ControllerManager，不能把隔离域或其他机器人域的实例当作本域服务。safe-stop 检查当前 ROS 域，退出时还核对控制器所属启动组，并要求新鲜 HardwareStatus 的 `mode=DISABLE, fault_code=0` 后才关闭控制器。桌面端已经执行同域安全清理后使用 `--clean=false`；直接命令行 `--clean=true` 的历史启动清理行为仍存在。


历史测试中 joint3 曾停在 −0.03185 rad。提高 Kp 后位置仍停在约 −0.03376 rad，详见 [#41](https://github.com/phamstered/rebotarm-ros2-stack/issues/41)。如实际位置持续偏离目标，应检查机械接触、零位、负载和重力模型。现场支撑后手动解除输出应单独记录，不能算作回零成功。

### safe_stop 之后的模式

`/microros_stm32h723_hardware/safe_stop` 锁存请求，回零由 `MicroRosSystem::write()` 执行。存在需要位置回零的轴时，先用 `return_duration_ms`（默认 3000 ms）插值到零。插值结束后，所有 RETURN Kp 非零的已配置关节必须在同一周期满足 **绝对位置误差 ≤ 0.05 rad** 才会请求 DISABLE。任一参与轴超差就保留 RETURN。带夹爪的遥操作配置中，夹爪 RETURN Kp 为 0，不要求夹爪闭合。若所有 RETURN Kp 均为 0（如 `gravity_mit_gains.yaml`），safe_stop 直接请求 DISABLE。

两套硬件 Xacro 和省略 `zero_tolerance` 时的插件默认值均为 0.05 rad。硬件初始化时读取配置，正在执行的回零沿用原值。此参数只影响 MIT RETURN，JTC 目标容差、关节限位与 POS_VEL 停止逻辑独立。

DISABLE 一旦发出就保持到下一次 hardware `on_activate`：每帧序号递增，位置、速度、kp、kd、effort 为 0。当前实现不会在 DISABLE 后再跳回 RETURN，也没有轨迹积分项。未进容差时 RETURN 保持挂起，`start_arm_teleop.sh` 的退出清理不会在缺少 `mode=DISABLE, fault_code=0` 时拆掉控制器。现场被托住的臂可以另调 `/microros_stm32h723_hardware/disable` 直接释放输出；这不是回零成功。


受管驱动一旦发出本生命周期的 DISABLE，状态查询中的 `ready` 即为 false，包括由 RETURN 正常转入 DISABLE 的情况。控制器仍可短暂显示为 active。重力辨识组要在[关闭证明通过后整组释放](./trajectory-shutdown#重力辨识后回零退出)，才能完成旧会话清理。

## 拖动示教与手动夹爪

`./scripts/start_arm_teleop.sh --mode=teaching --clean=false` 使用专用
`teaching_mit_gains.yaml`：六轴所有模式 Kp=0、Kd=1，重力 effort 控制器 active。
夹爪所有模式 Kp=0、Kd=0、effort limit=0，并在硬件写帧中强制清零夹爪所有命令字段。
夹爪不主动保持开度，可用手拨动；零输出不消除减速机构摩擦，也不保证松手后夹持物体。

该模式不启动夹爪轨迹/遥操控制器，硬件拒绝七轴 position/velocity 与夹爪 effort
命令接口认领。七轴状态接口与标定反馈保留，可保存六轴姿态和实测夹爪开度。
必须先按现有安全流程停止旧栈；拒绝复用已有 ControllerManager。
仅在现场支撑机械臂及物体、操作区域安全时启动。

示教仍使用 MIT 控制链路。V2 固件须提供新鲜的 MIT 模式读回并释放 V2 owner/lease；
POS_VEL、模式切换或 V2 状态失效时不能接管重力控制，已运行生命周期进入 DISABLE 后
不会因恢复 MIT 自动续发旧目标。`stm32h723_arm.launch.py` 支持
`require_motor_control_status:=true`，已知 V2 部署可从启动起强制此门控。

硬件只读 `drag_teaching` 与 `manual_teaching_gripper` 参数共同标识已验证配置。
`teaching_gripper.py check-manual` 只读核验参数、无夹爪命令所有者、重力激活、
新鲜米制反馈和七轴无故障 TRACK。兼容 `check` 同样核验手动配置；旧 `move/cancel`
请求在初始化 ROS 前明确拒绝。配套 Status 移除电动夹爪控件；电动抓放使用 Trajectory。

示教沿用六轴 24.3/6.3 N·m 前馈上限，夹爪为零。零 Kp 下没有位置反馈力矩补足截断的重力。
已观察姿态的 Joint3 模型需求为 −7.718 N·m，保留该前馈需求；此限幅不代表新增额定负载能力。

RETURN 增益全部为零，`safe_stop` 直接进入 DISABLE，**不会主动回零**。
退出或切换前必须托住机械臂与物体，等待 DISABLE 反馈后清理进程。
手动拖动没有规划器避碰，重力模型误差与负载变化可能造成漂移。

验证入口：`test_teaching.py`、硬件 gtest `DragTeaching` 和隔离域
`test/smoke_teaching.py`（模拟 V2 MCU，强制 MIT 状态门控）：检查六轴 >5 N·m 重力链路、夹爪零输出、
模拟手动开度的标定反馈、旧电动请求拒绝、控制器抢占拒绝及退出无 RETURN。
这些不代表真实机械臂拖动手感、机械回驱阻力或负载验证。
