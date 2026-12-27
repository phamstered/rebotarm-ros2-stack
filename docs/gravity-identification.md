# 全臂自动重力辨识

使用 **控制模式 → 重力辨识 · MIT** 可在受管会话中完成 12 个姿态的静置采样和拟合。**即使只选择一个拟合轴，六个关节都会运动。** 受管预设保持夹爪，旧版整组 MIT 指令也会作用于夹爪。 内置姿态采用关节空间插值，无 MoveIt 碰撞规划。实机使用前须核对机械臂支撑、整条运动路径、周围净空、急停和结束后的停机安排。

只需复核记录时，可以在 [Debug Desk](https://phamstered.github.io/rebotarm-debug-desk/gravity-identification) 直接分析已有样本。摩擦力的自动往返由 `friction_sweep.hpp` 生成轨迹，使用受管 MIT JointTrajectoryController。两种辨识的结果应用及逐轴限幅见[运行时补偿](./identification-compensation)。

## 1. 选择拟合轴

重力力矩来自 Pinocchio 计算的 URDF 模型。使用默认 `rebotarm_gazebo/urdf/rebotarm.urdf` 和内置姿态时，J1 的轴线平行于重力方向，J6 的模型力矩变化很小。这两轴的比例与偏置无法可靠分离。默认阈值为 0.15 N·m，建议先选择 **J2–J5**，即 `joint_mask=30`。

节点在启动命令流前用实际模型核验所有选中轴。任何一个轴的模型跨度不足都会拒绝整次任务，结果消息列出问题轴。检查模型、安装方向和拟合轴选择，避免降低阈值来强行获得结果。已进入运动流程后，实际姿态仍须通过第二次拟合检查。

## 2. 受管模式的操作顺序

1. 先更新控制栈，再加载该 overlay 编译并重启配套 Bridge。使用原生桌面、默认 `/stm32` 话题和七轴配置。受管模式不启动旧节点。普通 Trajectory、POS_VEL 或只启动 Bridge 都无法接收此任务。
2. 支撑好机械臂和夹爪，允许夹爪释放，确认无人处于行程内且急停可用。选择重力辨识预设，确认后完整重建控制会话。切换期间会失去保持力。等待驱动和[控制器组合](./controllers)核验通过。激活后以当前位置保持，不开始换姿。
3. 在「重力与摩擦力辨识 → 自动重力任务」选择拟合轴、行程、速度和上限。核对实测起点、接近首姿的路径和后续全部姿态，确认支撑和线缆不干涉运动。大行程还要单独确认六轴范围。确认后任一轴起点偏移超过 0.003 rad 须重新预览。
4. 任务启动后，`gravity_identification_controller` 负责模型前馈和采样，逐段调用 `/gravity_id_arm_controller/follow_joint_trajectory`。每段为两个零端速节点，三次插值，时长向上取整到毫秒，指定峰值速度为 0.001–0.15 rad/s。夹爪维持原目标。仅 MicroRosSystem 发布 `/stm32/joint_commands_masked`。
5. 每个姿态要求 JTC 成功返回，六轴实测位置误差不超过 0.03 rad，速度绝对值不超过 0.02 rad/s，静置和采样漂移不超过 0.01 rad。每姿至少 5 个不同源时刻的样本。控制器校验模型力矩、实测姿态、七轴 MIT 身份、反馈和订阅。预检及运动中都保留逐轴限幅。`command_timeout_ms` 在受管任务中限制用于执行的关节反馈年龄，最多 250 ms。
6. 正常完成时保持末姿。取消时只取消本任务的 JTC 目标，待动作终态和新鲜静止反馈确认，不回零、不自行失能。若取消后 2 秒仍无 JTC 终态，控制器请求 `hold_for_switch` 并锁住任务，须核验实际状态。故障、断电或驱动失效时不得假定仍有保持力。紧急情况按现场停机流程处置。
7. 复核拟合值和残差并导出报告。受管模式禁止自动写入或热加载。支撑并退出专用模式后，按[运行时补偿](./identification-compensation)手动应用到普通补偿控制器。

### 受管接口

Action 为 `/gravity_identification_controller/identify`，沿用 `GravityIdentification` 消息。常规行程为 `mode=4`，`pose_set_id` 第一项固定为 `STANDARD_12_V1`。大行程为 `mode=5`，第一项为下文六轴范围预览。第二项都是已确认的 J1–J6 起点，单位为整数微弧度，以逗号连接。只接受 `lock_gripper=true`、`write_yaml=false`、`hot_reload=false` 和空输出路径。任务轴掩码须在 1–63 之间。

Bridge 根据已接受的 ROS 目标 UUID 在 `/gravity_identification_controller/lease` 发送带时戳的 `action_msgs/msg/GoalInfo`。首个租约须在 3 秒内到达，之后超过 1 秒未续约会中止，其他目标、重复或过期的时间戳不能续约。桌面停止续约时 Bridge 也会取消任务。受管控制器不发布 V1 指令，不接受旧模式编号。直接发送单次 Action 不能替代桌面的租约和确认流程。

## 旧版独占模式的接口与启动

以下 `/StartGravityID` 的启动方式、模式编号、短时 HOLD 和 YAML 选项仅适用于旧版独占环境。请勿在受管控制运行期间启动。

服务器类型为 `microros_stm32h723_bridge/action/GravityIdentification`，完整定义见包内 `action/GravityIdentification.action`。启动服务器本身不下发运动。建议在 Jetson 的两个终端分别运行以下命令，两个终端都需要加载相同的 ROS 2 Humble 环境及工作区。

```bash
ros2 launch microros_stm32h723_bridge stm32h723_arm.launch.py state_only:=true
```

```bash
ros2 launch microros_stm32h723_bridge gravity_identification.launch.py
```

使用 Desk 提交前完成现场安全确认。服务器直接发布 `/stm32/joint_commands`，不通过 ros2_control。启动前先确认没有其他控制源持有输出。默认 `require_exclusive_bus=true` 检查旧版、掩码及 V2 话题的发布者，允许本节点自己的 V1 发布者以及 Desk Bridge 为停机保留的发布者。即使控制器为 inactive，MicroRosSystem 仍可能发送 HOLD。默认关闭 `attempt_controller_switch`，显式开启时若切换服务失败则终止启动。

| Goal 字段 | 行为 |
|---|---|
| `joint_mask` | bit 0–5 对应 J1–J6。0 按 63 解释，超出六轴的位被拒绝。默认模型下全选会因 J1、J6 不可观测而在运动前失败。 |
| `mode` / `pose_set_id` | 默认 0 使用常规姿态，拒绝含 `URDF_90` 的请求，其他命名姿态集会记录警告并沿用内置姿态。2 仅用于已确认的大行程。3 使用常规姿态，要求空数组和超过 10 至 28 N·m 的任务上限。1 和未知模式均拒绝。 |
| `settle_time_s` / `capture_window_s` | 两者上限各 60 秒。ROS 调用传 0 时分别使用 1.5 秒和 1 秒。采样窗必须容纳至少 5 帧独立反馈。 |
| `max_effort_nm` / `max_velocity_rad_s` | 任务力矩上限可填至 28 N·m，0 表示使用默认 10 N·m。常规模式速度传 0 取 0.15 rad/s，大行程须显式指定 0.001 至 0.15 rad/s。 |
| `lock_gripper` | true 用启动时原始夹爪反馈位置作为目标，缺少夹爪反馈时拒绝启动。false 时第七轴控制字段全零，V1 仍会使能七轴。 |
| `command_timeout_ms` | 保留的主机侧期望字段，不改变固件超时。数值型时长、速度、力矩均须有限且非负。 |
| `write_yaml` / `output_yaml_path` / `hot_reload` | 可分别选择写文件和请求参数更新。默认输出路径为 Jetson 的 `~/.rebotarm/gravity_id_latest.yaml`。 |

### 两种行程共用的力矩上限

**兼容旧版本。** Desk Bridge 提交常规行程且力矩上限大于 10 N·m 时，使用 `MODE_EXTENDED_EFFORT=3`、空的 `pose_set_id=[]` 和 `10 < max_effort_nm ≤ 28`。模式 3 的姿态、速度和准入检查沿用常规模式。旧节点会拒绝模式 3，避免接受请求后仍按 10 N·m 限幅。直接调用新节点时，模式 0 仍可指定高于 10 的有效值。跨版本使用较高上限时应明确指定模式 3，拒绝后请核对服务端版本。大行程始终使用模式 2。

节点逐轴取任务 `max_effort_nm`、辨识节点参数 `effort_limits`、MIT 编码量程和固件允许前馈 `kMitEffortLimits` 的最小值。超出 28 N·m 的任务在接收时拒绝，已有的较低配置继续生效。下表为默认配置，单位均为 N·m。

| 关节 | 编码量程及参数默认值 | 固件允许前馈 | 任务默认值 10 时的实际上限 | 任务填 28 时的实际上限 |
|---|---|---|---|---|
| J1–J3 | ±28 | ±24.3 | ±10 | ±24.3 |
| J4–J6 | ±10 | ±6.3 | ±6.3 | ±6.3 |

常规与大行程模式均在首帧 HOLD 前，按每轴不超过 0.005 rad 的步长，检查实测起点到首姿和全部相邻姿态间的静态模型力矩，含两端。每段开始前按最新实测位置复核。运动时检查目标模型力矩，静置采样时检查实测姿态对应的力矩。任一轴超限就中止，返回关节、模型值及有效限值。发送时继续逐轴限幅并避免 float32 舍入越界。该限制仅针对辨识重力前馈，不改变固件、PD 力矩或常规补偿控制器的限值。离散模型检查不覆盖动态负载和碰撞。

### 可选的 URDF 中间 90% 大行程

默认仍使用 `pose_centers` 和 `pose_amplitudes`。选择大行程后，先预览六轴范围及路径，单独确认后再提交。每轴从 URDF 上、下限各向内收总跨度的 5%，再与原有软限位取交集。节点用启动时加载到 Pinocchio 的六个有界旋转关节重算该交集，六轴实测起点都须在交集内，含端点。下表单位为 rad。

| 关节 | 原有软限位 | 随仓库模型的有效范围 |
|---|---|---|
| J1 | −1.2 至 1.2 | −1.2 至 1.2 |
| J2 | −1.6 至 −0.15 | −1.6 至 −0.157 |
| J3 | −1.8 至 −0.15 | −1.8 至 −0.157 |
| J4、J5 | −1 至 1 | −1 至 1 |
| J6 | −1.5 至 1.5 | −1.5 至 1.5 |

Action 仍用原字段。大行程要求 `mode=2` 和恰好两项 `pose_set_id=["URDF_90", preview]`。每个端点按 `floor(rad × 1000000 + 0.5)` 转为整数微弧度，按 J1–J6 顺序用逗号连接六组 `下限:上限`，无空格。上表对应的 `preview` 为

```text
-1200000:1200000,-1600000:-157000,-1800000:-157000,-1000000:1000000,-1000000:1000000,-1500000:1500000
```

旧节点会拒绝模式 2。新节点遇到缺少限位、交集为空或范围与预览不符会拒绝大行程。预览只校验有效范围，执行前仍须核实模型、工具和负载。大行程 YAML 额外记录 `pose_set` 与 `range_preview`。

12 个目标使用有效区间的下端、中点或上端。下表每行依次表示 J1–J6，`+` 为上端、`-` 为下端、`0` 为中点。端点按 V1 的 float32 精度向区间内舍入。大行程的第 5、6 姿态改用 J2 下端，避开随仓库模型下超过任务默认值 10 N·m 的肩部姿态。常规模式保持原路径。

```text
 1   + + + + + +
 2   - + + - + -
 3   + - + + - +
 4   - - + - - -
 5   + - - + + -
 6   - - - - + +
 7   + - - + - -
 8   - - - - - +
 9   + 0 + - 0 +
10   - 0 - + 0 -
11   0 + 0 + - 0
12   0 - 0 - + 0
```

大行程在静置和采样时保持该姿态的目标位置，按实测位置拟合。实测位置越出预览范围会中止。

大行程采用三次曲线 `3t² − 2t³`，归一化时间 `t` 从 0 到 1。每段两端速度为零，时长为 `max(1 秒, 1.5 × 六轴最大位移 / 指定峰值速度)`，还需另计每个姿态的静置和采样时间。

## 3. 旧版独占模式的运动与停止核验

1. 节点要求 `/stm32/joint_states`、`/stm32/status`、`/stm32/motor_control_status` 的源时间和接收时间都新鲜。默认有效期 250 ms，源时间最多超前 50 ms。六轴位置、速度和力矩按名称匹配，拒绝缺项、重复轴名和非有限数值。接收重复时间戳不会续期。
2. 硬件须无故障、全七轴为已核验 MIT、无切换或 V2 所有者和租约。两路状态均须为 DISABLE 且匹配同一非零序列，驱动层同时要求 `enabled_joint_mask=0` 和 `disabled_verified=true`。从掩码或 V2 控制切换时，只有 HOLD 不能证明输出已关闭。
3. 节点要求命令订阅者存在、六轴静止。它从已接受的序号继续分配新序列，先发送零速度、零前馈的 HOLD。1 秒内必须收到对应的双路 HOLD 回执和全七轴使能反馈，才能开始 TRACK。首次准入失败不发送命令。
4. 姿态切换按速度上限插值，最终偏差超过 0.03 rad 且延长 2 秒仍未到位时中止。静置与采样使用 TRACK、零目标速度和受限模型前馈。默认六轴速度绝对值都须 ≤0.02 rad/s，相对静置参考位置漂移须 ≤0.01 rad。静置不足会重新计时，采样期间检测到移动会终止任务。
5. 取消或失败时，若命令通道仍有效，节点请求 HOLD。丢失驱动身份、外部 DISABLE、硬件故障等会阻止继续发令，须核查固件实际状态。Action 完成和物理停稳分开核验，Desk 另行等待新反馈确认停稳。

**停机安排很重要。** 正常完成或取消后，节点仅再维持约 200 ms 的 HOLD，随后停止发送。它不会自动 DISABLE。固件约 100 ms 无新命令进入保护 HOLD 并清零前馈，持续约 500 ms 可锁存故障 11。现场须按安全流程支撑机械臂、确认输出状态和后续接管，切勿将一次成功结果当成持续保持的保证。详见[固件接口与保护](https://github.com/phamstered/rebotarm-executor/blob/main/docs/ros2-interface.md)。

## 4. 拟合和输出

### 4.1 反馈

`phase` 依次表示 0 空闲、1 准备、2 已就绪、3 移动、4 静置、5 采样、6 拟合、7 输出、8 中止中、9 完成、10 失败。并非每次都经过所有阶段。`pose_index` 在姿态循环中从 0 计数，`pose_count` 为总数。`active_joint_mask` 表示拟合轴。静置和采样反馈含当前帧实测、模型力矩及两者差值，输出和完成阶段的 `rmse_running` 为拟合后的总 RMSE。以终态 Result 为准。

### 4.2 从样本估计参数

每个姿态至少取 5 个时间戳不同的有效反馈，分别计算模型与实测力矩中位数。逐轴拟合

```text
实测力矩 = gravity_scales × 模型力矩 + torque_biases_nm
```

先以重复中位数估计斜率，再按残差中位数绝对偏差 MAD 剔除异常点。阈值为 `max(0.02 N·m, 3.5 × 1.4826 × MAD)`。保留点数至少为 4 且超过原始姿态数的一半。再次检查模型跨度后对保留点做最小二乘拟合，要求正比例和有限参数。任一选中轴失败均不写入文件或控制器。

Result 返回 `success`、`fault_code`、每轴比例、偏置、`rmse_per_joint`、总体 `rmse_total`、`yaml_path` 和 `message`。误差按保留样本计算，单位 N·m。未选轴在 Result 和 YAML 中使用节点先验，误差填 0。**不能把未选轴的先验当作本次测量结果。**

### 4.3 旧版独占模式的写入与热加载

YAML 的 `joint_mask` 标记有效项，`gravity_scales` 和 `torque_biases_nm` 按 J1–J6 排列。报告文件与控制器启动配置格式不同。控制器偏置参数为 `torque_biases`。

请求热加载时，节点通过 Controller Manager 核对唯一且已配置的重力控制器，再读取关节顺序和现有比例、偏置。只替换选中的轴，用 `set_parameters_atomically` 一次提交两组新参数和 `expected_gravity_params`。后者为原六轴比例后接原六轴偏置，控制器据此拒绝过期更新。节点随后读回两组值以确认。更新参数不会启动控制器或持久化配置。

单独的 `state_only` 环境通常没有可更新的控制器。拟合成功时，热加载未确认会保留 `success=true` 并在消息中给出 `hot_reload deferred` 及原因。请求超时后实际状态未知，应先读回核验。`hot_reload ok` 仅表示参数读回匹配。

## 5. 隔离验证

受管测试使用真实 ros2_control、专用 JTC 和模拟 MCU。只在与真实设备隔离且无其他节点的环境中运行。省略 `--full` 可单独验证保持、无效目标、互斥、取消、租约中断和失能退出。用 `--wide` 验证完整大行程，或用 `--preset friction` 验证摩擦预设。

```bash
ROS_DOMAIN_ID=203 ROS_LOCALHOST_ONLY=1 python3 \
  src/plugin/microros_stm32h723_bridge/test/smoke_gravity_controller.py --full
```

### 旧版独占模式

构建并加载插件与模型包后，在无机械臂连接的隔离环境中运行。脚本使用进程专属命令与反馈话题、模拟驱动和模拟参数服务，覆盖不可观测轴、所有权冲突、未核验 DISABLE、取消、采样时运动、完整 12 姿态以及保留非选中轴。

```bash
ROS_DOMAIN_ID=204 ROS_LOCALHOST_ONLY=1 python3 \
  src/plugin/microros_stm32h723_bridge/test/smoke_gravity_identification.py \
  "$(ros2 pkg prefix microros_stm32h723_bridge)/lib/microros_stm32h723_bridge/gravity_identification_node" \
  "$(ros2 pkg prefix --share rebotarm_gazebo)/urdf/rebotarm.urdf"
```

默认测试还检查模式 3 的上下界和空姿态 ID 要求、预览、速度、越界起点、超过 28 N·m 的请求和首段模型力矩超限时不发命令。命令末尾追加 `--wide` 可在同一模拟环境完成大行程的 12 个姿态，需额外约 6 分钟。

该测试未验证实机的障碍物、实际重力模型精度、驱动响应或急停装置。
