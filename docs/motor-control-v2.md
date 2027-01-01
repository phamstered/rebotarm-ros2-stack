# Motor Control V2 与旧 MIT 栈

本包提供 POS_VEL 手动控制所需的独立 ROS 消息/服务，以及旧 MIT 控制栈的模式准入门禁。
默认旧控制栈继续发布 V1 MIT；JTC 可显式启用本文末尾的双驱动生命周期接口。
重力任务可复用普通七轴 POS_VEL 轨迹并读取实测力矩。摩擦任务、Teleop、VLA 和示教不使用这一位置环。
软件接口和模拟测试不等于现场电机已经支持 POS_VEL；实际支持掩码由固件逐轴验收后报告。

## 紧凑反馈与标准关节状态

默认固件直接发布 `/stm32/joint_states`。只有编译时选择 `MOTOR_COMPACT_FEEDBACK=ON` 的[配套固件](https://github.com/phamstered/rebotarm-executor/pull/67)才使用 `/stm32/joint_states_compact`。固件和控制栈中的 `msg/CompactJointState.msg` 必须同步。板端重建 micro-ROS 静态库，主机重新构建、加载 `microros_stm32h723_bridge`。串口仍由一个 Agent 独占。

切换前确认现场支撑和有效的关闭证明，确保旧控制会话已安全结束。进入与 Agent 同域的 Jetson shell，确认两个输入各一个发布者，输出尚未被占用。启动转换器并保持运行，再启动任何桌面、只读转发或运动控制预检。启动脚本在拉起管理器之前就需要原始反馈。

```bash
ros2 topic info /stm32/joint_states_compact --verbose
ros2 topic info /stm32/motor_control_status --verbose
ros2 run microros_stm32h723_bridge compact_joint_state_bridge
```

在另一终端用 `ros2 topic info /stm32/joint_states --verbose` 确认只有一个发布者。用 `ros2 topic echo /stm32/joint_states --qos-reliability best_effort --once` 核对源时间、名称和原始值。转换器不由常规 launch 自动启动，不调用电机服务或发送控制命令。

| 校验项 | 行为 |
|---|---|
| 来源 | 每 50 ms 检查图。只在紧凑反馈和控制状态各有一个匹配发布者、标准话题未被占用时创建输出。等待既有标准源退出。运行中发现其他标准发布者会撤销输出并锁存，解决冲突后需重启节点。图发现有延迟，须单独隔离来源 |
| 身份 | 只依据 500 ms 内本机收到的 `MotorControlStatus.protocol_version=4`、非零且匹配的 boot_id 和 control_epoch 转换。状态重新匹配前不发数据。启动身份切换后拒绝上一启动身份，控制代次不可回退 |
| 序号 | 格式 1，反馈 sequence 非零，按 uint32 半区顺序接受新值和回绕。配置和时钟代次变化不清除同一启动内的序号历史。重复、倒序和半区歧义不转发 |
| 关节 | 有效掩码须为 0x7F，每轴 age_ms 不超过 100，三组数据均有限。年龄从板端中断接收算至快照，不含传输。缺一轴整帧拒收，包括仅控制六轴时。零点维护和恢复采样期间允许出现空档 |
| 时间 | 同一时钟代次的非零时间戳不可回退。新代次允许重新定时。保留零时间戳表示未同步，不能当作有效时间使用。主机时钟门禁和独立诊断继续生效 |

以 best effort、volatile、深度 1 恢复 `sensor_msgs/msg/JointState`。frame_id 为 `base_link`，顺序为 joint1 至 joint6、`gripper_finger_left_joint`，float32 电机位置、速度和估算力矩扩展成 float64，单位 rad、rad/s、Nm。第七轴仍是原始电机角，不提前标定。JointState Broadcaster 的 `/joint_states` 保持独立。

`last_command_sequence` 只说明固件接纳进度。停机、模式、驱动和故障凭证继续来自原始 HardwareStatus 和 MotorControlStatus。转换器无法替代任何发布前终检。回退时先按原流程确认安全关停，再停止转换器、恢复标准镜像，复核唯一发布者、源时间、状态及当前身份。

另一个固件选项 `MOTOR_TRACK_SMOOTHING` 默认关闭，可单独试验。每次重置后首个有效 TRACK 位置直通，同一控制流改变目标时先走上次提交位置与新目标的中点，位置不再变化时下一拍完成。连续变化会有附加滞后。线上的 HOLD、RETURN、DISABLE 不平滑，启停、换租约和超时清历史。受管 POS_VEL 以 TRACK 保持起点及终点时仍遵循该算法，速度上限始终是正值上限。回归测试见[轨迹与反馈对照](./trajectory-scheduling#紧凑反馈对照)。

## 冻结的 V1 与独立 V2

`JointCommand.msg` 和 `HardwareStatus.msg` 布局不变。V1 的 `mode=0/1/2/3` 仍表示
HOLD/TRACK/RETURN/DISABLE。驱动模式不追加到 V1。

| 接口 | 默认名称 | 内容 |
| --- | --- | --- |
| V1 `JointCommand` | `/stm32/joint_commands` | MIT；`mode=3` 为所有驱动模式的全局停止入口 |
| V2 `JointCommandV2` | `/stm32/joint_commands_v2` | 仅 POS_VEL；HOLD/TRACK，7 轴位置和逐轴正值速度上限 |
| `MotorControlStatus` | `/stm32/motor_control_status` | 运行身份、实际模式读回、选中/使能/验证/支持掩码、事务、拒绝原因和故障 |
| `MotorControl` 服务 | `/stm32/motor_control` | CONFIGURE / ACQUIRE / RELEASE / CANCEL |
| `ReadMotorParameters` 服务 | `/stm32/read_motor_parameters` | 失能时按固定清单读取七轴驱动参数 |

自定义 V1 `command_topic` 时，V2 命令名为 `command_topic + "_v2"`，状态和服务名取
其父命名空间加 `/motor_control_status`、`/motor_control`、`/read_motor_parameters`。例如模拟器默认使用
`/posvel_test/joint_commands`，不会连接生产 `/stm32` 端点。

V2 用 `boot_id + control_epoch + source_id + lease_id` 约束周期帧；每帧有共享的
`sequence`、固定 `active_joint_mask`、`control_mode=2`、`float32[7] position/velocity_limit`。
未选轴参数必须为零且保持失能。速度上限必须为正且在固件已核验上限内；不复用 MIT
有符号速度、不带 Kp/Kd/Effort，也不支持 RETURN。所有浮点数必须在转为 float32 后仍有限。
HOLD 帧的全部 `position[]` 必须为零，固件锁存新鲜实测位置并对实测位置检查限位；
不把零字段当成回零目标，也不要求该轴行程包含零。HOLD 的速度上限仍须为正且有效。

服务 action 是 1=CONFIGURE、2=ACQUIRE、3=RELEASE、4=CANCEL。请求包含 operation ID、
boot/config 身份、source、mask、驱动模式、lease 和最后一帧 DISABLE sequence。
CONFIGURE 的 `accepted=true` 只是接受事务；必须等待状态中的相同 operation ID 达到
OP_SUCCESS，且各所选轴 `verified_joint_mask/control_modes` 读回一致。输出关闭证据必须来自
实际 DISABLE 后的新鲜反馈：`disabled_verified=true` 表示全 7 轴的实际 DISABLED 反馈均新鲜，
且接收时间晚于本次 CAN stop 发出；`enabled_joint_mask=0` 本身不构成证据。
启动默认 `last_command_sequence=0` 不算证据；序列自然回绕到 0 则合法。

错误码 0–13 分别为 NONE、INVALID、STALE_IDENTITY、NOT_DISABLED、BUSY、UNSUPPORTED、
MODE、LEASE、SEQUENCE、NONFINITE、LIMITS、FAULT、READBACK、TIMEOUT。拒绝诊断
`rejected_sequence/reject_code` 与锁存 `fault_code` 分开，不把丢包或错模式当作已成功执行。
DISABLE 撤销 lease，故障 11 下仍可请求关闭输出，但不能清除锁存故障。500 ms watchdog
不能解释为一定关闭输出；停止结果仍以反馈为准。
[配套固件 #57](https://github.com/phamstered/rebotarm-executor/pull/57) 将 ACQUIRE 后的首帧窗口从 500 ms 调整为 2000 ms，仅适用于尚未接收合法 V2 帧且七轴持续有新鲜关闭证明的阶段。证明失效或窗口到期即撤销空闲租约，重复 ACQUIRE 不能延长原期限。旧版仍可能是 500 ms，单看协议 v4 无法区分。
第一帧受理后仍使用 100 ms 指令超时（HOLD 也需要持续刷新）。空闲 lease 到期不会使能输出。

## 七轴驱动参数快照

`microros_stm32h723_bridge/srv/ReadMotorParameters` 使用默认可靠服务 QoS。普通固件提供服务，Jetson Bridge 负责异步轮询。ROS 2 控制插件没有新增周期任务。单轴台架、旧固件或未提供该服务的模拟器不会产生七轴快照。原有 V1、V2 消息、模式切换和租约协议保持不变。

1. 读取新鲜的 `MotorControlStatus`，确认 `mode=3`、无使能轴、无租约、无故障且未切换模式。驱动实物须有可靠支撑。服务不会代发 DISABLE，固件另行核验七轴真实、停机后且不超过 100 ms 的失能反馈。上电后的首次读取不产生 V1 停机证明。
2. 第一次请求使用新生成的非零 `uint64 snapshot_id`，并填入 `boot_id`、`control_epoch` 和 `command_sequence`（来自 `last_command_sequence`）。`page=0` 启动一次固定扫描。请求不接受 RID、关节掩码、控制命令或待写数值。
3. 保留身份字段，轮询 `page=1`。`PENDING` 表示尚在采集。`READY` 后按页读到 `page=7`，页号对应 joint1 到 joint7。每页检查响应回显、`duration_ms` 和完整 RID 顺序。采集期间客户端轮询间隔须小于 1.2 秒，整轮上限 6 秒，完成页最多保留 8 秒。页读取不会重发 CAN。`BUSY`、`NOT_DISABLED`、`STALE`、`INVALID`、`ABORTED` 都终止当前请求，禁止拼接不同快照。
4. 每页 24 项，`register_ids`、`results`、`raw_values` 按相同下标排列。结果为 `OK=1`、`TIMEOUT=2`、`TX_ERROR=3`、`NONFINITE=4`。只有 OK 可作数值使用，真实零值有效。超时和发送失败的占位字为零，非有限值保留原始位。

| RID（按返回顺序） | 参数 | 原始字解释 |
| --- | --- | --- |
| 4, 5, 6 | ACC, DEC, MAX_SPD | float32 |
| 7, 8, 9 | MST_ID, ESC_ID, TIMEOUT | uint32 |
| 11, 12 | Damp, Inertia | float32 |
| 13, 14 | hw_ver, sw_ver | uint32 |
| 20, 21, 22, 23, 24 | Gr, PMAX, VMAX, TMAX, I_BW | float32 |
| 25, 26, 27, 28 | KP_ASR, KI_ASR, KP_APR, KI_APR | float32 |
| 31, 32, 33, 34 | Deta, V_BW, IQ_c1, VL_c1 | float32 |
| 36 | sub_ver | uint32 |

保留 CAN 小端原始字，float32 按位重解释。不同固件对 ACC、DEC 的单位和 Deta 的支持可能不同，不按输出轴单位推算。每项在不同时间读回，不能用作同一时刻的运动反馈。

按[构建说明](./build-run.md)重新构建并加载该包后再编译上位机 Bridge。`ros2 interface show microros_stm32h723_bridge/srv/ReadMotorParameters` 可检查本机接口。`ros2 service type /stm32/read_motor_parameters` 用于核对服务发现。`test_motor_parameters` 用实际 Humble 序列化检查大小、身份和位模式，配套 Bridge 使用隔离命名空间和模拟服务验证七轴汇总。

## MIT 生命周期准入

`MicroRosSystem` 在 hardware 激活、控制器认领接口和每次写入前检查：

- 已发现 V2 状态发布者或收到过 V2 状态后，本实例永久要求新鲜的 V2 状态，不因发布者消失而回退。
- 状态必须有协议 2/3/4、非零 boot ID、递增的源时间、未回退的配置代次；所有必需轴均已验证为 MIT。
- 已退休 boot 的迟到反馈不能重新打开门禁。单个 hardware 实例最多记忆 16 次启动变更，
  超出后保持门禁关闭，须重新构建该实例；不会为释放有界历史而重新接受旧 boot。
- 不允许切换中、未完成配置、故障、配置错误、V2 source 归属或 lease 尚未释放。
- 写入过程中准入失效或 MCU 重启会锁存“运动禁止”，停止发布命令；不会自动发送全局 DISABLE，
  也不会在未知驱动模式/控制权下强行发送 MIT HOLD。状态恢复不恢复旧目标，已申请的 RETURN 也不能绕过禁止。
- JointState 过期、非有限位置/力矩、位置或速度无法编码为有限 float32 同样锁存禁止，并保留原有 ROS 错误返回。
  不再因下一次输入恢复而自动继续轨迹；接口新认领和直接再次 activate 都被拒绝。
- 显式 `disable` 及正常情况下显式请求的 `safe_stop`（RETURN → DISABLE）保留原语义。
  在 write 循环仍运行时，显式 DISABLE 可越过运动禁止和非法参数，发送清零字段与新 sequence；
  如 ROS 错误使 ControllerManager 停止调用 write，服务受理不能证明帧已发出，应使用既有外部显式 DISABLE 入口。
  MCU 重启后的显式停止依据新 boot 重建 sequence。确认停止、成功 deactivate，再开始新生命周期才清除禁止。

### HOLD 与异常处理的边界

本插件停止续帧后，配套 executor 的指令看门狗负责转入本地 HOLD；日志只报告“已停止发布，保持/保护待反馈核验”，
不伪造已经停稳、输出关闭或任务完成。模式已由其他合法来源持有时，本插件不发送竞争指令覆盖其控制。
不能把这项改动理解成对所有固件版本、所有故障和所有上层应用都保证不 DISABLE：

- 必须使用已经验证断流 HOLD 行为的配套固件。MCU 重启后不会自动重新使能；旧固件行为以实际实现为准。
- 主动 MIT HOLD 使用保持增益，锁存位置，速度置零。配套固件在合法帧年龄 ≤100 ms 且无故障时透传当帧 effort，超过该窗口或故障时清零。断流看门狗 HOLD 不复用上次前馈。Kp 为零的拖动示教不能保证位置锁定。
- MIT 两种消息的前馈边界为 float32 表示的 ±24.3 N·m（joint1–3）和 ±6.3 N·m（joint4–7），含边界。固件拒绝超限整帧，不刷新有效命令时间。未选中轴以及 DISABLE 的所有控制字段保持零值。使用前须核对配套固件版本。
- 过流、过温、CAN/电机反馈失效等底层故障仍执行固件/驱动器保护，不强制维持力矩。
- 此修改仅作用于 MicroRosSystem 的自动异常路径；桌面/Bridge 的取消、启动脚本的退出及用户显式停止有独立策略。
  验收整条轨迹链路时还需检查这些来源，不能用本插件隔离测试替代端到端或承载真机验证。

旧固件没有 V2 状态时，默认保留原 MIT 行为和已有反馈/关节 mask 安全门。这是有意的兼容策略，
不是“没有状态就证明实际 MIT”；新固件仍需在 MCU 上独立拒绝错模式 V1。
已升级部署可设置 hardware 参数 `require_motor_control_status=true`，从启动时就禁止旧固件回退。
两份 Xacro 及 `stm32h723_arm.launch.py` / `stm32h723_bridge.launch.py` 均提供同名参数；
自定义硬件描述还可设置：

| hardware 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `require_motor_control_status` | `false` | 是否即使从未见过 V2，也要求其读回状态 |
| `motor_control_status_topic` | command topic 父命名空间下的状态名 | 隔离命名空间或自定义状态端点 |
| `motor_control_status_timeout_ms` | `1000` | 状态接收有效期，允许 1–1000 ms；重复源时间不会刷新有效期 |

恢复旧控制栈之前，先完成全局 DISABLE，再确认所需轴回到 MIT、无切换、owner 和 lease 为零。
旧的 safe-stop/deactivate 仍要求 `HardwareStatus` 无故障 DISABLE；本次没有把故障清理等同于停机确认。

## 无硬件验证

`motor_control_sim.py` 是纯标准库、外部注入时间的状态模型；`mock_motor_control_v2.py`
把它接到真实 ROS 类型与服务。模拟器的速度/位置限值和 joint1–6 支持掩码只是测试数据，
不用于真实设备能力认证；没有 CAN、串口或真实电机输出。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select microros_stm32h723_bridge
source install/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=219 ros2 run microros_stm32h723_bridge mock_motor_control_v2.py
```

自动测试覆盖异步配置与读回失败、重复 operation、身份/lease/sequence 竞争、未选轴、
float32 溢出、速度与位置约束、HOLD、watchdog、故障锁存和停止后迟到帧。
`colcon test` 另外在隔离 ROS 域 219 验证服务生成、序列化、V1 抢占拒绝及 V1 全局停止；
纯 C++ 门禁测试覆盖旧固件回退、状态过期/重放、配置回退、实际驱动和 lease。
硬件生命周期 gtest 验证模式丢失后 DISABLE 锁存、无效目标不阻断停止和重启 sequence 重建。

```bash
colcon test --packages-select microros_stm32h723_bridge --event-handlers console_direct+
colcon test-result --verbose
```

寄存器能否在失能时写入、POS_VEL HOLD 的速度/方向/单位、真实 watchdog 和输出关闭效果，
仍需 executor 按实际电机型号验收。没有这些证据时固件应保持该轴 POS_VEL 能力关闭。


## 协议版本 3 的故障恢复兼容

配套 executor 固件用 `MotorControlStatus.protocol_version=3` 声明显式清驱动故障能力；ROS 消息和服务的序列化字段布局不变。MicroRosSystem 同时接受版本 2 和 3，未知版本仍拒绝。版本 3 不放宽新鲜度、boot/epoch、MIT 模式、owner/lease、故障和失能反馈门禁。

清故障由 Rebotarm Debug Desk 的 Motor 页面通过 Bridge 发起现有 MotorControl 服务 `action=5`，不是由 ros2_control 自动执行。恢复中有 switching/owner 或故障时，硬件插件仍禁止运动；成功后也不会自动恢复此前已锁存停止的生命周期。用户需先在 Motor 恢复整组 MIT、确认无故障并释放控制权，再明确重新激活 Controller。

升级时先更新本 ROS 硬件插件及桌面/Bridge，再烧录协议版本 3 固件。旧插件会拒绝版本 3 状态。固件 clear-error 事务及现场确认要求见配套 executor 与 debug-desk 文档；此兼容改动不改变限位、速度、增益或任何电机参数。

## MIT 单轴与部分轴控制（协议 v4）

新增 `microros_stm32h723_bridge/msg/JointCommandMasked`，发布到 `/stm32/joint_commands_masked`。字段与旧 MIT `JointCommand` 相同，另有 `uint32 active_joint_mask`，bit 0–6 对应 joint1–joint7。非 DISABLE 帧的掩码必须非零且为固件可用轴的子集；未选中轴的 position/velocity/kp/kd/effort 全部为零。零目标位置仍可使能选中轴。

配套协议 v4 固件仅向选中轴发送使能与控制帧，通信超时 HOLD 保留原掩码。改变掩码或从旧 MIT Topic 接管，须先完成显式 DISABLE 并读回确认；不支持运行中扩展使能范围。全局 DISABLE 与故障保护保持有效。`MotorControlStatus` 的线格式不变，版本为 4；MIT 运行/HOLD 时 selected_joint_mask 报告已接收掩码，不代表 POS_VEL 租约。

旧 `JointCommand` 与 `/stm32/joint_commands` 保持原有整组语义，供现有 ros2_control Controller 使用，不能用清零未选中通道来替代关节掩码。桌面 Bridge 对旧固件拒绝部分轴 MIT，不会回退到整组使能。部署必须同时更新消息包、Bridge 与 MCU 固件。

## JTC 双驱动底层接口

`MicroRosSystem` 的 `trajectory_drive_mode` 支持 `legacy`（默认）、`MIT`、`POS_VEL`。
`stm32h723_arm.launch.py` 将其传给 Xacro；选择后两者时，要求 `position_controller=trajectory`。
POS_VEL 拒绝同时启动重力 effort / Joint4 标定，也拒绝运行中新增 effort 接口占用；
MIT 可以使用独立重力控制器。此接口是显式生命周期切换，不是带输出热切换。

显式管理模式激活前要求协议 v4、全局输出已关闭的新鲜证明、无故障、无活动租约。
插件不会为了激活而自动发送 DISABLE。它以新 source 身份对自身导出的关节掩码执行
CONFIGURE，核对 boot、递增 epoch、operation、关节模式读回和停机 sequence；随后
POS_VEL 执行 ACQUIRE，MIT 执行 RELEASE。服务受理不等于完成，必须收到匹配的最终状态。
MIT 的固件准入仍要求全七轴已验证 MIT；实例掩码之外的轴若不满足，拒绝激活而不修改这些轴。
事务默认超时 10 秒，可用 `drive_activation_timeout_ms` 在 100–30000 ms 内配置。
配置中显式调用 `~/disable` 会发出清零 DISABLE 帧并取消激活；超时/错误不自动使能或重放旧目标。

激活时从新鲜实测位置初始化目标并清零旧速度/effort。MIT 使用掩码消息；POS_VEL 使用绑定
boot/epoch/source/lease 的 V2 TRACK 消息持续更新位置，到位后继续发送最终目标。
`pos_vel_velocity_limit` 是电机侧正速度上限（默认 0.2 rad/s），不等于轨迹的带符号速度；
负向夹爪标定对位置使用带符号比例，对速度上限使用比例绝对值。目标必须同时通过机器人限位与
固件读回范围；轨迹速度超过上限、非零 effort、非有限值或准入失效时锁存禁止发布。
规划与轨迹入口需使用相同速度约束，不能依赖运行中拒绝来替代轨迹验证。

有效会话中，`~/hold` 与 `~/hold_for_switch` 都会请求持续保持。准入丢失时，前者锁存禁止发布，后者拒绝切换请求。
两者都不能恢复旧轨迹或代替实际 HOLD 反馈。明确请求的 DISABLE 仍可执行。JTC 正常到位保持最终目标，无须中断会话。

硬件节点以只读 ROS 参数暴露 `trajectory_drive_mode`、`pos_vel_velocity_limit`、
`configured_joint_mask`，它们描述配置，不替代固件实时读回。完整桌面切换流程和现场验证
仍需与配套上位机版本联调，不能仅凭底层测试通过认定已安装或可现场使用。

### MIT 启动与日志

受管 MIT 与 POS_VEL 共用[未激活预加载流程](./trajectory-scheduling)。MIT 完成 CONFIGURE 和 RELEASE 后，插件发送带掩码的保持目标。驱动无所有者、无租约且通过准入检查，固件回报所选关节均已使能，HOLD 或 TRACK 序列号在本次发送区间内，才允许严格切换。MIT 预设将重力补偿与所需 JTC 同批激活。

受管 MIT 没有 POS_VEL 的固件租约。硬件插件从进入 active 时开始计时，3 秒内未收到有效回执时，即使输出关闭反馈仍然新鲜，也会锁存禁止继续发布。写循环和反馈回调都会核验该期限。故障日志包含 `first MIT hold not acknowledged within 3000 ms`。后续回执不能恢复命令。此时须确认真实输出状态，仍可显式请求 DISABLE。

先查硬件插件首次记录的 `Motion inhibited: drive=MIT`。例如
`fault_code=8 reason=CAN_TX stage=MotorControlStatus` 表示固件报告 CAN 发送失败，
插件收到该状态后停止发布运动指令。后续若出现 `fault_code=11 reason=COMMAND_LOSS_LATCHED`，
可能是停发后触发的指令丢失锁存。仅凭这两个码无法确定故障关节或 CAN 发送失败的具体原因。
`error_code` 是操作错误码，不能按同一数值的 `fault_code` 解读。

日志使用准入判断时的同一份状态。有效反馈包含固件已受理序号、启动身份、配置代次、
所有者、租约以及使能和验证掩码。反馈过期时仅报告原因、检查阶段、接收年龄
`age_ms` 和超时门限，不引用旧帧的故障码。无有效时间时 `age_ms=-1`。
只读启动检查 `trajectory_drive_guard.py` 未通过时以单行报告失败阶段和原因，
同一身份下先后观察到不同故障时保留首次故障和最后状态。插件不会自动 DISABLE 或续跑轨迹。

### POS_VEL 启动与日志

受管 POS_VEL launch 先将 `Stm32H723ArmSystem` 保持在 inactive。辅助进程核对本次启动的 Manager PID、节点唯一性、关节掩码和硬件状态，在 12 秒内完成控制器预加载并观测到 inactive 写循环计数递增后才请求一次激活。此时执行原有准入、CONFIGURE、ACQUIRE，避免启动实时线程的耗时占用首帧窗口。生命周期激活服务等待上限为 15 秒，结果不明时不重发。激活后由正常写循环发送实测位置保持帧（V2 TRACK），不单独开发布线程。

激活服务成功后最多等待 3 秒。插件需收到本次身份、驱动模式、使能掩码匹配且序列号落在已发送区间的 TRACK 反馈。反馈可能跨过第一帧。确认后才在同一进程中严格激活关节状态广播器、手臂 JTC 和已配置的夹爪 JTC，并读回控制器集合。等待上限不延长固件租约。失败时不自动重发激活、重取租约或关闭输出，仍需核验实际状态。

| 首条相关日志 | 含义 |
| --- | --- |
| `POS_VEL controllers preloaded` | 所有控制器均为 inactive，尚未申请租约 |
| `POS_VEL RT loop ready` | PID 和未激活写循环已核实 |
| `Drive activation refused` | 参看 drive、stage、elapsed_ms 与 reason，区分预检、配置和租约操作 |
| `Drive POS_VEL verified` | 驱动和租约已读回，保持帧仍待确认 |
| `POS_VEL first hold published` / `acknowledged` | 从 Jetson 发出 ACQUIRE 请求到首次发布、到首次有效反馈的毫秒数，包含传输和调度耗时 |
| `POS_VEL controllers active` | 严格切换成功，已核对控制器和驱动读回 |
| `Motion inhibited` | 看 reason 与 phase。before_first_send 表示尚未发送，awaiting_first_ack 表示已发未确认，running 表示运行中。核对预期和实收租约、epoch、掩码、固件序列号与拒绝码。反馈过期时不引用旧值 |
| `POS_VEL explicit DISABLE received` | 主动关闭后匹配的停机序列已读回，租约按预期撤销。仍需完整关闭证明才能退出 |

模拟器和固件区分两种拒绝原因。首帧到达时若关闭证明已经过期，空闲租约失效，TRACK 返回 LEASE。HOLD 会先检查所选关节的实测反馈，测量过期时优先返回 FAULT。单帧拒绝码与锁存的 fault_code 分开记录。

### 正常切换保持与启动核验

`~/hold_for_switch` 在有效控制会话中锁存当前实测位置，持续发布保持帧并维持租约；
后续 JTC 目标和速度不再推进运动。MIT 使用 HOLD 与保持增益，POS_VEL 使用固定目标
TRACK 与原正速度上限。服务受理不等于已静止，必须核验连续新鲜位置/速度反馈后，
在现场已支撑的前提下显式 DISABLE，再卸载旧控制器、配置并激活新模式。
恢复轨迹控制须建立新生命周期。MIT 下只冻结位置，激活的同步重力控制器仍逐周期更新力矩。
切换过程中应持续接收新鲜反馈，避免长时间断流触发通信故障锁存。

`~/trajectory_drive_status`（`std_srvs/Trigger`）返回 JSON 运行证据：schema_version、
managed、drive_mode、active、ready、motion_inhibited、hold_for_switch、joint_mask、
motor_speed_limit，以及 boot_id/control_epoch/source_id/lease_id。另有 manager_pid（进程号）、inactive_write_cycles（未激活写循环累计次数）、first_pos_vel_ack 与 first_mit_ack（对应驱动在当前生命周期的保持帧已获确认）。boot_id 和 source_id 使用字符串。
受管实例报告 `resident_switch=true`、原始 `launch_drive_mode` 及 `prepared`。驱动切换时以运行时 `drive_mode` 和 `motor_speed_limit` 为准。新增 ROS 本地服务 `~/prepare_trajectory_drive`（`microros_stm32h723_bridge/srv/PrepareTrajectoryDrive`）只在受管硬件上提供，绑定 PID、固件启动号、代次、显式关闭序号、轴组、原驱动、目标驱动与速度上限。它只准备一次硬件激活，详见[状态机](./trajectory-session)。STM32 的消息和 MotorControl 协议不变。
服务 `success=true` 只表示查询完成，`ready` 和固件的相同身份/实际模式仍须同时核验。

执行过辨识的普通受管会话使用 ROS 本地服务 `~/prepare_gravity_release`（`microros_stm32h723_bridge/srv/PrepareGravityRelease`），仅为[跨重启清理](./trajectory-shutdown#重力辨识组的跨重启释放)绑定一次整组释放所需的双路关闭证明。它不提供驱动准备、激活或电机指令能力，不改变 STM32 协议。

首次激活在同一有界超时内等待 JointState、HardwareStatus、MotorControlStatus，
不会因 DDS 订阅匹配先后不同而立即误报；缺失/过期反馈不会取得租约或使能。

`start_arm_teleop.sh --position-controller=trajectory --trajectory-drive=MIT|POS_VEL`
增加 `--pos-vel-speed=0.2`、`--support-confirmed=true`；显式管理模式要求
`--clean=false`，POS_VEL 还要求 `--gravity=false --joint4-calibration=false`。
启动前用只读 `trajectory_drive_guard.py preflight` 核验新鲜全局 DISABLE，
启动后用 `ready` 核验实际帧、递增固件 ACK 与插件会话身份，不能只检查进程存在。
安装后可先执行 `ros2 run microros_stm32h723_bridge trajectory_drive_guard.py --help`
核对入口可执行；该检查不连接 ROS 或发送电机命令。脚本保留执行权限，以支持
`colcon build --symlink-install`；回归测试同时覆盖源码入口与安装后的 `ros2 run` 入口。
插件查询的新鲜度从请求发出时计时，达到 500 ms 的迟到回包不延长旧身份的有效期。
`stationary` 要求受控保持、至少 0.25 秒连续反馈、速度不超过 0.02 rad/s、
位置变化不超过 0.01 rad（电机原始单位）；`disabled` 单独核验明确停机反馈。
受管 JTC 显式 DISABLE 首帧立即发送；未核验时最多每 100 ms 重试一次，每帧使用新序列号，
为固件收集 STOP 后七轴新反馈留出窗口。新鲜关闭输出回执到达后停止重复发送；
缺失、过期或重启前的回执不能完成模式切换。受管运动帧默认按 100 Hz 发送，可在[启动时选择 200 或 250 Hz](./trajectory-scheduling#受管轨迹控制频率)。激活限频、异常 HOLD 和看门狗保持不变。
脚本退出时若不能证实显式 DISABLE，只请求异常 HOLD 并保留进程，不自动回零/卸力。

隔离真实 JTC 测试（无串口/CAN/Agent）使用真实 ControllerManager、JTC action、硬件插件
以及理想化协议 v4 模拟器，依次验证 MIT → POS_VEL → MIT，仅使能 mask=0x41。
验证执行、连续更新、到位保持、切换保持忽略旧轨迹、异常断流 HOLD 与显式 DISABLE。
该测试不证明实际机械负载下的保持能力或制动距离。

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=228 python3 src/plugin/microros_stm32h723_bridge/test/smoke_managed_trajectory.py
```

### Joint1 / joint7 真机验证的正常收尾

`verify_jtc_joint1_joint7.py` 默认只读预检；显式执行时依次验证
MIT → POS_VEL → MIT → POS_VEL，每阶段往返两个目标，仅 mask=65。
每轴跨度 1 rad，须完整落在已安装 URDF 与固件内缩 0.01 rad 的交集中；
指令速度上限 0.2 rad/s，到位判据 0.01 raw rad，反馈速度中止阈值为
0.30 × 1.10 = 0.33 rad/s（严格大于）。测试专用 joint1 track Kp 可通过
参数选择，默认 40；生产增益文件不变。测试前须确认现场支撑、运动空间，
且无其他控制源，初始输出关闭、无故障、七轴驱动已验证为 MIT。

```bash
ros2 run microros_stm32h723_bridge verify_jtc_joint1_joint7.py --output /tmp/jtc-preflight
# 与正式 start_arm_teleop.sh 一致；已有自定义传输配置时保留部署配置。
if [[ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}${FASTDDS_DEFAULT_PROFILES_FILE:-}" ]]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="$(ros2 pkg prefix joint_state_relay)/share/joint_state_relay/config/fastdds_udp.xml"
fi
# 经现场确认后，使用全新的证据目录：
ros2 run microros_stm32h723_bridge verify_jtc_joint1_joint7.py \
  --execute --confirmed-safe --output /tmp/jtc-physical-run
```

成功收尾调用 `hold_for_switch`，固定位置并保持控制帧和续租，核验 3 秒内
故障为 0、使能掩码 65、租约有效、反馈新鲜、位置漂移 ≤0.01 rad、
无 DISABLE 及指令/回执持续推进。验证进程退出后，**测试 ControllerManager
仍有意保留运行**，PID 与状态写入 `holding-controller.json`；应再独立观察
状态和命令流，不能把脚本退出等同于电机关闭。该保持不可直接恢复旧 JTC 轨迹。
需要接管时，先在现场支撑下核验 stationary，显式请求插件 `disable`，通过
`trajectory_drive_guard.py disabled` 确认后再停止记录的进程；不要直接 kill
保持进程，也不要同时启动另一控制源。

只有额外指定 `--inject-command-loss` 才停止指令并验证故障 11 的保护 HOLD，
报告标记 `command_loss_injected`。该项会留下通信故障锁存，需要在可靠支撑后
复位 MCU 才能重新控制。正常成功不再隐式注入断流；真实错误仍走异常中断，
不自动 DISABLE、不假清故障，也不重放旧轨迹。
