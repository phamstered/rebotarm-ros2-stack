# Trajectory 启动调度

`trajectory_mit.launch.py` 和 `trajectory_pos_vel.launch.py` 共用 `stm32h723_arm.launch.py`。受管模式将创建 DDS 端点、加载共享库和配置控制器的开销前移，避免在固件已开始接收保持帧后再并发启动多个 spawner。默认控制周期、CPU 亲和性、实时优先级、首帧窗口和后续看门狗保持不变。legacy、只读转发和独立重力标定沿用各自的启动流程。

## 启动顺序

1. 本次 launch 启动的 `ros2_control_node` 保持硬件 inactive。`activate_pos_vel.py` 在独立的启动辅助进程内核对 Manager PID、节点唯一性、驱动和关节掩码，要求起始控制器列表为空。
2. 依次调用 `load_controller` 和 `configure_controller`。所有预期控制器必须为 inactive 且未认领命令接口。加载和配置不发送电机指令。
3. 在预加载结束后重新确认硬件 inactive 和写循环计数递增。整个准备阶段限时 12 秒。随后只请求一次硬件激活，服务限时 15 秒。插件核验新鲜反馈、关闭证明、目标限位和驱动身份，按模式执行 CONFIGURE 及 ACQUIRE 或 RELEASE。
4. 正常写循环发布实测位置保持目标。生命周期服务成功后最多再等 3 秒，要求本次反馈通过身份、已使能掩码、模式和发送序列区间检查。POS_VEL 要求有效租约及 TRACK 反馈。MIT 要求无租约、无所有者及 HOLD 或 TRACK 反馈。受管 MIT 的硬件插件从进入 active 起独立计时，3 秒内没有有效首帧回执就锁存禁止发布。后到的回执不能恢复旧命令。该保护不发送自动 DISABLE，仍可显式关闭。具体回执见 [驱动协议](./motor-control-v2#正常切换保持与启动核验)。
5. 一次 `switch_controller` 使用 STRICT，关闭分批激活选项。切换超时设为 3 秒，含服务返回和状态复核共用 5 秒预算。成功后核对预期控制器状态及驱动回执。只有完成这一阶段才能将本次启动视作已确认。

| 预设 | 同批激活 | 保持 inactive |
| --- | --- | --- |
| MIT | joint_state_broadcaster、手臂 JTC、已启用的夹爪 JTC、重力补偿 | 手臂遥操作、joint4 标定、VLA |
| POS_VEL | joint_state_broadcaster、手臂 JTC、已启用的夹爪 JTC | 重力补偿、手臂遥操作、joint4 标定、VLA |

预加载期间若有用户显式请求 DISABLE，尚未绑定固件身份的硬件实例会锁存启动取消并拒绝迟到的激活。此时插件返回未成功，提示未发送 DISABLE，仍须核验固件实际输出。已进入硬件激活或已激活时，沿用原显式关闭流程。收到保持、回零或明确关闭请求后，迟到的控制器切换不能新增接口认领，仍可停用和释放接口。

## Manager 重建与服务发现

相同轴组的受管跨驱动切换可保留 Manager，并复用同一事务内的硬件状态、控制器查询、生命周期和严格切换客户端。冷启动仍会创建 Manager。旧会话必须先完成[停稳、关闭和卸载](./trajectory-session)，新会话保留独立的驱动配置、首帧确认和控制代次。手动读取状态和处理一次只读响应丢失都不会创建新的 Manager。

使用默认或 Fast DDS 中间件的受管预设在没有外部指定 DDS 配置且已安装 `config/fastdds_trajectory.xml` 时，为启动脚本和子进程选择 UDPv4，并把 Fast DDS 参与者通告间隔设为 350 ms。通告更频繁会增加少量发现流量。此配置不改变 STM32 的控制租约、反馈超时或 ROS QoS，不修改 Agent、相机或 Bridge。显式传入的 `FASTRTPS_DEFAULT_PROFILES_FILE` 或 `FASTDDS_DEFAULT_PROFILES_FILE` 保持优先。未安装时沿用原 UDP 配置。

常驻切换日志中的 `node_ms` 包含导入 rclpy、初始化和建节点，`match_ms` 包含导入服务类型、创建客户端、匹配及等待两路首条关闭反馈，`proof_ms` 从开始排空到通过首次双路关闭反馈与原控制器快照核验。超过 100 ms 的排空服务单独记录服务名及耗时。Manager 服务和两路状态发布者独立发现。排空操作的首次节点发现和两路首条反馈共享 4 秒发现期限。在变更前仍须收齐至少三帧递增且新鲜的双路证明，每次变更后的配对检查仍限 2 秒，已接收的反馈中断 500 ms 即失效。以下启动辅助进程的计时单独计算。

启动辅助进程先创建本轮所需的全部服务客户端，节点发现与服务匹配可以同时进行。仅首次发现时允许等待缺失节点，发现重复 Manager、重复硬件节点或同名节点出现在其他命名空间即终止。在原有 12 秒准备期限内按最多 10 ms 的间隔检查就绪，所有服务可用后才读取硬件、进程身份与初始控制器列表。以下字段用于定位新会话耗时。

| 日志字段 | 起止点 |
| --- | --- |
| `graph_ms` | 辅助进程建完客户端到同时发现唯一的 Manager 和硬件节点 |
| `match_ms` | 图就绪到七个服务客户端全部匹配，已匹配时可接近 0 |
| `snapshot_ms` | 匹配完成到核实硬件 inactive、初始列表为空及对应插件的 PID 和模式 |

上述三个数值不含进程创建和 Python 导入。发现超时表示该次请求未提交。服务已匹配仍可能收不到响应，两类超时须分别记录。启动脚本在检查失败时保留服务路径、观察器退出码和最后一次查询的诊断。

固定状态读取仅允许 `list_controllers`、`list_hardware_components`、`list_hardware_interfaces` 和插件的 `trajectory_drive_status`。同时核对服务全名与类型。第一次读取等候响应最多 400 ms，若仍无回复且有剩余时间，移除挂起请求，使用新请求复查一次。

硬件激活前及停用、卸载过程中查询 `list_hardware_components` 时，若等候 50 ms 仍无回复且首读窗口之后还有剩余预算，就在同一节点创建同名同类型的备用客户端。这样 DDS 可在首读期间并行匹配备用响应端点。此时不发送第二个请求。若首读及时完成，直接返回并销毁备用客户端。仅在首读超时且通过复核后才使用备用客户端复查一次，退出时始终销毁。其他读取沿用原客户端。

超时日志中，`discovery_ms` 表示本次查询开始到客户端可用的时间，`first_ms` 表示此后首读耗时。复查的 `response_ms` 为备用或原客户端就绪后到复查完成的耗时，`total_ms` 从本次查询开始计算。两次共享原截止时间，启动时读取回复总预算最多 2 秒，卸载时单项读取含发现共 3 秒。重查时仍须通过本阶段的身份和反馈检查。拒绝、请求异常、上下文关闭和任务过期均不重发。桌面只读观察器的预算见[只读检查](./trajectory-session#受管轨迹的只读检查)。

预加载后若写服务失联，启动助手直接中止，不等待同名服务替代原实例。加载、配置、激活、切换和卸载请求没有自动重试。保持、回零和关闭等服务即便与状态读取同为 `Trigger` 也不能进入只读重查。任一变更结果未知时保留现状，由操作者先核对实际状态。

### 驱动响应与首次发布

MotorControl 请求发送与显式取消互斥。发送后释放锁，直接等待服务响应，最多每 5 ms 检查取消或截止时间。服务受理后仍需核验对应操作的固件反馈。`Drive CONFIGURE` 日志分别记录前置检查、服务发现、请求至响应和响应至状态读回的 `preflight_ms`、`service_wait_ms`、`response_ms`、`readback_ms`。

硬件激活可能阻塞更新循环，恢复时多次补跑。受管激活后前 200 ms 内，非 DISABLE 发布最小间隔为 5 ms，过密更新仍做安全检查，跳过的发布不消耗序号。正常 100 Hz 写循环和显式 DISABLE 不受此限。

## 受管轨迹控制频率

默认 `controller_manager.update_rate=100`。仅受管 MIT 或 POS_VEL 可在启动前为 `scripts/start_arm_teleop.sh` 追加 `--control-rate-hz=200` 或 `--control-rate-hz=250`，对应 launch 参数 `control_rate_hz:=200` 或 `control_rate_hz:=250`。legacy 和关节标定不接受升频。高频配置按节点名覆盖 manager 的 `update_rate`，自定义控制器文件的同目录也须有对应 `arm_rate_200.yaml` 或 `arm_rate_250.yaml`。通过 `ros2 param get /controller_manager update_rate` 核实实际值。保留原有支撑确认、输出关闭证明、驱动准入和停机流程。换频率须先安全关闭旧会话，回退时去掉参数。

仅改变管理器读写周期。STM32 反馈目标仍为 250 Hz，JTC 的 `state_publish_rate` 仍为 100 Hz。激活后 200 ms 内 5 ms 发布下限仍有效，理想的 4 ms 更新在此窗口可能每 8 ms 才发一帧。不能据此调宽看门狗或降低首帧确认要求。

硬件插件每次比较完整关节名序列，变化时重建下标并拒绝重名、缺轴和无效数组。重力控制器在配置时分配工作区，周期内复制一组一致的增益与偏置。受管状态查询先在互斥锁内复制快照，释放后生成 JSON。回归测试只统计预热后相同布局回调和重力模型的 C++ `operator new` 调用，不包含 DDS、Eigen 的 C 分配及生命周期过程。

## 故障定位

按时间查看 `controllers preloaded`、`RT loop ready`、`Drive … verified`、`first hold published`、`first hold acknowledged` 和 `controllers active`。两处 `elapsed_ms` 从辅助进程开始准备时计时，不含 launch 前的桌面操作。第一帧未确认时不会提交控制器切换，已预加载的 JTC 可出现在列表里，状态应为 inactive。切换已提交但回执超时，必须重新读取硬件和控制器的实际状态。辅助进程不重发变更请求，不自动 DISABLE，不恢复旧轨迹。

## 隔离验证

在已构建并加载工作区的 ROS 2 Humble shell 中，选用空闲的本地隔离域。CI 使用以下命令检查四轮交替启动、真实 JTC 对模拟固件的执行、重力补偿、明确停机、卸载后列表清空和首帧丢失。

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=227 python3 src/plugin/microros_stm32h723_bridge/test/smoke_trajectory_profiles.py
```

需要做升频对比时，在无硬件、无外部网络的独立环境中依次运行

```bash
for rate in 100 200 250; do
  ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=227 REBOTARM_SMOKE_RATE_HZ="$rate" REBOTARM_SMOKE_SECONDS=60 \
    python3 src/plugin/microros_stm32h723_bridge/test/smoke_trajectory_profiles.py || break
done
```

测试逐轮读回实际管理器参数。前两轮各执行两个 JTC 目标后测量 60 秒，模拟反馈周期 4 ms。稳态实收频率允许偏差 5%。`MEASURE` 记录接收间隔 P99、最大值及管理器 CPU 占用（一个逻辑核为 100%）。插件反馈回调到 read 和 write 的 P99 统计自本进程启动，含启动阶段。只有实机同工况验证反馈年龄、控制间隔、故障与停机行为后再考虑采用更高频率。

`startup_gap` 为模拟接收端从首帧到控制器确认且至少收到 30 帧期间的最大相邻帧间隔，测试要求低于 100 ms。`max_gap` 单独记录轨迹执行后的稳态间隔。两项都包含模拟接收端调度时间，不能代替真实 STM32 端测量。

### 紧凑反馈对照

先完成[转换器部署核验](./motor-control-v2#紧凑反馈与标准关节状态)。以下命令只在无外部网络、空闲测试域和模拟 MCU 下运行。测试自行启动所需进程，不接入 Agent 或手动运行的转换节点。

```bash
for compact in 0 1; do
  ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=227 REBOTARM_SMOKE_COMPACT="$compact" \
    REBOTARM_SMOKE_RATE_HZ=250 REBOTARM_SMOKE_SECONDS=60 \
    python3 src/plugin/microros_stm32h723_bridge/test/smoke_trajectory_profiles.py || break
done
```

设为 0 时模拟 MCU 直接发布标准 JointState。设为 1 时使用紧凑消息并启动安装目录中的 C++ 转换器。两组反馈目标均为 250 Hz，控制状态发布最小间隔均为 50 ms，`converter_cpu` 仅统计转换进程。省略变量则沿用原始快速模拟状态。CI 另在隔离域 215 执行紧凑反馈与 250 Hz 受管控制的短测，长测由上面的命令运行。比较时同时记录 CPU、空档、身份切换和失效行为。容器内的比对不测量 USB、XRCE 或真实电机响应。

### 区分发布间隔和接收间隔

`trajectory_drive_status` 为每次受管激活记录最近一次成功发布的 `last_publish_seq`、本次会话最大发布间隔 `max_publish_gap_us` 及该间隔结束时的 `gap_end_seq`。不足两帧时间隔和对应序号为 0。使用单调时钟，在 MIT masked 或 POS_VEL 发布调用返回后计时，不统计显式 DISABLE。写循环不打印逐帧日志。驱动准入丢失的首条错误还打印距最近发布的 `since_publish_us`，尚未发出首帧时为 −1。

对比错误中的固件序号和接收日志时，需要核对 boot、epoch 及序号区间。插件调用返回只能证明执行到发布端，无法证明 DDS、Agent、串口或 CAN 已送达。若同时出现模拟端定时器停顿，应单独定位接收线程调度。统计数据不参与运动许可判定，不改变看门狗。

## 隔离复测

在已构建且已加载环境的 Humble 工作区，先确认本机测试域空闲，使用模拟 STM32 和项目的实际 launch 文件验证两种预设。

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=227 python3 src/plugin/microros_stm32h723_bridge/test/smoke_trajectory_profiles.py
```

每轮 `READY` 包含新 Manager 的 PID、三个发现与读取阶段的耗时和 `launch_to_active_ms`。最后一项从调用 `ros2 launch` 前计至测试端同时观测到预期活动控制器集合和启动助手的成功日志。该数字包含启动开销，不含旧会话卸载。测试同时检查保持、显式关闭、控制器卸载和旧服务消失。

另一次 Jetson 双轴台架复测使用独立模拟固件、实际硬件插件和单个 JTC。每组启动 6 个独立 Manager，交替使用 MIT 与 POS_VEL，4 组共 20 次切换。每组首启不计入切换耗时。计时从旧会话发出保持请求到新会话 JTC 就绪并通过反馈核验，包含退出后 600 ms 等待。耗时只统计成功样本，未完成的切换计入完成率分母。

| 测试条件 | 完成次数 | 中位耗时 | P95 |
| --- | ---: | ---: | ---: |
| 原流程，分阶段创建检查节点 | 18/20 | 2.45 s | 4.14 s |
| 并行发现，分阶段创建检查节点 | 20/20 | 1.95 s | 2.60 s |
| 同上复跑，写服务失联即中止 | 19/20 | 1.95 s | 3.86 s |
| 复用桌面流程使用的常驻观察节点 | 20/20 | 1.85 s | 3.82 s |

这些分时测量来自 [#152](https://github.com/phamstered/rebotarm-ros2-stack/issues/152)。复跑时曾在硬件激活前两次收不到同一读取服务的回复，流程按预期中止。常驻观察节点组没有发生只读重查，但节点图发现最长仍需约 2.46 s。样本量和现场负载限制了结论，不能把台架数字当作桌面完整切换或真机回零的时间保证。

## 可选的主机分段计时

在启动硬件插件的环境中设置 `REBOTARM_CONTROL_TIMING=1`，普通环境默认不创建计时服务。启动后在同一 ROS 域低频读取一次，例如每轮试验结束时执行

```bash
ros2 service call /microros_stm32h723_hardware/control_timing std_srvs/srv/Trigger '{}'
```

返回的 `message` 是 JSON。单调时钟单位为微秒，按插件实例累计。每组给出 count、p50、p95、p99 和 max。时长向上取整，分位数为固定桶上界与最大值中的较小者。超过 50 ms 的样本落入末桶，末桶用最大值。计数是并发读取的滚动快照，各组可能相差一次采样。每次激活重新建立间隔起点。要单独对比不同模式或频率，分别启动新进程。

| 指标 | 范围 |
| --- | --- |
| read、write、read_period | active 周期读写耗时，含提前返回。相邻两次读开始的间隔 |
| update_window | read 结束到 write 开始，包括管理器调度和其他控制器 |
| feedback_callback、feedback_age | JointState 回调总耗时含拒收，及有效快照在回调内打接收时间至 read 使用的时间。此年龄不含 CAN、USB、Agent 和 DDS 排队 |
| read_lock、feedback_lock、publish_lock | 读、写反馈快照以及最终发送校验前的互斥锁等待 |
| publish、publish_period | 实际成功调用发布器耗时和相邻发布开始间隔，含显式停机，跳过的写周期不算发布 |

无并发更新时还会给出最近一次发布的 `last_sequence` 和调用开始时间 `last_publish_us`。这些值不能和 MCU 周期数或 ROS 时间戳直接相减。启用时热路径使用固定容量计数器，服务在插件通信线程格式化响应，避免高频轮询。用同一负载比较开关计时的影响。原有 `trajectory_drive_status` 和启动限频不依赖本开关。
