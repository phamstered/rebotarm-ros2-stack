# Trajectory 启动调度

`trajectory_mit.launch.py` 和 `trajectory_pos_vel.launch.py` 共用 `stm32h723_arm.launch.py`。受管模式将创建 DDS 端点、加载共享库和配置控制器的开销前移，避免在固件已开始接收保持帧后再并发启动多个 spawner。控制周期、CPU 亲和性、实时优先级、首帧窗口和后续看门狗保持不变。legacy、只读转发和独立重力标定沿用各自的启动流程。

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

跨驱动切换会更换 Manager。旧会话必须先完成[停稳、关闭和卸载](./trajectory-session)，新会话保留独立的驱动配置、首帧确认和控制代次。手动读取状态和处理一次只读响应丢失都不会创建新的 Manager。

启动辅助进程先创建本轮所需的全部服务客户端，节点发现与服务匹配可以同时进行。仅首次发现时允许等待缺失节点，发现重复 Manager、重复硬件节点或同名节点出现在其他命名空间即终止。在原有 12 秒准备期限内按最多 10 ms 的间隔检查就绪，所有服务可用后才读取硬件、进程身份与初始控制器列表。以下字段用于定位新会话耗时。

| 日志字段 | 起止点 |
| --- | --- |
| `graph_ms` | 辅助进程建完客户端到同时发现唯一的 Manager 和硬件节点 |
| `match_ms` | 图就绪到七个服务客户端全部匹配，已匹配时可接近 0 |
| `snapshot_ms` | 匹配完成到核实硬件 inactive、初始列表为空及对应插件的 PID 和模式 |

上述三个数值不含进程创建和 Python 导入。发现超时表示该次请求未提交。服务已匹配仍可能收不到响应，两类超时须分别记录。启动脚本在检查失败时保留服务路径、观察器退出码和最后一次查询的诊断。

固定状态读取仅允许 `list_controllers`、`list_hardware_components`、`list_hardware_interfaces` 和插件的 `trajectory_drive_status`。同时核对服务全名与类型。第一次读取等候响应最多 400 ms，若仍无回复且有剩余时间，移除挂起请求，使用新请求复查一次。硬件激活前的 `list_hardware_components` 读取会在同一节点临时创建该服务的只读客户端，让 Manager 重新匹配响应端点，复查结束即销毁。其他读取沿用原客户端。两次共享原截止时间，启动时读取回复总预算最多 2 秒，卸载时单项读取含发现共 3 秒。重查时仍须通过本阶段的身份和反馈检查。拒绝、请求异常、上下文关闭和任务过期均不重发。桌面只读观察器的预算见[只读检查](./trajectory-session#受管轨迹的只读检查)。

预加载后若写服务失联，启动助手直接中止，不等待同名服务替代原实例。加载、配置、激活、切换和卸载请求没有自动重试。保持、回零和关闭等服务即便与状态读取同为 `Trigger` 也不能进入只读重查。任一变更结果未知时保留现状，由操作者先核对实际状态。

## 故障定位

按时间查看 `controllers preloaded`、`RT loop ready`、`Drive … verified`、`first hold published`、`first hold acknowledged` 和 `controllers active`。两处 `elapsed_ms` 从辅助进程开始准备时计时，不含 launch 前的桌面操作。第一帧未确认时不会提交控制器切换，已预加载的 JTC 可出现在列表里，状态应为 inactive。切换已提交但回执超时，必须重新读取硬件和控制器的实际状态。辅助进程不重发变更请求，不自动 DISABLE，不恢复旧轨迹。

## 隔离验证

在已构建并加载工作区的 ROS 2 Humble shell 中，选用空闲的本地隔离域。CI 使用以下命令检查四轮交替启动、真实 JTC 对模拟固件的执行、重力补偿、明确停机、卸载后列表清空和首帧丢失。

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=227 python3 src/plugin/microros_stm32h723_bridge/test/smoke_trajectory_profiles.py
```

`startup_gap` 为模拟接收端从首帧到控制器确认且至少收到 30 帧期间的最大相邻帧间隔，测试要求低于 100 ms。`max_gap` 单独记录轨迹执行后的稳态间隔。两项都包含模拟接收端调度时间，不能代替真实 STM32 端测量。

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
