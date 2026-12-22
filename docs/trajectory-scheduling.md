# Trajectory 启动调度

`trajectory_mit.launch.py` 和 `trajectory_pos_vel.launch.py` 共用 `stm32h723_arm.launch.py`。受管模式将创建 DDS 端点、加载共享库和配置控制器的开销前移，避免在固件已开始接收保持帧后再并发启动多个 spawner。控制周期、CPU 亲和性、实时优先级、首帧窗口和后续看门狗保持不变。legacy、只读转发和独立重力标定沿用各自的启动流程。

## 启动顺序

1. 本次 launch 启动的 `ros2_control_node` 保持硬件 inactive。`activate_pos_vel.py` 在同一进程内核对 Manager PID、节点唯一性、驱动和关节掩码，要求起始控制器列表为空。
2. 依次调用 `load_controller` 和 `configure_controller`。所有预期控制器必须为 inactive 且未认领命令接口。加载和配置不发送电机指令。
3. 在预加载结束后重新确认硬件 inactive 和写循环计数递增。整个准备阶段限时 12 秒。随后只请求一次硬件激活，服务限时 15 秒。插件核验新鲜反馈、关闭证明、目标限位和驱动身份，按模式执行 CONFIGURE 及 ACQUIRE 或 RELEASE。
4. 正常写循环发布实测位置保持目标。生命周期服务成功后最多再等 3 秒，要求本次反馈通过身份、已使能掩码、模式和发送序列区间检查。POS_VEL 要求有效租约及 TRACK 反馈。MIT 要求无租约、无所有者及 HOLD 或 TRACK 反馈。受管 MIT 的硬件插件从进入 active 起独立计时，3 秒内没有有效首帧回执就锁存禁止发布。后到的回执不能恢复旧命令。该保护不发送自动 DISABLE，仍可显式关闭。具体回执见 [驱动协议](./motor-control-v2#正常切换保持与启动核验)。
5. 一次 `switch_controller` 使用 STRICT，关闭分批激活选项。切换超时设为 3 秒，含服务返回和状态复核共用 5 秒预算。成功后核对预期控制器状态及驱动回执。只有完成这一阶段才能将本次启动视作已确认。

| 预设 | 同批激活 | 保持 inactive |
| --- | --- | --- |
| MIT | joint_state_broadcaster、手臂 JTC、已启用的夹爪 JTC、重力补偿 | 手臂遥操作、joint4 标定、VLA |
| POS_VEL | joint_state_broadcaster、手臂 JTC、已启用的夹爪 JTC | 重力补偿、手臂遥操作、joint4 标定、VLA |

预加载期间若有用户显式请求 DISABLE，尚未绑定固件身份的硬件实例会锁存启动取消并拒绝迟到的激活。此时插件返回未成功，提示未发送 DISABLE，仍须核验固件实际输出。已进入硬件激活或已激活时，沿用原显式关闭流程。收到保持、回零或明确关闭请求后，迟到的控制器切换不能新增接口认领，仍可停用和释放接口。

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
