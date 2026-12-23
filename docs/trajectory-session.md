# 受管轨迹模式切换状态机

桌面选择 **Trajectory → MIT / POS_VEL → 启动或重建** 时，先确认机械臂有独立支撑、夹爪可释放。切换会短暂关闭全部电机输出。新会话从实测位置开始，不回零、不续跑旧轨迹。回零和直接关闭输出是独立操作。

## 启动、切换与退出

图中状态描述桌面、Jetson 和 STM32 共同完成的操作。桌面负责独占任务、切换前的保持与关闭、清理进程和启动 MoveIt。单独用 `scripts/start_arm_teleop.sh` 启动受管预设时，从新会话预检开始，要求输出已确认关闭且同域没有旧 Manager。

```mermaid
flowchart TD
    Start["启动或切换"] --> Check["取得共享任务并只读预检"]
    Check -->|已有有效受管会话| Hold["锁定实测位置并核验停稳"]
    Check -->|已关闭输出| Off["核验全局关闭回执"]
    Hold --> Disable["请求显式 DISABLE"]
    Disable --> Off
    Off --> Clean["卸载旧控制器并确认旧进程退出"]
    Clean -->|启动或重建| Prepare["新会话预检与 inactive 预加载"]
    Clean -->|只退出| Idle["空闲"]
    Prepare --> Activate["激活硬件并等待首个保持回执"]
    Activate --> Strict["严格激活控制器"]
    Strict --> Verify["自检、启动 MoveIt、核对新身份"]
    Verify --> Ready["轨迹就绪，释放切换任务"]
    Ready -->|切换驱动| Start
    Ready -->|回零并退出| Home["MIT RETURN 或 POS_VEL 六轴 JTC"]
    Home -->|回零流程确认关闭| Off
    Ready -->|直接关闭输出| Disable
    Check -->|预检拒绝| Reject["不提交变更"]
    Hold -->|停稳未确认| Wait["中止后续步骤，核验实际状态"]
    Off -->|回执不完整| Wait
    Clean -->|旧进程未退出| Wait
    Prepare -->|发现或加载失败| Wait
    Activate -->|激活或首帧未确认| Wait
    Strict -->|切换结果未知| Wait
    Verify -->|就绪未确认| Wait
    Home -->|回零未确认| Wait
    Wait -->|人工确认强退| Recover["核对原任务已结束及恢复资格"]
    Recover -->|确认已关或明确请求关闭| Off
```

### 每一步依据什么放行

| 阶段 | 继续条件与现场证据 |
| --- | --- |
| 取得任务、预检 | 桌面绑定机器人连接和任务编号。共享运动、回放或控制任务尚未结束时不接受新切换。检查固件身份、故障、正在进行的配置和目标驱动能力。已在 RETURN 的会话须先结束，遥操作和示教须按各自流程退出。 |
| 切换保持 | 先发现 `hold_for_switch` 与 `disable` 服务，再重读当前身份。确认 Manager PID、启动进程、驱动、掩码、速度上限及 `boot_id / control_epoch / source_id / lease_id` 没有改变。MIT 发 HOLD，重力补偿继续更新。POS_VEL 用固定目标 TRACK 维持租约。 |
| 停稳 | `stationary` 要求插件确认切换保持，固件连续三次推进命令回执。选中轴连续观测至少 250 ms，绝对速度不超过 0.02 rad/s，位置相对窗口首帧变化不超过 0.01 rad。通过后再次核对身份，才可执行切换中的关闭操作。 |
| 输出已关 | `disabled` 要求新鲜、无故障、无待完成配置，且 `mode=3`、`enabled_joint_mask=0`、`disabled_verified=true`、`lease_id=0` 和非零 `last_command_sequence`。刚复位仅有 `mode=3` 时预检拒绝启动，不会自动补发关闭命令。 |
| 清理旧会话 | 已有受管 Manager 时，由 [trajectory_shutdown.py](./trajectory-shutdown) 核对两路反馈及父子进程身份，严格停用并逐个卸载，确认列表已空。桌面随后向已核验的 Manager 发 SIGINT，等待退出并清理所属启动进程和 MoveIt。首次启动也要确认没有残留命令源。 |
| 启动新会话 | `--profile=trajectory_mit` 或 `--profile=trajectory_pos_vel` 选择对应 launch。核对本次 Manager 和硬件节点唯一、PID 与目标配置匹配，控制器在硬件 inactive 时预加载。写循环计数推进后才请求激活，见[启动调度与服务发现](./trajectory-scheduling)。 |
| 驱动回执 | [硬件插件](./motor-control-v2#jtc-双驱动底层接口) 核对关闭证明后执行 CONFIGURE。MIT 执行 RELEASE 并确认无 V2 所有者和租约，POS_VEL 执行 ACQUIRE 并核对所有者与租约。首个保持目标须由本次身份、掩码和已发送序号区间内的反馈确认。 |
| 控制器与规划就绪 | 一次 STRICT 切换激活状态广播器、手臂和已配置的夹爪 JTC。MIT 同批激活重力补偿，POS_VEL 要求重力补偿 inactive。脚本核验实际控制器与命令回执。桌面还要启动 MoveIt，复核启动进程归属、控制器集合和与远端回执一致的新鲜驱动身份，才宣布切换成功。 |

**为什么更换驱动会重建 Manager？** `MicroRosSystem` 初始化时从机器人描述读取驱动、速度上限和轴掩码，并将它们暴露为只读参数。两个 launch 还选择不同的控制器组合和 JTC 配置。跨预设切换需要新的硬件实例和命令身份，单独调用 `switch_controller` 无法完成这些变更。正常查询状态时，复用下文的观察节点，不重建 Manager。

### 退出与异常分支

- **回零并退出控制**。MIT 由 `safe_stop` 触发硬件插件在写循环中执行 RETURN，参与回零的轴满足 0.05 rad 窗口后才请求关闭。POS_VEL 由 [trajectory_home.py](./trajectory-home) 核验六轴 JTC 并按需提交回零目标，确认停稳后保持、复核，再请求关闭。两条路径均须核验输出关闭后才清理旧会话。
- **直接关闭输出**。用户明确确认支撑后可以跳过回零。一次显式关闭请求允许插件按[驱动协议](./motor-control-v2#正常切换保持与启动核验)发送新序号的关闭帧，直到获得关闭证明。桌面不会因某次服务超时重放整个切换。
- **强制退出并恢复初始状态**。若有旧任务占用，桌面只接管原机器人上已确认远端步骤结束的控制环境任务。运动和回放须通过各自的停止入口结束。先核验关闭并完成旧任务清理，再独占提交退出操作。若 STM32 已重启，只有符合[跨重启清理条件](./trajectory-shutdown#stm32-重启后的强制退出)才能排空旧 Manager。不会自动回零、重启控制器或清除未知任务。
- **失败或结果未知**。只读预检失败时不提交控制变更。变更已经提交而结果未知时，桌面保留共享占用并查询原任务。停稳证据不足时不能继续关闭，关闭证明不足时不能拆掉命令源。插件失去驱动准入时会锁存运动禁止并停发运动命令，须读取固件确认实际 HOLD 或保护状态。MoveIt 启动失败时控制器可能仍在保持，不能据此认定电机已关闭。

### 测试边界

桌面受管预设使用六轴 `0x3f` 或六轴加夹爪 `0x7f`。双轴 `0x41` 台架仅覆盖 joint1、joint7。直接启动 `ros2_control_node`、单个 JTC 和模拟 STM32 的测试，可以测量从请求切换保持到新 JTC 就绪的耗时。该计时不含桌面提交、完整 launch、自检和 MoveIt，也未测量真机负载下的停稳时间或重力补偿效果。

## 受管轨迹的只读检查

Jetson 上的 `trajectory_session.py` 在首次请求时启动本用户的只读观察节点，空闲 180 秒后退出。独立的 SSH 命令可复用同一节点。查看 `hardware`、`motor`、`runtime`、`controllers`、`components` 或 `interfaces` 都会发起一次新的读取。默认 Controller Manager 为 `/controller_manager`，自定义名称仍由启动脚本通过原来的 ROS CLI 查询。

- 本机 Unix 套接字位于权限为 0700 的用户专属目录。双方核对用户身份。ROS 域、localhost 设置、传输配置、工作区路径和脚本内容共同决定复用范围。没有 TCP 监听器。
- 服务端只允许固定读取及 `preflight`、`ready`、`stationary`、`disabled` 核验。未提供改写控制器、下发目标、调用任意服务、HOLD 或 DISABLE 的入口。授权切换进程自行建立一次性的写客户端。
- 两类 STM32 状态使用 best effort、volatile、深度 1。每个请求丢弃可能在空闲时积压的第一条状态，要求新的递增源时间戳，最多超前 50 ms，数据龄小于 500 ms。启动和停稳核验继续要求三次推进的有效回执。命令监听及静止采样仅在核验期间存在，避免空闲订阅干扰下位机订阅者检查。
- 请求携带单调时钟截止时间。排队到期、节点失联、返回超时或身份不符均视为检查失败。客户端只允许在提交前等待套接字就绪。控制器、硬件列表和插件状态读取允许在观察进程内按[只读规则](./trajectory-scheduling#manager-重建与服务发现)复查一次。单次查询含发现最多 4.5 秒，并从调用方剩余时间中预留 0.5 秒返回结果。匹配后的响应预算为列表 2 秒、插件状态 0.5 秒。不会重放整个检查或控制变更。

启动进度中的 `controllers preloaded`、`RT loop ready`、`hold confirmed` 和 `controllers active` 对应[四个观测点](./trajectory-scheduling)。退出流程见[分模式回零](./trajectory-home)和[有序卸载](./trajectory-shutdown)。该流程不改变 MCU 协议、反馈阈值和租约。

隔离回归使用安装后的 ROS 工作区，在同一台机器上启用模拟 STM32 和真正的 JTC。不得在生产域运行。

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=221 python3 src/plugin/microros_stm32h723_bridge/test/smoke_trajectory_home.py
```
