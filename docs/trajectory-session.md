# 受管轨迹的只读检查

Jetson 上的 `trajectory_session.py` 在首次请求时启动本用户的只读观察节点，空闲 180 秒后退出。独立的 SSH 命令可复用同一节点。查看 `hardware`、`motor`、`runtime`、`controllers`、`components` 或 `interfaces` 都会发起一次新的读取。默认 Controller Manager 为 `/controller_manager`，自定义名称仍由启动脚本通过原来的 ROS CLI 查询。

- 本机 Unix 套接字位于权限为 0700 的用户专属目录。双方核对用户身份。ROS 域、localhost 设置、传输配置、工作区路径和脚本内容共同决定复用范围。没有 TCP 监听器。
- 服务端只允许固定读取及 `preflight`、`ready`、`stationary`、`disabled` 核验。未提供改写控制器、下发目标、调用任意服务、HOLD 或 DISABLE 的入口。授权切换进程自行建立一次性的写客户端。
- 两类 STM32 状态使用 best effort、volatile、深度 1。每个请求丢弃可能在空闲时积压的第一条状态，要求新的递增源时间戳，最多超前 50 ms，数据龄小于 500 ms。启动和停稳核验继续要求三次推进的有效回执。命令监听及静止采样仅在核验期间存在，避免空闲订阅干扰下位机订阅者检查。
- 请求携带单调时钟截止时间。排队到期、节点失联、返回超时或身份不符均视为检查失败。客户端只允许在提交前等待套接字就绪。上位机不能因检查失败而重放变更。

启动进度中的 `controllers preloaded`、`RT loop ready`、`hold confirmed` 和 `controllers active` 对应[四个观测点](./trajectory-scheduling)。退出流程见[分模式回零](./trajectory-home)和[有序卸载](./trajectory-shutdown)。该流程不改变 MCU 协议、反馈阈值和租约。

隔离回归使用安装后的 ROS 工作区，在同一台机器上启用模拟 STM32 和真正的 JTC。不得在生产域运行。

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=221 python3 src/plugin/microros_stm32h723_bridge/test/smoke_trajectory_home.py
```
