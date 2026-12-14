# rebotarm_motion

本机动作组和视觉抓取执行库，供 `rebotarm_runtime` 的 `motion` 配置使用。默认观察配置不创建执行器。该库不监听网络端口，也不提供独立的运动服务。Runtime 负责命令编号去重、进程互斥、现场授权、监督租约和日志。ROS 2 的发现范围应限制在受信任的本机。

## 执行边界

- Runtime 在同一个单线程 ROS executor 中创建、调用和销毁 `rebotarm_motion::Backend`。每个任务使用独立的非零 owner 和原始 command_id。每 500 ms 由 Runtime 续租。状态查询不续租。只接受显式 `ARMED` 的动作组或视觉抓取。二者共享同一执行锁。
- 动作组由 `rebotarm_native_core` 的 PositionMotion 检查全组目标、控制器、固件驱动、实测反馈和模型，调用 MoveIt 规划后再校验及执行。暂停在已停稳的边界生效。只有原请求明确被拒，或按同一 command_id 查到相符的完整终态，才可释放占用。
- 视觉抓取采用同一原生库的 VisualPick。输入来自 `/rebotarm/perception/objects` 的 generation、sequence 和 object_id。选取服务返回 UUID，随后只接收 `/rebotarm/perception/target` 的同一目标。每次核验坐标系、时钟代次、RGB 与深度时间、几何和身份。源帧及排队总年龄须小于 500 ms。等待检测确认最多 2 秒，失效或更换目标必须重新发起任务。完成预览与二次核验后按段执行。默认配置未通过标定及场景验证，拒绝执行。
- 取消或断线会撤销待提交的步骤。动作组的内部续租期限为 5 秒，视觉抓取为 3 秒。停止尚未确认时保持任务占用。抓取的 `holding` 表示已完成抬升并保持，夹持成功仍需外部证据。
- 该库没有原始电机指令和直接轨迹的提交接口。共享原生库启动时会注册 JTC 轨迹发布者和仅作观察的 `/stm32/runtime_observation_only_v2` 发布者。此适配器不向这些端点发指令，也不会自动切换驱动、激活控制器或关闭电机输出。实际动作需要已经运行且满足授权和反馈条件的 MoveIt、控制器与硬件。

## 本地计划格式

计划文件仅包含 `group_id`、`label`、`preparation_duration_s` 和 `steps`，总大小不超过 256 KiB。每个步骤含唯一 `id`、`label`、`positions`（六个关节弧度值）、`motion_duration_s` 和 `hold_duration_s`。首步移动时长须为零，首步准备时长单独指定。可选 `gripper_position` 采用单指行程米制值。可选 `captures` 数组沿用原生动作组的拍照类型、话题及超时校验。操作名、编号和执行授权由 Runtime 提供，计划文件不得指定。

## 测试

在已构建的 Humble 工作区运行以下命令。测试使用 localhost 隔离域，模拟硬件反馈、感知选择、MoveIt 和控制器。无需真实相机、机械臂或桌面应用。

```bash
source install/setup.bash
colcon test --packages-select rebotarm_motion --return-code-on-test-failure
colcon test-result --verbose
```

`motion_evidence` 覆盖请求边界、重复字段和终态关联。`motion_mock_ros` 使用域 186 验证无效目标、选择撤销、感知失效、夹爪未就绪、动作组暂停与继续、取消后无停稳证据保持锁定。另有 `rebotarm_runtime` 包中的 `runtime_motion` 在域 187 验证本地 Action 和远程监督服务的区别。
