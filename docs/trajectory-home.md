# 受管 POS_VEL 的回零退出

发生接触、任务未结束、`gravity_table_hold` 或 `identification_locked` 时禁止执行本页回程。核对[辨识后的退出条件](./trajectory-shutdown#重力辨识后回零退出)，在可靠支撑后核验关闭输出。

仅在用户明确选择“回零并退出控制”时运行。执行前确认机械臂有独立支撑、夹爪可释放、整条回零路径无碰撞风险、急停可用，且没有其他控制源在操作。该功能执行关节空间插值，不做 MoveIt 碰撞规划。它不会发送夹爪轨迹。最后的全局 DISABLE 会关闭包括夹爪在内的全部输出。

上位机先核实所管理的 POS_VEL launch 和控制进程，将 **ros2_control_node 的 PID** 传入。以下命令中的 `MANAGER_PID` 是已确认的进程号，不能使用 launch 父进程号。

```bash
ros2 run microros_stm32h723_bridge trajectory_home.py \
  --support-confirmed --manager-pid "$MANAGER_PID"
```

手动维护时可以省略 `--manager-pid`，此时仍会绑定首次读取的管理进程。确认开关始终必需。MIT 沿用原有 `safe_stop`。启动、切换模式、预检、故障恢复和断连都不能自动触发此脚本。

## 执行与回执

1. 只接受受管 POS_VEL，确认第一个保持帧已应答。绑定管理进程、boot、epoch、owner、lease、掩码和速度上限。仅允许六轴或六轴加夹爪，核对手臂 JTC 独占六轴 position 和 velocity 接口，检查其他活动控制器、在途 action 和并发轨迹命令。调用方仍要持有独占控制任务，不能让其他客户端并发发送目标。
2. 使用带时间戳的 STM32 原始关节状态和新鲜命令回执。要求至少三次推进的 ACK，关节连续静止至少 250 ms，每轴速度绝对值不超过 0.02 rad/s，位置变化不超过 0.01 rad。启用了夹爪时也检查夹爪电机停稳。六轴实测和当前指令全部在 ±0.05 rad 内时跳过运动。
3. 从运行中的 Controller Manager 读取 URDF 和命令限位，同时检查固件限位。沿用插件对起点测量的 0.01 rad 边界处理，不放宽目标。只向 `/arm_trajectory_controller/follow_joint_trajectory` 提交一次 joint1–6 轨迹。零起末速度的三次插值用最大位移计算时长，峰值速度受当前 POS_VEL 上限、URDF 和 0.5 rad/s 共同约束，加速度不超过 2 rad/s²。预计超过 45 s 则不提交。
4. 同时确认 JTC 成功、目标及实测回零、持续停稳和身份一致，才请求 `hold_for_switch`。清空旧证据，重新检查保持状态、新命令应答、实测零位和停稳。仅在上述确认全部通过后请求一次 `disable`。等待同一 boot 和 epoch 的三帧新状态，核实新序号对应本次观察到的全零 V1 DISABLE、mode=3、使能掩码和租约清零且 `disabled_verified=true`。
5. 成功返回 0 并打印 `HOME_OK POS_VEL manager_pid=… sequence=…`，随后由调用方处理会话退出。非零退出代表未取得完整证明。目标受理或执行超时时只尝试取消本次目标 UUID。不要自动重发目标、补发 DISABLE、切换到 MIT RETURN 或销毁未确认的控制进程。保持现场支撑并核实反馈，尤其是关闭请求已提交但回执不完整时。脚本流程预算 75 s，外部进程应为 ROS 启停额外留出时间。

## 隔离验证

```bash
python3 -m pytest src/plugin/microros_stm32h723_bridge/test/test_trajectory_home.py
source install/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=221 python3 \
  src/plugin/microros_stm32h723_bridge/test/smoke_trajectory_home.py
```

选择 200–232 中独占的 DDS 域，仅限本机。冒烟测试启动真实 JTC 和硬件插件，对端为模拟 MCU，覆盖 PID 错配拒绝、非零起点、夹爪不动和最终关闭回执，不连接串口或生产机械臂。
