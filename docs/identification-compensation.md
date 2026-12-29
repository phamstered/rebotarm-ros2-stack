# 应用重力与摩擦力辨识结果

[Debug Desk 的辨识工作区](https://phamstered.github.io/rebotarm-debug-desk/gravity-identification) 导出 JSON 报告后，可在 Jetson 上预览并选择关节。工具只更新 `gravity_compensation_controller` 的运行时参数，不启动控制模式、不激活控制器、不下发运动，也不改写启动 YAML 或 STM32 参数。

**改动已激活控制器的参数会改变下一控制周期的力矩。** 应先停止其他操作，支撑机械臂、清空工作空间并准备急停。验证机器人、负载、URDF、零点和 ROS 域与采样时一致。优先在控制器已配置、尚未激活时更新。使用已激活控制器时须确认机械臂静止并持续观察反馈。不要在辨识激励、拖动或执行轨迹过程中调参。

## 自动往返采样

先构建并加载含 `microros_stm32h723_bridge/friction_sweep.hpp` 的工作区，再重新编译并重启 Desk Bridge。新 Bridge 通过 hello 的 `friction_sweep_supported` 声明能力。缺少该头文件的构建仍可用于被动采样，但不能执行自动往返。Runtime 独占模式不提供此入口。

1. 在原生 Debug Desk 选择 **摩擦辨识 · MIT** 或普通受管 **MIT Trajectory**。启动摩擦预设建立保持，不自动往返。桌面同时启动或复用 MoveIt，供 Bridge 核验模型和限位。单独启动控制栈时也需提供配套的 `real_move_group.launch.py`。往返通过 JTC 执行，无避障规划。确认标准六轴 JTC 已激活、实测位置、速度和力矩完整，六轴停稳。请使用与计划补偿时相同的负载和模型。
2. 在「重力与摩擦力辨识 → 摩擦力辨识」选择一轴，核对实测起点、运动方向和端点。此任务使用关节轨迹插值，没有避障规划。现场核查支撑、整段行程、夹爪及工具净空和急停。只有在确认后才启动。
3. 其余五轴保持实测初始目标。Bridge 检查完整插值路径和驱动状态，继续使用直接轨迹的租约、取消及停稳核验。正常执行的最后一个目标是实测起点。中止或故障时不另发回程轨迹，须等待原任务终态和实际停稳证据。
4. 等待可核验的完成反馈。Desk 从实测运动的稳定段中配对，按相近姿态和速率计算正反向力矩半差。检查配对数、速度跨度、散点和残差，只有信号和模型均适用时才考虑使用参数。一次自动往返只采一个轴，换轴前用「导出样本」保留本轮原始记录。

### 小行程自动选方向

从 URDF 两端各向内留 0.01 rad。实测起点须在该区间内，含端点。再检查从起点减小、增大 0.12 rad 的两个候选端点。默认两档速度依次为 0.08 和 0.16 rad/s。

| 可用方向 | 轨迹 | 节点数与预计时间 |
|---|---|---|
| 正、负两个方向 | 保留原对称轨迹。先减小 0.12 rad，在起点 ±0.12 rad 之间每档往返一轮，最后回起点 | 25 个，16.7 秒 |
| 只有负方向 | 从起点减小 0.12 rad 再回起点，每档往返两轮 | 33 个，15.1 秒 |
| 只有正方向 | 从起点增大 0.12 rad 再回起点，每档往返两轮 | 33 个，15.1 秒 |
| 起点不合格或两个方向均不可用 | 拒绝启动，不自动移到中间姿态 | 无轨迹 |

配套模型 J2、J3 的 URDF 范围为 −3.14 至 0 rad。若实测位置恰好等于 HOME 的 −0.01 rad，单侧轨迹在 −0.01 和 −0.13 rad 之间往返。实际轨迹随实测起点变化。初始等待 0.5 秒，变速段各 0.4 秒，每段结束停留 0.3 秒。单侧轨迹的快档匀速段约 0.35 秒。

插件头文件定义 `REBOTARM_HAS_DIRECTIONAL_FRICTION=1`。配套 Bridge 通过 hello 的 `friction_direction_supported` 声明单侧能力。单侧请求须带已确认的方向和起点，Bridge 在发令前核验。轨迹库的 `friction_direction(start, lower, upper)` 返回 0（对称）、−1（负向）或 1（正向）。`friction_sweep_directional(start, lower, upper, direction)` 按最新起点重算，若与确认方向不符则拒绝。原 `friction_sweep` 仍只生成对称轨迹，旧请求仍要求距两侧限位各至少 0.13 rad。

### 三档小行程

三档仅在小行程显式选择。生成库提供 `REBOTARM_HAS_TRIPLE_FRICTION=1`。在这个工作区上重新编译 Bridge，确认连接握手有 `friction_triple_supported:true`。请求带方案名 `friction_profile` 与确认起点 `friction_start_urad`，不携带任意速度、方向或轨迹点。Bridge 按自己的硬限位和原始实测起点核对方案，起点差超过 0.003 rad、方向、短端或速度组合不符时均拒绝。更换轴、方案或预览变化后需重新核对。

| 预览方案 | 每档路径和速度（rad/s） | 参考点数与时长 |
|---|---|---|
| 双侧 `triple_both` | 先到起点 −0.12 rad，再与 +0.12 rad 端点间往返。0.08、0.14、0.20 各一轮，末段回起点 | 33 个，约 20.9 秒 |
| 偏置 `triple_negative_offset` 或 `triple_positive_offset` | 长端可走 0.12 rad，对侧可走 0.04 rad 但不足 0.12 rad。**先向对侧走 0.04 rad**，再与长端之间往返。0.06、0.09、0.16 各两轮，末段回起点 | 57 个，约 33.7 秒 |
| 单侧 `triple_negative` 或 `triple_positive` | 长端可走 0.12 rad，对侧不足 0.04 rad。从起点向长端往返，0.06、0.11、0.16 各两轮 | 49 个，约 24.3 秒 |

方案名中的正负指长端相对于起点的方向。任何候选端点都要保留 0.01 rad 限位余量。三档双侧的峰值速度高于默认两档，偏置模式会先向较近的限位运动。检查短端、长端和进出路径的整段净空。初始等待 0.5 秒，加减速各用 0.4 秒，每程结束停留 0.3 秒。三档最多 57 个参考点，保留 Bridge 的 64 点限制。无碰撞规划，不会自动切换速度方案或重试。

`triple_friction_profile(start, lower, upper)` 返回预览名，`friction_sweep_triple(start, lower, upper, profile)` 重新核对后生成。改动仅涉及 Bridge 使用的头文件和调用方，JTC 参数、固件消息和补偿参数不变。完成轨迹也可能缺少配对、黏性信号过弱或不符合非负模型。

配套桌面在收到本轮 JTC 成功回执后，按源时间与固定计划分别分析三段，排除进出行程与不确定的分界。目标速度仅标识档位。拟合使用每对实测速率及力矩半差，至少两档各 3 对，实测速率中位数相差至少 0.05 rad/s，且通过原有模型检查。桌面导出的三档样本与报告附加 `friction_sweep`（`joint`、`profile`、`start_urad`），只用于标识采样方案。参数工具仍只读取已选择且有效的报告行，不从样本推断或执行动作。

### 可选的 URDF 中间 90% 大行程

大行程默认关闭。启用后须预览测试轴的有效行程并单独确认。有效区间为 URDF 两端各内收总行程的 5%，再与原有两端各内收 0.01 rad 的区间取交集。起点须位于该区间内，含端点，区间宽度至少 0.24 rad。检查从当前姿态到低端、整段往返以及回到起点的净空。

插件头文件 `friction_sweep.hpp` 定义 `REBOTARM_HAS_WIDE_IDENTIFICATION=1`。Bridge 调用 `friction_sweep_wide(center, lower, upper, preview)` 时传入实测起点、当前 URDF 硬限位和该轴已确认的有效上下限。预览按 `floor(rad × 1000000 + 0.5)` 编码为一组整数微弧度 `下限:上限`，与重力模式使用相同的舍入规则。限位无效、起点越界或预览不匹配都会拒绝生成轨迹。

轨迹先以不超过 0.08 rad/s 到低端，再分别以 0.08 和 0.16 rad/s 从低端到高端并返回低端，最后回到起点。保留 0.5 秒起始等待、0.4 秒变速和每段结束后 0.3 秒停留。靠近低端时降低接近和返回速度。起点恰在低端则跳过这两段，使用 17 个节点，其余情况为 25 个。大行程耗时随区间宽度和起点变化，可能需要数分钟。

自动重力任务使用[MIT 或 POS_VEL 专用重力辨识控制器](./gravity-identification)，也保留旧的独占总线流程。两种自动任务不能同时执行。有待复核姿态时先检查接触、负载、静摩擦和力矩波动。复核重力报告后须先退出专用模式，在普通补偿控制器可用的环境中手动预览和应用。

## 预览和应用

先安装当前控制栈并加载工作空间环境。以下示例假设已将报告复制到 Jetson 当前目录。默认离线预览，`--joints` 必填，按关节名列出要改的轴。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run microros_stm32h723_bridge apply_identification.py --report gravity.json --joints joint2 joint3
ros2 run microros_stm32h723_bridge apply_identification.py --report friction.json --joints joint2
```

核对有效样本数、跨度、残差与参数是否可信。报告格式为 `rebotarm.identification.v1`，要求 `joint1` 至 `joint6` 顺序完整。含错误的轴不能选用。重力项需要正的 `scale` 和有限的 `bias_nm`。摩擦项需要至少 6 对样本和 0.05 rad/s 速度跨度，`coulomb_nm` 和 `viscous_nm_s_rad` 非负且至少一项非零。两种拟合的 `rmse_nm` 都应有限且非负。自动重力任务可能不提供跨度，未参与拟合的轴不会作为更新来源。

仅 `source=live` 报告可写入，`example` 和 `import` 只供预览。来源是文件中的声明，无法证明报告确实来自当前设备。只使用亲自核验的采样文件。完成现场安全确认后，在相同命令末尾加 `--apply --confirm ARMED`。一次只更新一种补偿。应用摩擦参数时会同时开启选中轴的摩擦补偿。

```bash
ros2 run microros_stm32h723_bridge apply_identification.py \
  --report friction.json --joints joint2 --apply --confirm ARMED
```

工具核对根命名空间下唯一的 Manager 和控制器节点、控制器类型、生命周期状态、关节顺序及参数类型，再从当前值合并选中轴。打印的 `before` 和 `request` 可用于复核，请保留原值。通过 `set_parameters_atomically` 提交后，再从参数服务回读全部相关数组。只有值一致才输出 `verified`。该结果仅表明参数已读回，无法证明控制器已激活、力矩已输出或拟合准确。若发生超时或读回不符，先核对实际参数与硬件状态，工具不会自动重试写入。

## 关闭或恢复

以下同样默认只预览。现场确认后追加 `--apply --confirm ARMED` 执行。

```bash
ros2 run microros_stm32h723_bridge apply_identification.py --disable-friction --joints joint2
ros2 run microros_stm32h723_bridge apply_identification.py --reset-gravity --joints joint2 joint3
```

`--disable-friction` 只关闭选中轴开关，保留其系数。`--reset-gravity` 将选中轴恢复为模型比例 1、偏置 0。恢复过去的自定义辨识值需重新应用已核验的旧报告。同一实例停用后再激活仍保留参数，重启重新加载启动配置。更新工具与控制器须配套，缺少原子校验参数的旧版控制器会被拒绝。

## 控制器行为

默认配置位于 `microros_stm32h723_bridge/config/arm_controllers.yaml`。按轴从位置计算 Pinocchio 重力力矩，从**实测速度**计算与运动方向一致的摩擦前馈。夹爪不参与。控制器只占用六轴 effort 命令接口，POS_VEL 不使用该控制器。旧 YAML 没有摩擦参数时沿用纯重力输出。控制器需要共享的 position 和 velocity 状态接口，随仓库提供的 MicroRosSystem 已具备这两项。

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| `gravity_scales` | 1 | 非负模型比例 |
| `torque_biases` | 0 | 重力偏置，N·m |
| `friction_enabled` | false | 逐轴开关 |
| `friction_coulomb_nm` | 0 | 非负库仑摩擦项，N·m |
| `friction_viscous_nm_s_rad` | 0 | 非负黏性系数，N·m·s/rad |

开启时，速度绝对值不超过 0.02 rad/s 的区间不补摩擦。达到 0.08 rad/s 时完全接入。两者之间使用三次平滑函数，先把库仑项与黏性项之和限制到 0.3 N·m，再乘渐变系数及速度符号。此上限只约束摩擦增量。总前馈仍受较小的配置限值和 [MIT 逐轴限幅](./controllers) 约束，零限幅保持为零，静止时仍可输出重力补偿。

参数数组须等长并与关节逐一对应，浮点值须有限。工具向同一次原子请求附带读取时的原值。重力请求中 `expected_gravity_params` 为原比例数组后接原偏置数组。摩擦请求中 `expected_friction_params` 为原库仑数组、原黏性数组和原开关数组依次拼接，开关按 0.0 或 1.0 表示。期间若该组任一轴发生变化，控制器会拒绝整个请求，需重新核对。摩擦三组数组和原值校验必须一同提交。兼容已有的单独重力参数调试接口，辨识工具始终使用带原值校验的完整组。
