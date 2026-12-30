# 工作台与规划碰撞检查

B601 固定在水平桌面时，安装面经过 `base_link` 原点，法向为 +Z。机器人在桌面上方，向下越过 z=0 即进入禁入区域。这里的高度在基座坐标系内计算，与相机的深度值无关。

## 哪条运动路径会检查桌面

| 入口 | 检查 | 遇到风险时 |
| --- | --- | --- |
| 通过 MoveIt 的 `arm`、`gripper`、`arm_with_gripper` 规划 | 检查模型中活动连杆、夹爪本体、左右指的碰撞网格与固定工作台 | 拒绝碰撞起点或目标。中间路径有碰撞时可另找路径，也可能规划失败 |
| [自动重力辨识](./gravity-identification)和[摩擦往返](./identification-compensation) | MoveIt 场景检查 12 / 24 姿换姿或单轴往返。另查 80 mm 路径余量，运行时监测实测与参考 | 拒绝不合格路径。运行中低于 60 mm 时锁存保持请求，停止采集 |
| 直接发送 JTC 轨迹、手动指令、普通回零或遥操作 | 这些通道绕过 MoveIt | 须单独核对整条路径，不能依赖规划场景提供保护 |

**发现接触就中止辨识。** 外力矩会进入电机反馈，即使速度为零、实测角度符合容差，样本也会受污染。保留原始记录用于排查，整批数据停用，核验支撑、工具及实际环境后再考虑恢复。不要用放宽到位容差、增加力矩或加入积分来越过障碍。

## 桌面怎么表示

MoveIt 用 [URDF 定义碰撞几何、SRDF 定义语义与碰撞免检对](https://moveit.picknik.ai/humble/doc/examples/urdf_srdf/urdf_srdf_tutorial.html)。工作台直接随规划模型载入，无需等待另一个场景发布节点。

| 配置 | 作用 |
| --- | --- |
| `rebotarm_moveit_config/config/worktable.urdf` | `worktable_fixed` 把 `worktable` 固定到 `base_link`，关节变换为单位变换。碰撞盒中心 `(0, 0, -0.75) m`，尺寸 `(3, 3, 1.5) m`。顶面恰为 `-0.75 + 1.5 / 2 = 0 m` |
| `config/rebotarm.srdf` | 保留 `world` 到 `base_link` 的固定虚拟关节。涉及桌面的唯一免检对是 `base_link` 与 `worktable`，允许固定安装面接触。工作台不加入任何运动组 |
| `config/rebotarm_moveit.urdf.xacro` 与 `launch/real_move_group.launch.py` | 默认、Gazebo 配套规划与真实硬件规划副本加载同一份几何。真实入口在展开硬件描述后加入工作台。物理模型、惯量、质量、控制接口和夹爪标定保持原值 |

碰撞盒向下填满 1.5 m，XY 各覆盖 ±1.5 m。随仓库模型的运动链平移长度与局部包络最远角点距离之和小于 1.2 m。该盒覆盖这台机械臂的可达区域，桌沿外也按有桌面处理。更换底座、机械臂或加长工具后，需重新核对高度和覆盖范围。工作台只提供碰撞几何，在 RViz 中查看碰撞模型。仅查看视觉网格或 Planning Scene 的世界物体列表可能看不到它。

### 每段如何更新场景

重力和摩擦辨识在首次预览时建立固定的机器人与工作台碰撞几何。执行线程在每段前复用这些几何，重新检查场景来源，并按最新的完整快照更新障碍物。移走的物体不会留到下一段。快照中途导入失败时拒绝本段，不会用旧场景继续规划。空快照仍检查自碰撞与工作台。参考保护、续约和反馈时限照常生效。

## 为什么不能只检查目标点

例如下列两个关节姿态的指尖都高于桌面，直线插值的中点却会穿过桌面。单位为 rad，测试状态的夹爪关节为 0.020 m。仅限隔离仿真，禁止下发到实机。

| 状态 | J1 | J2 | J3 | J4 | J5 | J6 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| A | −0.42 | −1.46 | −0.56 | 0.83 | −0.99 | −1.40 |
| B | −0.42 | −1.47 | −0.36 | −0.43 | 0.66 | 0.26 |
| 中点 | −0.42 | −1.465 | −0.46 | 0.20 | −0.165 | −0.57 |

`config/ompl_planning.yaml` 将六轴与组合组的 `longest_valid_segment_fraction` 设为 0.0005，夹爪组为 0.005。这是状态空间最大跨度的比例，单位与毫米无关。碰撞起点不启用随机扰动修正。时间参数化的 `path_tolerance` 为 0.002，`resample_dt` 为 0.02 s。

[OMPL 采用离散检查](https://moveit.picknik.ai/humble/doc/examples/ompl_interface/ompl_interface_tutorial.html)，[时间参数化可能调整路径](https://moveit.picknik.ai/humble/doc/examples/time_parameterization/time_parameterization_tutorial.html)。规划成功不能证明连续运动绝对无碰撞。通用规划未附加辨识专用的 80 mm 余量。两处相机安装坐标系在物理 URDF 中没有碰撞外形，通用规划也未自动加入线缆、工具、工件、桌上凸起或人员。实机还要考虑装配误差、跟踪误差及制动距离。

## 如何验证生效

1. 更新配置后按现场受管流程安全重启规划服务。磁盘文件已更新不能证明运行中的 `move_group` 已加载新模型。
2. 只读检查 `/move_group` 的 `robot_description` 与 `robot_description_semantic`，核对表中的固定关节、尺寸、原点与唯一安装免检对。配套 Bridge 在位置规划前也读取这两个参数。硬件发布的 `/robot_description` 仍是物理模型。
3. 在无控制器、隔离网络的 ROS 2 Humble 测试环境中，加载编译后的工作区，然后运行下面的回归。它启动自己的 `move_group`，只调用状态有效性、正运动学、规划和场景服务，不请求执行。

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=226 python3 src/rebotarm_moveit_config/test/test_real_moveit_planning.py
```

测试先验证两份规划几何一致、HOME 和新版第 3 姿合法、手指及肘腕的碰撞对可见，再验证碰桌起点和目标被拒绝。对上表路径，若规划器找到绕行路线，测试还会在返回轨迹的相邻点间以单轴最多 0.005 rad 的步长重新查询碰撞。最后加入额外障碍，核对原有环境避障仍生效。
