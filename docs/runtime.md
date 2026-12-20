# Jetson 独立任务运行时

Robot Runtime 在 Jetson 上接收任务，记录阶段并核实执行结果。断开桌面后，本地任务继续运行。远程监督任务会请求取消。启动观察配置不需要 Mac、SSH、WebSocket 或外部网络，ROS 2 节点在受信任的机器人域内通信。

## 首次运行

按[构建与运行](./build-run)安装依赖并编译整个工作区。确认本机只有一套相机和 TF 发布者，所有输入与 Runtime 使用相同的 ROS 域和网络设置。已有相机、时间同步和 TF 时直接启动观察配置。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch rebotarm_bringup edge.launch.py profile:=observe
```

需要补充输入时，`camera:=true` 启动 Gemini 305，`state_only:=true` 启动只读反馈和 TF。前者需要已安装相机驱动，后者依赖已运行的 micro-ROS Agent。已有感知进程时传入 `perception:=false`。各参数、systemd 用户服务安装和停用方法见 [bringup](https://github.com/phamstered/rebotarm-ros2-stack/tree/main/src/rebotarm_bringup)。示例服务只启动观察配置，安装软件不会开启自启。

在加载相同环境的第二个终端执行一次无运动检查。保留命令编号以便重连查询。

```bash
id=$(cat /proc/sys/kernel/random/uuid)
ros2 action send_goal /rebotarm/runtime/run rebotarm_interfaces/action/RunTask \
  "{kind: inspect, command_id: '$id'}" --feedback
ros2 service call /rebotarm/runtime/manage rebotarm_interfaces/srv/ManageTask \
  "{operation: observe, command_id: '$id'}"
ros2 topic echo --once /rebotarm/perception/objects
```

检查要求 10 秒内收到同一代次、序号递增的三组新鲜 `base_link` 观测。采集时间必须晚于请求，帧龄小于 500 ms，允许最多 50 ms 时钟超前。`empty` 和 `no_table` 也能证明观测链路正常。可抓取性另行判断。缺少 TF 时先检查采集时刻的关节反馈、时钟及相机外参，避免用当前位姿代替历史变换。

## 分工与数据

| 包 | 运行职责 |
|---|---|
| `rebotarm_interfaces` | ROS 消息、服务、Action 和同机协作锁 |
| `rebotarm_perception` | RGB、对齐深度、CameraInfo、时间、TF 配对，独立检测与跟踪。输出 objects、target，并提供 select_target |
| `rebotarm_motion` | 复用 MoveIt、轨迹和夹爪执行校验，核验视觉目标和停稳证据 |
| `rebotarm_calibration` | 监督已有手眼采集脚本，保留独立 POS_VEL 持有进程 |
| `rebotarm_runtime` | C++17 任务调度、互斥、监督租约、SQLite 日志和重启恢复 |
| `rebotarm_gateway` | 供新版 Desk Bridge 可选链接的 ROS 客户端库，转交受限制的监督请求，无独立监听端口 |
| `rebotarm_bringup` | 无界面启动入口和观察服务示例 |
| `rebotarm_native_core` | Desk 提取的原生算法依赖，来源与 SHA-256 见包内 sources.json，离线构建 |

感知组件在没有桌面订阅时照常计算。三维框携带代次、序号、物体编号、采集时间和变换。跟踪重启、目标丢失或时间失效均需要重新选择。网络预览、画面缓存和界面刷新不参与运动授权。算法更新遵循 [native_core 同步步骤](https://github.com/phamstered/rebotarm-ros2-stack/tree/main/src/rebotarm_native_core)，审查依赖差异后重新验证两仓。

## 任务接口和配置

本机使用 `/rebotarm/runtime/run` 的 RunTask Action。客户端可取消自己的活动目标。状态变化同步到 `/rebotarm/runtime/state`（transient local，深度 1）。`/rebotarm/runtime/manage` 支持按编号查询，省略编号返回当前或最近一次状态。查询不续租，不转移任务归属。每次新请求使用独立的 `command_id`，只含英文字母、数字和连字符，最长 60 字符。配置名 `plan` 使用相同字符集，最长 64 字符。

| kind | 配置 | 输入与约束 |
|---|---|---|
| inspect | 任意 | 仅检查感知，不接受目标或配置 |
| group | motion | 已安装的动作组名，首次启动及恢复运动须明确确认。允许在停稳边界暂停 |
| pick | motion | 同一观测的非零 generation、sequence、object_id。以选择服务的 UUID 跟踪，再核验身份、几何及时间。默认场景配置不允许抓取 |
| calibrate | calibration | 仅限本机，指定已准备的标定目录，必须先取得独立 owner |

除 inspect 外均要求现场确认后显式传入 `confirmation=ARMED`。profile 只决定可用执行器，不激活驱动、控制器、MoveIt 或任务。运动前需单独准备相应控制环境，保留现有模式、硬件新鲜度、限位、控制器和故障保护。不要让其他执行工具同时持有控制权。

默认根目录为 `~/.local/state/rebotarm/domain-<ROS_DOMAIN_ID>/`。计划来自其下的 `plans/`，可用启动参数 `plans` 指定受信任的绝对路径。仅允许受信任的本地用户写入。

- 动作组存为 `<名称>.json`，最多 256 KiB，格式及执行约束见 [motion](https://github.com/phamstered/rebotarm-ros2-stack/tree/main/src/rebotarm_motion)。远端只能提交配置名，不能上传路径、命令或关节数值。
- 标定目录 `<名称>/` 包含 config.json、origin.json、seed.json、robot.urdf 和独立 owner 的 owner.sock。按[现场流程](https://github.com/phamstered/rebotarm-ros2-stack/tree/main/scripts/handeye)核实支撑与限位，退出其他发布者（含空闲 Bridge）后才可单独启动 owner。Runtime 只启动采集客户端。结果写入 `runs/<command_id>/`，必须通过独立复验，并在采集进程退出后重新取得连续三组新鲜停稳及 HOLD 或关闭回执。结果不会自动覆盖生产外参。
- `context.mode=eye_to_hand` 使用固定 D435i 和末端标定板，只校验预检保存的起点，不自动移动到该点。Runtime 计划仍要求 seed.json。首次无初值标定请使用独立 ROS 2 命令行流程，依次进行只读预检、现场确认和 30 点采样。

## 远程监督和恢复

Gateway 通过 SSH 隧道和本机 WebSocket 接受请求，向 ManageTask 填入连接身份和发送时间。默认只允许远程观察和 inspect。运动还需在 motion 配置显式启用 `allow_remote_motion`。监督操作包括 submit、heartbeat、pause、resume、cancel。只有原会话可管理活动任务。桌面每 500 ms 续租，失联 3 秒触发取消，已知断连可提前请求取消。媒体流、只读查询及新连接均不能续租。禁止把原生 ROS 服务暴露在不可信网络，DDS 本地参与者具备直接访问 Action 的能力。

`tasks.db` 在下发前持久化受理记录，执行类任务还写入 `pending`。同一编号不重复执行。终态只包括 succeeded、failed、canceled。stopping 和 uncertain 会保持占用。进程中断后未完成的观察记为失败，其他未决任务进入 uncertain，不自动续跑。超时先按编号查询，避免换编号重发。

恢复时先由现场核实支撑、原执行端退出及停稳。使用相同账号、域和状态目录启动相应执行配置。本机维护方在 ManageTask 中使用 `operation=resolve`、原编号、空会话、当前 ROS 时间 `sent_at` 和明确的 `confirmation=STOP_VERIFIED`。Runtime 还检查执行器空闲、手臂和夹爪控制器状态发布者均已退出、连续新鲜的六轴停稳数据和全轴已关闭输出的固件回执。核验通过只将原任务标为失败。Gateway 禁止远程 resolve。不得通过删除任务库或锁文件恢复。

同主机、同账号、同域且加载新版接口的执行端通过 `control.lock` 协作互斥。旧版 Bridge、独立脚本、不同用户或其他主机无法靠这把锁隔离。切换前须先核实任务和执行端归属，运行中不要切换服务或终止持有机械臂的进程。
