# Gemini 305 左腕相机与手眼标定

Gemini 305 使用 Orbbec SDK v2 ROS 2 驱动，不使用 RealSense 驱动。已验证平台：Jetson ARM64、Ubuntu 22.04、ROS 2 Humble，Orbbec ROS Wrapper **v2.10.7**（SDK 2.10.6），相机固件 **1.0.70**，USB 3.x。

## 驱动安装

从 [官方 v2.10.7 release](https://github.com/orbbec/OrbbecSDK_ROS2/releases/tag/v2.10.7) 下载 `orbbec-ros2-debs-humble-arm64.zip`，解压后安装两个 deb（camera 与 camera-msgs）：

```bash
sudo apt install ./ros-humble-orbbec-camera*.deb
sudo cp /opt/ros/humble/share/orbbec_camera/udev/99-obsensor-libusb.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --action=change --subsystem-match=usb --attr-match=idVendor=2bc5
source /opt/ros/humble/setup.bash
colcon build --packages-select rebotarm_gazebo --symlink-install
source install/setup.bash
ros2 launch rebotarm_gazebo left_wrist_camera.launch.py camera_backend:=gemini305
```

启动入口默认 `camera_backend:=auto`：USB `2bc5:0840` 选择 Gemini 305；无 Orbbec 时保留 RealSense 路径。检测到不支持的 Orbbec 产品或两厂商设备同时出现时拒绝猜测；可明确指定 `camera_backend:=gemini305` 或 `realsense`，以及 `serial_no:=...`。外置 D435i 使用[独立启动入口](build-run.md#dual-camera)。旧桌面端的 RealSense 重启会误停腕部相机，双机时请使用新版的独立相机按钮或分开执行两条启动命令。相机启动不加载或切换电机控制器。

替换前停止原相机的 launch 进程，避免两个发布者占据同名 Topic；不要批量终止机器人节点。驱动日志可沿用桌面端的 `~/.cache/robot-console/arm-realsense.log`，此文件名不代表实际驱动厂商。

## 选择深度到彩色对齐模式 {#d2c}

两个腕部入口都接受 `gemini_align_mode`。默认 `sw` 由 Jetson 上的 Orbbec SDK 对齐，`hw` 请求相机硬件对齐并开启深度缩放。也可写成 `SW` 或 `HW`。参数只对 Gemini 生效，切换需先停止当前腕部相机并重新启动。以下命令任选一条。

```bash
# 通用入口，用硬件对齐启动 full 30 fps
ros2 launch rebotarm_gazebo left_wrist_camera.launch.py camera_backend:=gemini305 gemini_align_mode:=hw

# Gemini 专用入口，使用默认的软件对齐
ros2 launch rebotarm_gazebo left_wrist_gemini305.launch.py gemini_align_mode:=sw
```

2026-12-19 在上述版本的 Gemini 305 上验证了 `full` 档 1280×800 YUYV 彩色和 640×480 Y16 深度、30 fps 的两种对齐方式。两种模式都输出 1280×800 对齐深度，保留去畸变、帧同步、光学帧、预览开关及原有话题。原始深度采样分辨率仍是 640×480。切换模式不会重写 URDF 或手眼标定。

启动日志中的 `requested D2C` 仅记录请求。运行后用下列命令核对设备配置和输出。

```bash
ros2 service call /cameras/left_arm/wrist/get_device_config orbbec_camera_msgs/srv/GetDeviceConfig '{}'
ros2 topic echo --once /cameras/left_arm/wrist/color/camera_info
ros2 topic echo --once /cameras/left_arm/wrist/aligned_depth_to_color/camera_info
```

硬件模式应读到 `align_mode='HW'`、`depth_registration=True` 和 `align_target_stream='COLOR'`。还应检查两路图像持续更新，宽高、光学帧及内参 K 一致，畸变 D 为零。在使用 RGB 取点或抓取前，以已知目标复核深度边缘与彩色轮廓。其他固件及档位的硬件支持取决于设备返回的流组合，可用 [SDK 的 getD2CDepthProfileList](https://orbbec.github.io/OrbbecSDK_v2/examples/3.advanced.hw_d2c_align/) 查询。启动器不自动降档或改回软件对齐。遇到不支持、无图或配准异常时，停止本次腕部启动并用 `gemini_align_mode:=sw` 重启。

## Topic 与 TF

| 数据 | Topic |
|---|---|
| RGB | `/cameras/left_arm/wrist/color/image_raw` |
| RGB 内参 | `/cameras/left_arm/wrist/color/camera_info` |
| 对齐到 RGB 的深度 | `/cameras/left_arm/wrist/aligned_depth_to_color/image_raw` |
| 对齐深度内参 | `/cameras/left_arm/wrist/aligned_depth_to_color/camera_info` |

默认同步采集 RGB 1280×800 / 30 fps、原始深度 640×480 / 30 fps（对齐后深度输出 1280×800），启用彩色去畸变、软件 D2C 对齐和帧同步；RGB 输出 `rgb8`，深度 `16UC1`（毫米）。CameraInfo 使用新相机校正后的内参；去畸变后的 RGB 与对齐深度具有相同 K，D 为零。图像 QoS 为 BEST_EFFORT / VOLATILE，CameraInfo 为默认 RELIABLE / VOLATILE；更换驱动后应关闭再开启旧预览订阅，避免沿用旧驱动的 QoS。用 `ros2 topic info -v` 核对。

Gemini 的 frame 前缀为 `gemini305_left_wrist`，独立于旧 RealSense。驱动发布相机 body 与光学帧之间的固定变换。URDF 保留旧 RealSense 外参，并新增 `gemini305_camera_mount_joint`，由 robot_state_publisher 发布 `link6 → gemini305_left_wrist_link`，使用下述 2026-12-09 标定结果。不要额外启动发布同一挂载边的 static publisher。

### 预览分辨率与同步帧率

`gemini_profile` 和 `gemini_fps` 在相机启动时读取。默认使用 `full` 和 30 fps。原始深度均为 640×480，对齐后的深度与彩色图像尺寸一致。

| `gemini_profile` | RGB 与对齐深度 | `gemini_fps` | USB 彩色格式 |
|---|---|---|---|
| `full` | 1280×800 | 30 | YUYV |
| `full` | 1280×800 | 15 | MJPG |
| `preview` | 848×530 | 30 | YUYV |
| `realtime` | 640×480 | 30 | YUYV |

双机并发时若腕部画面延迟较大，可以选择 `realtime`。它直接采集 640×480 的彩色和深度图像，保留彩色去畸变、同步、所选对齐模式和全局时间戳。与 `preview` 相比，需要处理的彩色像素减少约 32%。按 30 fps 计算，ROS 原始 RGB 和对齐深度的合计像素数据量从 67.4 MB/s 降至 46.1 MB/s，不含传输开销。需要保留 16∶10 画幅时可选 `preview` 或 `full`。

先停掉原腕部相机的 launch，再从以下两条命令中选一条启动。

```bash
ros2 launch rebotarm_gazebo left_wrist_camera.launch.py camera_backend:=gemini305 gemini_profile:=realtime
ros2 launch rebotarm_gazebo left_wrist_gemini305.launch.py gemini_profile:=realtime
```

`preview` 和 `realtime` 只支持 30 fps。若同时设置 `gemini_fps:=15`，启动会在创建驱动节点前报错。需要 15 fps 时使用 `gemini_profile:=full gemini_fps:=15`。省略两个参数可恢复默认配置。通用入口只向 Gemini 后端传递这些相机参数。

**切换分辨率后请重新订阅并核对内参。** 检查新发布的 RGB、对齐深度及各自 `CameraInfo` 的宽高，按当前档位读取 K 和 D。宽高比相同也不能跨档使用内参或把两种分辨率的样本混入同一次手眼标定。手眼标定建议使用 `full`，切换档位后如需重新标定，应新建数据集并独立复验。启动参数不修改 URDF 挂载外参。

各档使用 Linux V4L2 后端，ROS 端均发布校正后的 RGB 图像。驱动的彩色帧队列上限显式设为 1（`color_frame_queue_max_frames`）。这一设置只约束该队列，SDK 内部处理、CPU 调度和 DDS 传输仍可能引入延迟。从 LibUVC 迁移到 V4L2 时，先停止旧相机进程，再用 `lsusb -t` 和 `v4l2-ctl --list-devices` 核对该 Gemini 的深度和彩色视频接口已绑定 `uvcvideo`。驱动日志提示 `No v4l device found for port` 时，可在旧相机进程退出后单独重连 Gemini 的 USB，再启动相机。

在 Jetson 分别测量 `/cameras/left_arm/wrist/color/image_raw` 与 `/cameras/left_arm/wrist/aligned_depth_to_color/image_raw` 的实际发布频率。桌面点云预览有独立的帧率配置，检测开启时另受检测处理频率限制。

### 低延迟预览

两个 Gemini 启动入口默认使用 `gemini_low_latency:=true`。除驱动的彩色队列外，启动器为当前子进程创建临时 ament 前缀，将 SDK 的 `PipelineFrameQueueSize` 和 `FrameProcessingBlockQueueSize` 设为 1，限制内部积压。负载过高时允许丢帧，仍要求驱动提供同步的完整帧组。配置缺少对应字段时输出提示并沿用已安装的 SDK 队列。不会写入系统 SDK，也不改变时间拟合队列、标定、去畸变或 D2C 算法。

`full` 档额外加载 `image_transport/wrist_preview`。预览的三个 Topic 使用前缀 `/cameras/left_arm/wrist/preview/`。

| 后缀 | 数据 |
|---|---|
| `color/image_raw` | 320×200 RGB8，BEST_EFFORT，KeepLast(1) |
| `aligned_depth_to_color/image_raw` | 320×200 对齐深度，16UC1，BEST_EFFORT，KeepLast(1) |
| `color/camera_info` | 320×200 CameraInfo，RELIABLE，KeepLast(2) |

驱动内的 C++ 插件从校正后的彩色和对齐深度分别取样。只有对应预览图像有订阅者时才生成该图，每个输出像素 `(x,y)` 对应全幅 `(4x,4y)`。保留原始采集时间、光学帧、编码和字节序，内参 K 与投影 P 的前两行除以 4。订阅者仍需按时间戳配对。仅查看轻量预览时无需把两路全幅图像经 DDS 发给 Bridge。需配套支持预览自动发现的桌面版本。

手眼标定、检测和原图采集继续使用上面的全幅 Topic。用 `ros2 topic info -v` 分别检查原图和预览订阅者。用 `ros2 topic hz` 统计频率会额外订阅图像，评估空闲或仅预览负载时应停止该命令。需要恢复原路径时，先正常结束腕部相机，再执行以下命令。

```bash
ros2 launch rebotarm_gazebo left_wrist_camera.launch.py camera_backend:=gemini305 gemini_low_latency:=false
```

## 高分辨率 UDP 传输缓存

1280×800 RGB 单帧约 3 MB。Jetson 原默认 UDP 接收缓存仅 212992 字节；在 Bridge 使用 UDP Fast DDS 配置时，现场出现 `Udp:RcvbufErrors` 增长和 RGBD 配对超时。部署高分辨率时，先记录旧 sysctl 值，再按 [Orbbec Fast DDS 调优说明](https://orbbec.github.io/OrbbecSDK_ROS2_Docs/source/5_advanced/fastdds_tuning.html) 调整缓存。现场使用有界的 8 MiB 默认值 / 16 MiB 上限：

```ini
# /etc/sysctl.d/60-gemini305-rgbd.conf
net.core.rmem_max=16777216
net.core.rmem_default=8388608
net.core.wmem_max=16777216
net.core.wmem_default=8388608
```

执行 `sudo sysctl -p /etc/sysctl.d/60-gemini305-rgbd.conf` 后，有序重启受影响的 Bridge，使新 socket 使用新缓存。仅改 sysctl 不会扩大已存在的 socket。此配置影响主机新建 socket，按流量实际使用内存；不要把它加到相机 launch 内自动执行。回退时移除此专用配置文件并恢复事先记录的四个值，再重启受影响的接收进程。无需重启电机控制器。

## 手眼标定配置

在手眼标定页新建数据集（不要混入 RealSense 的旧样本），设置：

| 字段 | 值 |
|---|---|
| Mode | eye_in_hand |
| Image / CameraInfo | 上表的 RGB 两个 Topic |
| JointState | `/robot_feedback/joint_states` |
| Base | `base_link` |
| End effector | `link6` |
| Sensor optical frame | `gemini305_left_wrist_color_optical_frame` |
| Camera body frame | `gemini305_left_wrist_link` |

采样只需要采集时刻的 `base_link ← link6` 和新相机的 `body ← optical`，无需事先知道 `link6 ← camera`（这正是待求量）。机器人反馈、TF 新鲜度与静止检查继续生效。

重新确认实体标定板的字典、行列数、方格与标记边长；保持标定板固定且清晰可见，采集多方向旋转/不同位置并留出独立复验姿态。换装后必须重新标定并通过独立复验，再更新安装外参。相机启动本身不执行机器人运动。

加载最新机器人描述并启动相机后，TF 链为 `base_link → … → link6 → gemini305_left_wrist_link → … → gemini305_left_wrist_color_optical_frame`，RGBD 可使用 `base_link` 目标坐标系。相机单独启动而未运行 robot_state_publisher 时，仍只有相机内部 TF，不能用单位变换补齐。

## 已保存的 2026-12-09 标定

本次物理安装使用 PARK 求解，24 个训练样本、6 个独立复验样本。训练最大偏差 3.828 mm / 0.735°，复验最大偏差 2.654 mm / 0.776°，通过 5 mm / 2° 判据。这是标定板姿态一致性结果，不代表外部测量的绝对定位精度。

- `config/calibration/gemini305-handeye-20261209.json`：光学帧解、body 换算、RPY、指标、板参数及采样数据 SHA-256。
- 同目录 `gemini305-samples-20261209.json`：30 点关节、图像时刻 TF、内参、角点及训练/复验用途。原始/标注照片及 HTML 报告保存在采集机的 `~/Desktop/ROS2自动手眼标定-20261209/`，图像相对路径指向该归档的 `run-04/`。
- `urdf/rebotarm.urdf`：新增相机 body 固定关节。所有包含此 URDF 的真机、MoveIt 和模拟描述使用同一外参。原 RealSense 挂载保留；新 Gemini link 仅提供 TF，没有增加未经测量的质量/惯量，动力学负载模型未在本次标定中重新测量。

以上相对路径位于 `rebotarm_gazebo` 包内，随 colcon 安装。URDF 的 `link6 ← camera body` 参数（米、弧度）：

```text
xyz = 0.1017609511623742 -0.01062548502293296 0.0514919750290601
rpy = 0.02315835260574 -1.041213226717338 3.093824299407344
```

换算使用 `T_link6_body = T_link6_optical × inverse(T_body_optical)`；不要把光学帧矩阵直接填进 body 挂载。驱动内部变换沿用采样时的实际 TF。移动相机、支架或改变光学帧定义后，旧结果不再适用。

构建 `rebotarm_gazebo` 后让 robot_state_publisher 重新加载机器人描述。仅有外参变化无需重启电机发送进程；直接话题采集结束后的独立 HOLD 进程应保留。用 `ros2 run tf2_ros tf2_echo link6 gemini305_left_wrist_color_optical_frame` 核对光学帧解，并检查 `base_link` 到相机的链可用。回退时恢复此次修改前的 URDF 并重新加载描述，Gemini 将恢复相机局部 TF；不要复用 RealSense 外参。

## 角点识别说明

12×9 格 ChArUco 板有 88 个内部角点；未识别齐不等于检测失败。低分辨率、小投影面积、模糊、反光或遮挡都会减少可解码的标记及可插值角点。提高分辨率后重新点击“检测标定板”；已经保存的样本截图保持原分辨率，不会自动变清晰。尽量让板子在保持完整可见的前提下占据更大画面，采样前停稳并保持照明均匀。每次采样必须使用该图像分辨率对应的 CameraInfo，不能手动套用旧 K。

### 机器人描述的参数类型

真机 launch 将 xacro 输出显式包装为 `ParameterValue(..., value_type=str)`。
URDF 注释中包含 `名称: 内容` 时也保持完整 XML 字符串，不再触发 YAML 参数推断错误。
仅相机运行时还需启动 `stm32h723_arm.launch.py state_only:=true enable_gripper:=false`
以提供只读关节反馈和 robot_state_publisher；这一路径不会加载 Controller 或使能电机。
