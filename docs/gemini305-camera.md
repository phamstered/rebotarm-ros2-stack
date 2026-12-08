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
ros2 launch rebotarm_gazebo left_wrist_camera.launch.py
```

启动入口默认 `camera_backend:=auto`：USB `2bc5:0840` 选择 Gemini 305；无 Orbbec 时保留 RealSense 路径。检测到不支持的 Orbbec 产品或两厂商设备同时出现时拒绝猜测；可明确指定 `camera_backend:=gemini305` 或 `realsense`，以及 `serial_no:=...`。旧桌面端的一键 RealSense 入口仍调用此相机启动文件，所以能启动 Gemini 305，界面名称暂未改名。相机启动不加载或切换电机控制器。

替换前停止原相机的 launch 进程，避免两个发布者占据同名 Topic；不要批量终止机器人节点。驱动日志可沿用桌面端的 `~/.cache/robot-console/arm-realsense.log`，此文件名不代表实际驱动厂商。

## Topic 与 TF

| 数据 | Topic |
|---|---|
| RGB | `/cameras/left_arm/wrist/color/image_raw` |
| RGB 内参 | `/cameras/left_arm/wrist/color/camera_info` |
| 对齐到 RGB 的深度 | `/cameras/left_arm/wrist/aligned_depth_to_color/image_raw` |
| 对齐深度内参 | `/cameras/left_arm/wrist/aligned_depth_to_color/camera_info` |

配置为 640×480 / 30 fps，启用彩色去畸变、软件 D2C 对齐和帧同步；RGB 输出 `rgb8`，深度 `16UC1`（毫米）。CameraInfo 使用新相机校正后的内参；去畸变后的 RGB 与对齐深度具有相同 K，D 为零。图像 QoS 为 BEST_EFFORT / VOLATILE，CameraInfo 为默认 RELIABLE / VOLATILE；更换驱动后应关闭再开启旧预览订阅，避免沿用旧驱动的 QoS。用 `ros2 topic info -v` 核对。

Gemini 的 frame 前缀为 `gemini305_left_wrist`，独立于旧 RealSense。**不发布旧的 `camera_link → left_arm/wrist_link` 挂载 TF，也不把旧标定外参套到新相机。** 驱动发布新相机 body 与光学帧之间的固定变换。URDF 中旧 `camera_link` 的外参未被修改，也不代表新相机位置。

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

重新确认实体标定板的字典、行列数、方格与标记边长；保持标定板固定且清晰可见，按原标定流程采集多方向旋转/不同位置并留出独立复验姿态。通过复验后再把新的外参写入生产配置。本次驱动部署不执行机器人运动、不自动发布新的手眼结果。

标定前 Robot View 的 RGBD 目标坐标系可选 `gemini305_left_wrist_color_optical_frame`，仅在相机坐标系内预览。此时选择 `base_link` 不能完成 TF 查找是预期行为，不能用单位变换伪造已标定的机器人安装位置。
