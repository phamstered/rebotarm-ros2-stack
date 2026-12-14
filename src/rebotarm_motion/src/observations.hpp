#pragma once
#include <memory>
#include <mutex>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/u_int32_multi_array.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <easy_debug_bridge/clock_sync_core.hpp>
#include <easy_debug_bridge/visual_pick.hpp>
#include <rebotarm_interfaces/msg/tracked_target.hpp>

namespace rebotarm_motion::detail {
using Target = rebotarm_interfaces::msg::TrackedTarget;
using Clock = std::chrono::steady_clock;
namespace core = easy_debug_bridge;

// Only this cache is read from the VisualPick worker. All inputs are local
// ROS samples. A failed identity is latched until an explicit new selection.
class Observations {
 public:
  explicit Observations(rclcpp::Node &node);
  void bind(uint64_t owner, const Target &target);
  void clear();
  core::PickObservation read(uint64_t owner, const std::string &token, uint64_t object);
  core::TcpPose tcp(const std::string &link);

 private:
  void update(const Target &target);
  core::ClockSyncSnapshot synchronized() const;
  rclcpp::Node &node_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  std::mutex mutex_;
  core::ClockSyncMonitor clock_;
  core::FirmwareClockMonitor firmware_;
  uint64_t owner_{}, epoch_{};
  std::optional<Target> latest_;
  Clock::time_point received_{};
  int64_t received_ros_ns_{};
  std::string invalid_;
  rclcpp::Subscription<Target>::SharedPtr targets_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_;
  rclcpp::Subscription<std_msgs::msg::UInt32MultiArray>::SharedPtr diagnostics_;
};
}  // namespace rebotarm_motion::detail
