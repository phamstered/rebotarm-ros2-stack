#pragma once
#include <rclcpp/rclcpp.hpp>
#include <functional>
#include <memory>
#include <string>
#include <boost/property_tree/ptree.hpp>

namespace easy_debug_bridge {
class ControllerRegistry;
class TrajectoryDriveRegistry;
// Requests are queued onto the ROS executor. Its mutually-exclusive callback
// group (separate from image/graph callbacks) owns every motion state transition; socket threads never touch ROS goals.
class PositionMotion {
 public:
  using Send = std::function<void(const std::string &)>;
  using Disable = std::function<uint32_t()>;
  explicit PositionMotion(rclcpp::Node &node, const std::string &joint_topic, const std::string &status_topic,
                          std::shared_ptr<ControllerRegistry> controllers, std::shared_ptr<TrajectoryDriveRegistry> drive, Disable disable);
  ~PositionMotion();
  void request(uint64_t owner, const boost::property_tree::ptree &request, Send send, const std::string &admission_error = "");
  // Internal diagnostics only; never registered as a WebSocket operation.
  void diagnostic(uint64_t owner, const std::string &command, const std::string &phase, const std::string &message);
  void disconnected(uint64_t owner);
  bool busy() const;
  bool trajectory_supported() const;
  bool rgb_recovery_ready() const;
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
