#pragma once

#include <chrono>
#include <deque>
#include <memory>
#include <optional>
#include <string>

#include <easy_debug_bridge/clock_sync_core.hpp>
#include <easy_debug_bridge/rgb_target.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace rebotarm_perception {

namespace core = easy_debug_bridge;
using Clock = std::chrono::steady_clock;
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using Time = builtin_interfaces::msg::Time;

int64_t stamp(const Time &time);
void check_config(const std::string &objects, const std::string &pick);

struct Capture {
  Image::ConstSharedPtr rgb;
  Image::ConstSharedPtr depth;
  Info::ConstSharedPtr info;
  Clock::time_point claimed;
  int64_t oldest_ns() const;
  core::RgbTargetFrame prepare(const geometry_msgs::msg::Transform &tf, int64_t now_ns,
                               uint64_t generation, int width, int height) const;
};

// Bounded, single-consumer, source-ordered. Capture data is retained by shared pointer.
class CaptureQueue {
 public:
  void add(Image::ConstSharedPtr image, bool color);
  void add(Info::ConstSharedPtr info);
  std::optional<Capture> take(int64_t now_ns, Clock::time_point steady, bool tracking);

 private:
  std::deque<Image::ConstSharedPtr> rgb_, depth_;
  std::deque<Info::ConstSharedPtr> info_;
  int64_t consumed_rgb_ = 0, consumed_depth_ = 0;
};
}  // namespace rebotarm_perception
