#pragma once
#include "scheduler.hpp"
#include <cmath>

namespace rebotarm_runtime {
// Invalid builtin_interfaces/Time must fail admission, not throw from an
// executor callback or normalize an invalid nanosecond field into another stamp.
template<class Stamp> int64_t source_ns(const Stamp &time) {
  if (time.sec < 0 || time.nanosec >= 1000000000u) return 0;
  return int64_t(time.sec) * 1000000000LL + time.nanosec;
}

// Require distinct, advancing samples after any restart or mode change.
// Receipt-time freshness alone cannot give old DDS samples a new lifetime.
struct Proof {
  int64_t stamp{};
  unsigned count{};
  Time at{};
  void reset(int64_t after = 0) {
    count = 0;
    stamp = std::max(stamp, after);
  }
  static bool current(int64_t source, int64_t ros_now) {
    return source > 0 && ros_now >= 0 && ros_now - source >= -50000000 &&
           ros_now - source < 500000000;
  }
  void observe(bool valid, int64_t source, int64_t ros_now, Time now) {
    if (!fresh(now)) count = 0;
    if (source <= stamp || !current(source, ros_now)) return reset();
    // Track invalid motion/readback too. Delayed good samples from before it
    // must never be counted towards a new proof.
    stamp = source;
    if (!valid) return reset();
    count = std::min(count + 1, 3u);
    at = now;
  }
  bool fresh(Time now) const {
    return now >= at && now - at < std::chrono::milliseconds(500);
  }
  bool ready(Time now, int64_t ros_now) const {
    return count >= 3 && fresh(now) && current(stamp, ros_now);
  }
};
}  // namespace rebotarm_runtime
