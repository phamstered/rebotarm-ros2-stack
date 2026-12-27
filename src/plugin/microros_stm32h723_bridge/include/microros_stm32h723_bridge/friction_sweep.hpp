// SPDX-License-Identifier: MIT
#pragma once

#include <cmath>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <vector>

#include "microros_stm32h723_bridge/identification_range.hpp"

#define REBOTARM_HAS_WIDE_IDENTIFICATION 1
#define REBOTARM_HAS_DIRECTIONAL_FRICTION 1
#define REBOTARM_HAS_TRIPLE_FRICTION 1

namespace microros_stm32h723_bridge
{
namespace identification
{

struct SweepPoint
{
  double time_s;
  double position;
  double velocity;
};

namespace detail
{
constexpr double friction_radius = 0.12;
constexpr double friction_margin = 0.01;
constexpr double short_end = 0.04;

inline std::vector<SweepPoint> sweep_between(
  double start_position, double first, double second, int rounds = 1,
  std::initializer_list<double> speeds = {0.08, 0.16})
{
  constexpr double ramp = 0.4;
  std::vector<SweepPoint> points{{0.5, start_position, 0.0}};
  const auto move = [&](double target, double speed, bool approach_or_return = false) {
      const double start = points.back().position;
      const double time = points.back().time_s;
      if (target == start) {return;}
      // Slow short transitions only. A one-sided 0.12 rad measurement
      // still has 0.35 s at 0.16 rad/s after both ramps.
      if (approach_or_return) {
        speed = std::min(speed, std::abs(target - start) / (2.0 * ramp));
      }
      const double velocity = std::copysign(speed, target - start);
      const double travel = (target - start) / velocity;
      if (!std::isfinite(travel) || travel <= ramp) {
        throw std::invalid_argument("摩擦辨识轨迹没有可用的匀速段");
      }
      points.push_back({time + ramp, start + velocity * ramp / 2, velocity});
      points.push_back({time + travel, target - velocity * ramp / 2, velocity});
      points.push_back({time + travel + ramp, target, 0.0});
      points.push_back({time + travel + ramp + 0.3, target, 0.0});
    };
  move(first, 0.08, true);
  for (double speed : speeds) {
    for (int i = 0; i < rounds; ++i) {
      move(second, speed);
      move(first, speed);
    }
  }
  move(start_position, 0.08, true);
  return points;
}

}  // namespace detail

// A bounded single-axis experiment for the ROS joint trajectory controller.
// Cubic Hermite interpolation of these knots yields constant acceleration
// ramps and genuinely constant velocity measurement intervals. The caller
// must still verify all six axes, the measured seed and the full spline.
inline std::vector<SweepPoint> friction_sweep(double center, double lower, double upper)
{
  constexpr double radius = detail::friction_radius;
  constexpr double margin = detail::friction_margin;
  if (!std::isfinite(center) || !std::isfinite(lower) || !std::isfinite(upper) ||
    center - radius < lower + margin || center + radius > upper - margin)
  {
    throw std::invalid_argument("摩擦辨识需距两侧限位各至少 0.13 rad");
  }
  return detail::sweep_between(center, center - radius, center + radius);
}

// 0 keeps the original symmetric path. Otherwise the sign is the first
// direction of travel, with the measured start as one end of the sweep.
inline int friction_direction(double start, double lower, double upper)
{
  const Range allowed{lower + detail::friction_margin, upper - detail::friction_margin};
  if (!std::isfinite(start) || !std::isfinite(lower) || !std::isfinite(upper) ||
    allowed.lower <= lower || allowed.upper >= upper || !allowed.contains(start))
  {
    throw std::invalid_argument("摩擦辨识需要有效限位，实测起点须距两侧限位各至少 0.01 rad");
  }
  const bool negative = allowed.contains(start - detail::friction_radius);
  const bool positive = allowed.contains(start + detail::friction_radius);
  if (!negative && !positive) {
    throw std::invalid_argument("摩擦辨识需要至少一个方向可移动 0.12 rad 并留出 0.01 rad 余量");
  }
  return negative && positive ? 0 : (negative ? -1 : 1);
}

inline std::vector<SweepPoint> friction_sweep_directional(
  double start, double lower, double upper, int direction)
{
  if (direction != friction_direction(start, lower, upper)) {
    throw std::invalid_argument("摩擦辨识方向与当前起点不符，请重新预览并确认");
  }
  if (direction == 0) {
    return friction_sweep(start, lower, upper);
  }
  // A one-sided pass is half as long. Repeat both speeds twice, always
  // turning at the start so no extra approach or return segment is needed.
  return detail::sweep_between(start, start, start + direction * detail::friction_radius, 2);
}

// The name binds both the speed schedule and the short endpoint the operator
// previewed. Negative/positive always describe the longer side of the sweep.
inline std::string triple_friction_profile(double start, double lower, double upper)
{
  const int direction = friction_direction(start, lower, upper);
  if (direction == 0) {return "triple_both";}
  const Range allowed{lower + detail::friction_margin, upper - detail::friction_margin};
  const bool offset = allowed.contains(start - direction * detail::short_end);
  if (direction < 0) {return offset ? "triple_negative_offset" : "triple_negative";}
  return offset ? "triple_positive_offset" : "triple_positive";
}

inline std::vector<SweepPoint> friction_sweep_triple(
  double start, double lower, double upper, const std::string & profile)
{
  if (profile != triple_friction_profile(start, lower, upper)) {
    throw std::invalid_argument("三档摩擦辨识路径已变化，请重新预览并确认");
  }
  constexpr double radius = detail::friction_radius;
  if (profile == "triple_both") {
    return detail::sweep_between(start, start - radius, start + radius, 1, {0.08, 0.14, 0.20});
  }
  const int direction = friction_direction(start, lower, upper);
  const bool offset = profile == "triple_negative_offset" || profile == "triple_positive_offset";
  const double first = offset ? start - direction * detail::short_end : start;
  // On the longer offset path the middle plateau can also form a
  // well-separated pair with the fast plateau if slow feedback is noisy.
  const double middle = offset ? 0.09 : 0.11;
  return detail::sweep_between(start, first, start + direction * radius, 2, {0.06, middle, 0.16});
}

inline std::vector<SweepPoint> friction_sweep_wide(
  double center, double lower, double upper, const std::string & preview)
{
  const auto range = identification_range(lower, upper, {lower + 0.01, upper - 0.01});
  if (range.preview() != preview) {
    throw std::invalid_argument("摩擦辨识预览与当前关节限位不一致");
  }
  if (!range.contains(center) || range.upper - range.lower < 0.24) {
    throw std::invalid_argument("摩擦辨识起点须在有效范围内，行程至少 0.24 rad");
  }
  return detail::sweep_between(center, range.lower, range.upper);
}

}  // namespace identification
}  // namespace microros_stm32h723_bridge
