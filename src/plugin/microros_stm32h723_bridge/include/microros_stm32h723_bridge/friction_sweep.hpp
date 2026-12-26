// SPDX-License-Identifier: MIT
#pragma once

#include <cmath>
#include <stdexcept>
#include <vector>

#include "microros_stm32h723_bridge/identification_range.hpp"

#define REBOTARM_HAS_WIDE_IDENTIFICATION 1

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
inline std::vector<SweepPoint> sweep_between(double center, double low, double high)
{
  constexpr double ramp = 0.4;
  std::vector<SweepPoint> points{{0.5, center, 0.0}};
  const auto move = [&](double target, double speed) {
      const double start = points.back().position;
      const double time = points.back().time_s;
      if (target == start) {return;}
      // A short approach to the low end must not reverse the time order
      // of the two ramp knots. Reduce just the approach/return speed.
      const double velocity = std::copysign(
        std::min(speed, std::abs(target - start) / (2.0 * ramp)), target - start);
      const double travel = (target - start) / velocity;
      points.push_back({time + ramp, start + velocity * ramp / 2, velocity});
      points.push_back({time + travel, target - velocity * ramp / 2, velocity});
      points.push_back({time + travel + ramp, target, 0.0});
      points.push_back({time + travel + ramp + 0.3, target, 0.0});
    };
  move(low, 0.08);
  for (double speed : {0.08, 0.16}) {
    move(high, speed);
    move(low, speed);
  }
  move(center, 0.08);
  return points;
}

}  // namespace detail

// A bounded single-axis experiment for the ROS joint trajectory controller.
// Cubic Hermite interpolation of these knots yields constant acceleration
// ramps and genuinely constant velocity measurement intervals. The caller
// must still verify all six axes, the measured seed and the full spline.
inline std::vector<SweepPoint> friction_sweep(double center, double lower, double upper)
{
  constexpr double radius = 0.12;
  constexpr double margin = 0.01;
  if (!std::isfinite(center) || !std::isfinite(lower) || !std::isfinite(upper) ||
    center - radius < lower + margin || center + radius > upper - margin)
  {
    throw std::invalid_argument("摩擦辨识需距两侧限位各至少 0.13 rad");
  }
  return detail::sweep_between(center, center - radius, center + radius);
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
