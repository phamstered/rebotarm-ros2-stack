// SPDX-License-Identifier: MIT
#pragma once

#include <cmath>
#include <stdexcept>
#include <vector>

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

// A bounded single-axis experiment for the ROS joint trajectory controller.
// Cubic Hermite interpolation of these knots yields constant acceleration
// ramps and genuinely constant velocity measurement intervals. The caller
// must still verify all six axes, the measured seed and the full spline.
inline std::vector<SweepPoint> friction_sweep(double center, double lower, double upper)
{
  constexpr double radius = 0.12;
  constexpr double margin = 0.01;
  constexpr double ramp = 0.4;
  if (!std::isfinite(center) || !std::isfinite(lower) || !std::isfinite(upper) ||
    center - radius < lower + margin || center + radius > upper - margin)
  {
    throw std::invalid_argument("摩擦辨识需距两侧限位各至少 0.13 rad");
  }
  std::vector<SweepPoint> points{{0.5, center, 0.0}};
  const auto move = [&](double target, double speed) {
      const double start = points.back().position;
      const double time = points.back().time_s;
      const double velocity = std::copysign(speed, target - start);
      const double travel = (target - start) / velocity;
      points.push_back({time + ramp, start + velocity * ramp / 2, velocity});
      points.push_back({time + travel, target - velocity * ramp / 2, velocity});
      points.push_back({time + travel + ramp, target, 0.0});
      points.push_back({time + travel + ramp + 0.3, target, 0.0});
    };
  move(center - radius, 0.08);
  for (double speed : {0.08, 0.16}) {
    move(center + radius, speed);
    move(center - radius, speed);
  }
  move(center, 0.08);
  return points;
}

}  // namespace identification
}  // namespace microros_stm32h723_bridge
