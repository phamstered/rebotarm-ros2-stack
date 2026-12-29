// SPDX-License-Identifier: MIT
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "microros_stm32h723_bridge/gravity_identification_fit.hpp"
#include "microros_stm32h723_bridge/gravity_table.hpp"
#include "microros_stm32h723_bridge/identification_range.hpp"
#include "microros_stm32h723_bridge/mit_effort_limits.hpp"

namespace microros_stm32h723_bridge
{
namespace gravity_identification
{

constexpr ArmValues kCenters{0., -0.70, -0.80, 0., 0., 0.};
constexpr ArmValues kAmplitudes{0.45, 0.40, 0.45, 0.30, 0.25, 0.35};

inline bool matches_table_preset(
  const ArmValues & centers, const ArmValues & amplitudes, bool wide)
{
  // The wide path is derived entirely from validated URDF endpoints.
  // For the standard path the desktop confirms the stock V2 poses.
  return wide || (centers == kCenters && amplitudes == kAmplitudes);
}

using ArmRanges = std::array<identification::Range, kArmDof>;
constexpr ArmRanges kSoftLimits{{
    {-1.2, 1.2}, {-1.6, -0.15}, {-1.8, -0.15}, {-1.0, 1.0}, {-1.0, 1.0}, {-1.5, 1.5}}};

inline ArmRanges wide_ranges(const ArmRanges & limits)
{
  ArmRanges ranges;
  for (std::size_t j = 0; j < kArmDof; ++j) {
    ranges[j] = identification::identification_range(
      limits[j].lower, limits[j].upper, kSoftLimits[j]);
  }
  return ranges;
}

inline std::string preview(const ArmRanges & ranges)
{
  std::string result;
  for (const auto & range : ranges) {
    if (!result.empty()) {result += ",";}
    result += range.preview();
  }
  return result;
}

// The configurable range is the MIT encoding range. The tighter firmware
// feed-forward envelope always applies, including to a custom configuration.
constexpr ArmValues kIdentificationEffortLimits{28.0, 28.0, 28.0, 10.0, 10.0, 10.0};

inline double inward(double value, float toward)
{
  const float rounded = static_cast<float>(value);
  return (toward > 0 ? rounded < value : rounded > value) ?
         std::nextafter(rounded, toward) : rounded;
}

inline double effort_limit(std::size_t axis, double configured, double requested)
{
  return std::min({kIdentificationEffortLimits.at(axis), kMitEffortLimits.at(axis),
      configured, requested});
}

inline double bounded_effort(double value, double limit)
{
  // For example, the nearest float to 6.3 is slightly above the firmware limit.
  const double cap = inward(limit, -INFINITY);
  return std::clamp(value, -cap, cap);
}

inline float wire_position(double value, identification::Range range)
{
  // Keep emergency HOLD at the measured position even if already out of range.
  if (!range.contains(value)) {return static_cast<float>(value);}
  return static_cast<float>(std::clamp(
      value, inward(range.lower, INFINITY), inward(range.upper, -INFINITY)));
}

inline std::vector<ArmValues> gravity_poses(
  const ArmValues & centers, const ArmValues & amplitudes, const ArmRanges * wide,
  std::size_t count = 12)
{
  constexpr std::array<ArmValues, 12> signs{{
    {+1, +1, +1, +1, +1, +1},
    {-1, +1, +1, -1, +1, -1},
    {+1, -1, +0, +1, -1, +1},
    {-1, -1, +0, -1, -1, -1},
    {+1, +1, -1, +1, +1, -1},
    {-1, +1, -1, -1, +1, +1},
    {+1, -1, -1, +1, -1, -1},
    {-1, -1, -1, -1, -1, +1},
    {+1, +0, +1, -1, +0, +1},
    {-1, +0, -1, +1, +0, -1},
    {+0, +1, +0, +1, -1, +0},
    {+0, -1, +0, -1, +1, +0},
  }};
  // V2 keeps the elbow away from the table through poses 3 and 4.
  // The wide route also avoids folding the wrist into the upper arm on
  // entry and keeps shoulder torque below the default 10 Nm on poses 5/6.
  auto pattern = signs;
  if (wide) {
    pattern[0][2] = 0;
    pattern[2] = {+1, 0, -1, -1, -1, +1};
    pattern[4][1] = pattern[5][1] = -1;
  }
  std::vector<ArmValues> poses(pattern.size());
  for (std::size_t i = 0; i < pattern.size(); ++i) {
    for (std::size_t j = 0; j < kArmDof; ++j) {
      const double sign = pattern[i][j];
      if (!wide) {
        poses[i][j] = std::clamp(centers[j] + sign * amplitudes[j],
          kSoftLimits[j].lower, kSoftLimits[j].upper);
        continue;
      }
      const auto & range = (*wide)[j];
      const double low = inward(range.lower, INFINITY);
      const double high = inward(range.upper, -INFINITY);
      if (!(low < high)) {throw std::invalid_argument("no representable wide interval");}
      poses[i][j] = sign < 0 ? low : (sign > 0 ? high : (low + high) / 2);
    }
  }
  // Retain the validated first 12 endpoints. The extension adds distinct
  // configurations selected for information gain in the 10-column gravity
  // basis. Yaw alone carries no gravity information on a level base.
  if (count != 12 && count != 24) {
    throw std::invalid_argument("重力姿态集仅允许 12 或 24 姿");
  }
  if (count == 12) {return poses;}
  constexpr std::array<ArmValues, 12> small_extra{{
    {0, 1, -1, -1, -1, -1},
    {0, 1, -1, -1, 1, -1},
    {0, 1, -1, -1, -1, 1},
    {0, 1, -1, 0, 1, 1},
    {0, 1, -1, -1, 0, -1},
    {0, 1, -1, 0, -1, -1},
    {0, 1, -1, 0, -1, 1},
    {0, -1, 0, 1, 1, -1},
    {0, 1, -1, -1, 0, 1},
    {0, -1, 0, 1, -1, -1},
    {0, -1, 0, 1, 1, 1},
    {0, 1, -1, 0, 1, -1},
  }};
  constexpr std::array<ArmValues, 12> wide_extra{{
    {0, 0.8, -0.8, 0, 0.8, -0.8},
    {0, -0.8, 0, 0.8, 0.8, 0.8},
    {0, 0.8, 0, -0.8, -0.8, 0},
    {0, 0.8, -0.8, 0, -0.8, -0.8},
    {0, 0.8, 0, -0.8, -0.8, -0.8},
    {0, 0.8, -0.8, 0.8, 0.8, -0.8},
    {0, -0.8, -0.8, 0.8, -0.8, 0.8},
    {0, 0.8, -0.8, 0.8, -0.8, 0.8},
    {0, 0, 0, 0.8, -0.8, 0.8},
    {0, 0.8, -0.8, 0, -0.8, 0.8},
    {0, 0.8, 0.8, -0.8, -0.8, 0.8},
    {0, 0, 0.8, -0.8, -0.8, 0.8},
  }};
  for (const auto & direction : wide ? wide_extra : small_extra) {
    ArmValues q{};
    for (std::size_t j = 0; j < kArmDof; ++j) {
      if (wide) {
        const auto lo = inward((*wide)[j].lower, INFINITY);
        const auto hi = inward((*wide)[j].upper, -INFINITY);
        q[j] = (lo + hi) * .5 + direction[j] * ((hi - lo) * .5);
      } else {
        q[j] = std::clamp(centers[j] + direction[j] * amplitudes[j],
          kSoftLimits[j].lower, kSoftLimits[j].upper);
      }
    }
    poses.push_back(q);
  }
  return poses;
}

inline bool inside(const ArmValues & position, const ArmRanges & ranges)
{
  for (std::size_t j = 0; j < kArmDof; ++j) {
    if (!ranges[j].contains(position[j])) {return false;}
  }
  return true;
}

inline double largest_delta(const ArmValues & from, const ArmValues & to)
{
  double delta = 0.0;
  for (std::size_t j = 0; j < kArmDof; ++j) {
    delta = std::max(delta, std::abs(to[j] - from[j]));
  }
  return delta;
}

inline double smooth_fraction(double t) {return t * t * (3.0 - 2.0 * t);}
inline double smooth_rate(double t) {return 6.0 * t * (1.0 - t);}

// Cubic time scaling follows the same straight joint-space segment. Sample
// it in space, including both endpoints. Live commands are checked again.
template<typename Evaluate>
inline void preflight_segment(
  const ArmValues & start, const ArmValues & target, const ArmRanges * ranges,
  Evaluate evaluate, std::size_t destination = 0)
{
  if (ranges && (!inside(start, *ranges) || !inside(target, *ranges))) {
    throw std::invalid_argument("wide sweep starts or ends outside the confirmed limits");
  }
  const double count = std::ceil(largest_delta(start, target) / table::kGridRad);
  if (!std::isfinite(count) || count >= std::numeric_limits<int>::max()) {
    throw std::invalid_argument("invalid gravity approach distance");
  }
  const int steps = std::max(1, static_cast<int>(count));
  for (int i = 0; i <= steps; ++i) {
    ArmValues q{};
    for (std::size_t j = 0; j < kArmDof; ++j) {
      q[j] = i == steps ? target[j] : start[j] + (target[j] - start[j]) * i / steps;
    }
    table::require_clearance(q, table::kPlanMm, destination);
    evaluate(q);
  }
}

}  // namespace gravity_identification
}  // namespace microros_stm32h723_bridge
