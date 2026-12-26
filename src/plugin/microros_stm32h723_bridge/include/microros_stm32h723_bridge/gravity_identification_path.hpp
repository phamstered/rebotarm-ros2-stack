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
#include "microros_stm32h723_bridge/identification_range.hpp"
#include "microros_stm32h723_bridge/mit_effort_limits.hpp"

namespace microros_stm32h723_bridge
{
namespace gravity_identification
{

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

inline bool matches_preview(
  uint8_t mode, const std::vector<std::string> & ids, const std::string & expected,
  float max_effort_nm = 0.0F)
{
  if (mode == MODE_FULL_ARM_GRAVITY) {
    return std::find(ids.begin(), ids.end(), "URDF_90") == ids.end();
  }
  if (mode == MODE_EXTENDED_EFFORT) {
    return ids.empty() && max_effort_nm > 10.0F && max_effort_nm <= kIdentificationEffortLimits[0];
  }
  return mode == MODE_URDF_90 && !expected.empty() && ids.size() == 2 &&
         ids[0] == "URDF_90" && ids[1] == expected;
}

// The V1 wire encodes float32. Round inward when a boundary is between floats.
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
  const ArmValues & centers, const ArmValues & amplitudes, const ArmRanges * wide)
{
  constexpr std::array<ArmValues, 12> signs{{
    {+1, +1, +1, +1, +1, +1},
    {-1, +1, +1, -1, +1, -1},
    {+1, -1, +1, +1, -1, +1},
    {-1, -1, +1, -1, -1, -1},
    {+1, +1, -1, +1, +1, -1},
    {-1, +1, -1, -1, +1, +1},
    {+1, -1, -1, +1, -1, -1},
    {-1, -1, -1, -1, -1, +1},
    {+1, +0, +1, -1, +0, +1},
    {-1, +0, -1, +1, +0, -1},
    {+0, +1, +0, +1, -1, +0},
    {+0, -1, +0, -1, +1, +0},
  }};
  std::vector<ArmValues> poses(signs.size());
  for (std::size_t i = 0; i < signs.size(); ++i) {
    for (std::size_t j = 0; j < kArmDof; ++j) {
      if (!wide) {
        poses[i][j] = std::clamp(centers[j] + signs[i][j] * amplitudes[j],
          kSoftLimits[j].lower, kSoftLimits[j].upper);
        continue;
      }
      // The nominal shoulder sign at the larger amplitude would require
      // 12.33 Nm on the supplied model, above the default 10 Nm task limit.
      const double sign = (j == 1 && (i == 4 || i == 5)) ? -1.0 : signs[i][j];
      const auto & range = (*wide)[j];
      const double low = inward(range.lower, INFINITY);
      const double high = inward(range.upper, -INFINITY);
      if (!(low < high)) {throw std::invalid_argument("no representable wide interval");}
      poses[i][j] = sign < 0 ? low : (sign > 0 ? high : (low + high) / 2);
    }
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
  Evaluate evaluate)
{
  if (ranges && (!inside(start, *ranges) || !inside(target, *ranges))) {
    throw std::invalid_argument("wide sweep starts or ends outside the confirmed limits");
  }
  const double count = std::ceil(largest_delta(start, target) / 0.005);
  if (!std::isfinite(count) || count >= std::numeric_limits<int>::max()) {
    throw std::invalid_argument("invalid gravity approach distance");
  }
  const int steps = std::max(1, static_cast<int>(count));
  for (int i = 0; i <= steps; ++i) {
    ArmValues q{};
    for (std::size_t j = 0; j < kArmDof; ++j) {
      q[j] = i == steps ? target[j] : start[j] + (target[j] - start[j]) * i / steps;
    }
    evaluate(q);
  }
}

}  // namespace gravity_identification
}  // namespace microros_stm32h723_bridge
