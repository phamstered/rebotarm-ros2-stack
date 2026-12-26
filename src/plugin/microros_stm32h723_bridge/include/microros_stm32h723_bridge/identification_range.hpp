// SPDX-License-Identifier: MIT
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace microros_stm32h723_bridge
{
namespace identification
{

struct Range
{
  double lower;
  double upper;

  bool contains(double value) const {return value >= lower && value <= upper;}

  std::string preview() const
  {
    // Match the desktop's Math.round, including negative half-microradians.
    const auto encode = [](double angle) {
        const double scaled = std::floor(angle * 1e6 + 0.5);
        if (!std::isfinite(scaled) || std::abs(scaled) > 9007199254740991.0) {
          throw std::invalid_argument("关节限位超出预览编码范围");
        }
        return std::to_string(static_cast<int64_t>(scaled));
      };
    return encode(lower) + ":" + encode(upper);
  }
};

inline Range identification_range(double lower, double upper, Range soft)
{
  const double inset = (upper - lower) * 0.05;
  if (!std::isfinite(inset) || inset <= 0.0 ||
    !std::isfinite(soft.lower) || !std::isfinite(soft.upper))
  {
    throw std::invalid_argument("需要有效的 URDF 关节限位");
  }
  const Range range{std::max(lower + inset, soft.lower), std::min(upper - inset, soft.upper)};
  if (!(range.upper > range.lower)) {
    throw std::invalid_argument("URDF 中间 90% 与软限位没有可用交集");
  }
  return range;
}

}  // namespace identification
}  // namespace microros_stm32h723_bridge
