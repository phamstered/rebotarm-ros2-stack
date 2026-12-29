// SPDX-License-Identifier: MIT
// Pure validation and measurement helpers (no ROS types).
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numeric>
#include <string>
#include <vector>

#include "microros_stm32h723_bridge/gravity_identification_constants.hpp"

namespace microros_stm32h723_bridge
{
namespace gravity_identification
{

constexpr std::size_t kArmDof = 6;

inline uint32_t resolve_joint_mask(uint32_t joint_mask)
{
  return joint_mask == 0U ? DEFAULT_JOINT_MASK : (joint_mask & DEFAULT_JOINT_MASK);
}

inline bool joint_active(uint32_t mask, std::size_t index)
{
  return index < kArmDof && ((mask >> index) & 1U) != 0U;
}

using ArmValues = std::array<double, kArmDof>;

inline bool decode_state(
  const std::vector<std::string> & joints, const std::vector<std::string> & names,
  const std::vector<double> & positions, const std::vector<double> & velocities,
  const std::vector<double> & efforts, ArmValues & position, ArmValues & velocity,
  ArmValues & effort, double & gripper)
{
  if (joints.size() != kArmDof || names.size() != positions.size() ||
    names.size() != velocities.size() || names.size() != efforts.size())
  {
    return false;
  }
  gripper = std::numeric_limits<double>::quiet_NaN();
  uint32_t found = 0;
  for (std::size_t i = 0; i < names.size(); ++i) {
    if (!std::isfinite(static_cast<float>(positions[i])) ||
      !std::isfinite(static_cast<float>(velocities[i])) ||
      !std::isfinite(static_cast<float>(efforts[i])))
    {
      return false;
    }
    if (names[i] == "gripper_finger_left_joint") {
      if (std::isfinite(gripper)) {return false;}
      gripper = positions[i];
      continue;
    }
    const auto it = std::find(joints.begin(), joints.end(), names[i]);
    if (it == joints.end()) {continue;}
    const auto j = static_cast<std::size_t>(it - joints.begin());
    if (joint_active(found, j)) {return false;}
    found |= 1U << j;
    position[j] = positions[i];
    velocity[j] = velocities[i];
    effort[j] = efforts[i];
  }
  return found == DEFAULT_JOINT_MASK;
}

inline bool stationary(
  const ArmValues & position, const ArmValues & reference, const ArmValues & velocity,
  double velocity_limit, double drift_limit)
{
  for (std::size_t j = 0; j < kArmDof; ++j) {
    if (!(std::abs(velocity[j]) <= velocity_limit) ||
      !(std::abs(position[j] - reference[j]) <= drift_limit))
    {
      return false;
    }
  }
  return true;
}

inline bool fresh_stamp(int64_t stamp, int64_t now, double max_age_s)
{
  return stamp > 0 && now > 0 && stamp - now <= 50000000 &&
         static_cast<double>(now - stamp) < max_age_s * 1e9;
}

inline double median(std::vector<double> values)
{
  if (values.empty()) {return std::numeric_limits<double>::quiet_NaN();}
  std::sort(values.begin(), values.end());
  const auto mid = values.size() / 2;
  return values.size() % 2 ? values[mid] : 0.5 * values[mid] + 0.5 * values[mid - 1];
}

}  // namespace gravity_identification
}  // namespace microros_stm32h723_bridge
