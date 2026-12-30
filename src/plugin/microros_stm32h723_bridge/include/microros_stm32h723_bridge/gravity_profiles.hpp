// SPDX-License-Identifier: MIT
#pragma once

#include <cstdint>

namespace microros_stm32h723_bridge::gravity_identification
{
// Numeric fields retained only in raw trace files for offline analysis.
// These are not drive modes or executable Action inputs.
constexpr uint8_t kManaged = 4;
constexpr uint8_t kManagedWide = 5;
constexpr uint8_t kManagedMeasured = 6;
constexpr uint8_t kManagedPosVel = 7;
constexpr uint8_t kManagedPosVelWide = 8;
constexpr uint8_t kManagedMeasuredJ123 = 9;

enum class Sampling {Strict, RelaxJ13, MeasuredJ123};
constexpr double kMeasuredTolerance = .055;

constexpr bool pos_vel_profile(uint32_t mode)
{
  return mode == kManagedPosVel || mode == kManagedPosVelWide;
}

}  // namespace microros_stm32h723_bridge::gravity_identification
