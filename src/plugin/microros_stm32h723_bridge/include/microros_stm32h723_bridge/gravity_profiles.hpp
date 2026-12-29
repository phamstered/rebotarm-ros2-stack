// SPDX-License-Identifier: MIT
#pragma once

#include <cstdint>

namespace microros_stm32h723_bridge::gravity_identification
{
// Different goal values keep old servers and requests on their original paths.
// This header also marks support for these profiles in the installed overlay.
constexpr uint8_t kManaged = 4;
constexpr uint8_t kManagedWide = 5;
constexpr uint8_t kManagedMeasured = 6;
constexpr uint8_t kManagedPosVel = 7;
constexpr uint8_t kManagedPosVelWide = 8;
constexpr double kMeasuredTolerance = .055;

constexpr bool pos_vel_profile(uint32_t mode)
{
  return mode == kManagedPosVel || mode == kManagedPosVelWide;
}

constexpr bool wide_profile(uint32_t mode)
{
  return mode == kManagedWide || mode == kManagedPosVelWide;
}

constexpr const char * standard_tag(uint32_t mode)
{
  return mode == kManagedMeasured ? "STANDARD_12_J13_V1" : "STANDARD_12_V1";
}
}  // namespace microros_stm32h723_bridge::gravity_identification
