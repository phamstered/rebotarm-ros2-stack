// SPDX-License-Identifier: MIT
#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include "microros_stm32h723_bridge/gravity_regressor.hpp"

namespace microros_stm32h723_bridge
{

struct CompensationGains
{
  std::vector<double> beta = std::vector<double>(gravity_identification::kParameterCount, 0.);
  bool learned{};
  std::vector<double> coulomb;
  std::vector<double> viscous;
  std::vector<bool> enabled;

  bool valid(std::size_t count) const
  {
    if (count == 0 || beta.size() != gravity_identification::kParameterCount ||
      !std::all_of(beta.begin(), beta.end(), [](double v) {return std::isfinite(v);}) ||
      (learned && std::none_of(beta.begin(), beta.end(), [](double v) {return v != 0.;})) ||
      coulomb.size() != count || viscous.size() != count || enabled.size() != count)
    {
      return false;
    }
    for (std::size_t i = 0; i < count; ++i) {
      if (!std::isfinite(coulomb[i]) || coulomb[i] < 0.0 ||
        !std::isfinite(viscous[i]) || viscous[i] < 0.0)
      {
        return false;
      }
    }
    return true;
  }

  // Compare the original arrays inside the same transaction as the new ones.
  // This also detects edits made by a legacy single-parameter client.
  bool matches_gravity(const std::vector<double> & expected) const
  {
    return expected.size() == 1 + beta.size() && expected.front() == double(learned) &&
           std::equal(beta.begin(), beta.end(), expected.begin() + 1);
  }

  bool matches_friction(const std::vector<double> & expected) const
  {
    return expected.size() == coulomb.size() + viscous.size() + enabled.size() &&
           std::equal(coulomb.begin(), coulomb.end(), expected.begin()) &&
           std::equal(viscous.begin(), viscous.end(), expected.begin() + coulomb.size()) &&
           std::equal(enabled.begin(), enabled.end(), expected.end() - enabled.size());
  }
};

// Gains validated at configuration/commit. Velocity is measured, not commanded.
// The positive sign offsets the opposing torque; taper both terms near reversal.
inline std::optional<double> compensation_effort(
  const CompensationGains & gains, std::size_t i, double model, double velocity, double limit)
{
  constexpr double deadband = 0.02;  // rad/s
  constexpr double full_speed = 0.08;  // rad/s
  constexpr double friction_limit = 0.3;  // N*m, independent of the total MIT cap
  if (!std::isfinite(velocity) || !std::isfinite(limit) || limit < 0.0) {return std::nullopt;}
  double demand = model;
  const double speed = std::abs(velocity);
  if (gains.enabled[i] && speed > deadband) {
    const double t = std::min(1.0, (speed - deadband) / (full_speed - deadband));
    const double taper = t * t * (3.0 - 2.0 * t);
    const double friction = gains.coulomb[i] + gains.viscous[i] * speed;
    if (!std::isfinite(friction)) {return std::nullopt;}
    demand += std::copysign(taper * std::min(friction, friction_limit), velocity);
  }
  if (!std::isfinite(demand)) {return std::nullopt;}
  return std::clamp(demand, -limit, limit);
}

}  // namespace microros_stm32h723_bridge
