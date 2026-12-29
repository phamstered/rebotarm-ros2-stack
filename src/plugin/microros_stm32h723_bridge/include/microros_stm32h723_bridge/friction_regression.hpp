// SPDX-License-Identifier: MIT
#pragma once

#include <vector>
#include "microros_stm32h723_bridge/identification_planner.hpp"

namespace microros_stm32h723_bridge::identification
{
struct Plateau
{
  double begin, end, speed;
  size_t band;
};

struct Band
{
  double target{}, speed{}, torque{};
  size_t forward{}, reverse{}, matched{}, count{}, candidates{}, edge{}, unstable{};
};

struct FrictionResult
{
  std::vector<Band> bands;
  double coulomb{}, viscous{}, span{}, rmse{};
  size_t count{};
  bool applicable{};
  std::string message;
};

std::vector<Plateau> plateaus(const Segment & path, unsigned axis);
FrictionResult fit_friction(
  const std::vector<gravity_identification::Reading> & frames,
  const std::vector<Plateau> & windows, unsigned axis, double origin);
}  // namespace microros_stm32h723_bridge::identification
