// SPDX-License-Identifier: MIT
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "microros_stm32h723_bridge/gravity_identification_fit.hpp"

namespace microros_stm32h723_bridge::gravity_identification
{
// Static basis of the locked-gripper B601 on a horizontal base. Columns are
// the local X/Y first-moment columns of joints 2..6. Coefficients are base
// parameters (kg m), not the individual links' first moments.
inline constexpr char kBasis[] = "b601-z-xy-j2-j6-v1";
inline constexpr std::size_t kParameterCount = 10;
inline constexpr uint32_t kFitAxes = 0x1e;
using Parameters = std::array<double, kParameterCount>;
using Matrix = std::array<Parameters, kArmDof>;

// Both calls are fixed-storage and suitable for the compensation update.
Matrix regressor(const ArmValues & q) noexcept;
ArmValues predict(const Matrix & matrix, const Parameters & parameters) noexcept;

struct GravityPose
{
  Matrix rows{};
  ArmValues measured{}, nominal{};
  std::size_t samples{};

  // Each joint's row and observation have the same weight. Average the
  // paired measurements in each pose so frame rate cannot weight the fit.
  void add(const ArmValues & q, const ArmValues & torque, const ArmValues & urdf);
};

struct DesignQuality
{
  unsigned rank{};
  double condition{}, worst_fold_condition{};
};

// Inspect target geometries only. No torque or placeholder observations.
DesignQuality design_quality(const std::vector<ArmValues> & poses, uint32_t mask = kFitAxes);

struct GravityResult
{
  Parameters beta{};
  ArmValues rmse{}, held_out{}, baseline{};
  unsigned rank{};
  double condition{}, training_error{}, validation_error{}, baseline_error{};
  double worst_fold_condition{}, peak_held_out{};
  bool applicable{};
  std::string message;
};

// Throws on invalid or rank-deficient data. A valid fit that fails validation
// is retained as a diagnostic report and is never eligible for application.
GravityResult solve_gravity(const std::vector<GravityPose> & poses, uint32_t mask = kFitAxes);
}  // namespace microros_stm32h723_bridge::gravity_identification
