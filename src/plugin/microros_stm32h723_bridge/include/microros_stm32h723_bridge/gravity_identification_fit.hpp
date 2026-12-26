// SPDX-License-Identifier: MIT
// Pure fitting / mask helpers for /StartGravityID (no ROS types).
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

struct LinearFit
{
  bool valid{false};
  double slope{1.0};
  double intercept{0.0};
  double rmse{0.0};
  double span{0.0};
  std::size_t used{0};
};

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

// Each point represents one complete pose. Seed with repeated medians so an
// outlier cannot pull the first least-squares line toward itself.
inline LinearFit linear_fit(
  const std::vector<double> & x, const std::vector<double> & y, double minimum_span)
{
  LinearFit fit;
  if (x.size() != y.size() || x.size() < 4 ||
    !std::isfinite(minimum_span) || minimum_span <= 0.0)
  {
    return fit;
  }
  for (std::size_t i = 0; i < x.size(); ++i) {
    if (!std::isfinite(x[i]) || !std::isfinite(y[i])) {return fit;}
  }
  const auto limits = std::minmax_element(x.begin(), x.end());
  fit.span = *limits.second - *limits.first;
  if (!std::isfinite(fit.span) || fit.span < minimum_span) {return fit;}
  std::vector<double> slopes;
  for (std::size_t i = 0; i < x.size(); ++i) {
    std::vector<double> local;
    for (std::size_t j = 0; j < x.size(); ++j) {
      if (std::abs(x[j] - x[i]) >= 0.1 * fit.span) {
        local.push_back((y[j] - y[i]) / (x[j] - x[i]));
      }
    }
    if (!local.empty()) {slopes.push_back(median(local));}
  }
  const double initial_slope = median(slopes);
  std::vector<double> residuals;
  for (std::size_t i = 0; i < x.size(); ++i) {
    residuals.push_back(y[i] - initial_slope * x[i]);
  }
  const double center = median(residuals);
  for (auto & r : residuals) {r = std::abs(r - center);}
  const double cutoff_nm = std::max(0.02, 3.5 * 1.4826 * median(residuals));
  std::vector<double> model, measured;
  for (std::size_t i = 0; i < x.size(); ++i) {
    if (residuals[i] <= cutoff_nm) {
      model.push_back(x[i]);
      measured.push_back(y[i]);
    }
  }
  fit.used = model.size();
  if (fit.used < 4 || fit.used * 2 <= x.size()) {return fit;}
  const auto kept = std::minmax_element(model.begin(), model.end());
  fit.span = *kept.second - *kept.first;
  if (fit.span < minimum_span) {return fit;}
  const double mean_x = std::accumulate(model.begin(), model.end(), 0.0) / fit.used;
  const double mean_y = std::accumulate(measured.begin(), measured.end(), 0.0) / fit.used;
  double denominator = 0.0;
  double numerator = 0.0;
  for (std::size_t i = 0; i < fit.used; ++i) {
    const double centered_x = model[i] - mean_x;
    denominator += centered_x * centered_x;
    numerator += centered_x * (measured[i] - mean_y);
  }
  if (!std::isfinite(denominator) || denominator <= std::numeric_limits<double>::epsilon()) {
    return fit;
  }
  fit.slope = numerator / denominator;
  fit.intercept = mean_y - fit.slope * mean_x;
  double squared_error = 0.0;
  for (std::size_t i = 0; i < fit.used; ++i) {
    const double residual = measured[i] - (fit.slope * model[i] + fit.intercept);
    squared_error += residual * residual;
  }
  fit.rmse = std::sqrt(squared_error / fit.used);
  fit.valid = fit.slope > 0.0 && std::isfinite(static_cast<float>(fit.slope)) &&
    std::isfinite(static_cast<float>(fit.intercept)) && std::isfinite(static_cast<float>(fit.rmse));
  return fit;
}

struct JointFitResult
{
  std::vector<double> gravity_scales;
  std::vector<double> torque_biases_nm;
  std::vector<double> rmse_per_joint;
  double rmse_total{0.0};
  std::string message;
  bool success{false};
};

// samples_model[j][pose], samples_meas[j][pose] for active joints only.
inline JointFitResult fit_per_joint(
  uint32_t joint_mask,
  const std::vector<std::vector<double>> & samples_model,
  const std::vector<std::vector<double>> & samples_meas,
  double minimum_span,
  const std::vector<double> & prior_scales,
  const std::vector<double> & prior_biases)
{
  JointFitResult result;
  result.gravity_scales = prior_scales.size() == kArmDof ?
    prior_scales : std::vector<double>(kArmDof, 1.0);
  result.torque_biases_nm = prior_biases.size() == kArmDof ?
    prior_biases : std::vector<double>(kArmDof, 0.0);
  result.rmse_per_joint.assign(kArmDof, 0.0);

  if (samples_model.size() != kArmDof || samples_meas.size() != kArmDof) {
    result.message = "internal sample buffers must be length 6";
    return result;
  }

  const uint32_t mask = resolve_joint_mask(joint_mask);
  double total_sq = 0.0;
  std::size_t total_count = 0;
  std::size_t fitted = 0;
  std::string failed;
  std::size_t dropped = 0;

  for (std::size_t j = 0; j < kArmDof; ++j) {
    if (!joint_active(mask, j)) {
      continue;
    }
    const auto fit = linear_fit(samples_model[j], samples_meas[j], minimum_span);
    if (!fit.valid) {
      failed += " J" + std::to_string(j + 1);
      result.rmse_per_joint[j] =
        std::numeric_limits<double>::quiet_NaN();
      continue;
    }
    result.gravity_scales[j] = fit.slope;
    result.torque_biases_nm[j] = fit.intercept;
    result.rmse_per_joint[j] = fit.rmse;
    ++fitted;
    dropped += samples_model[j].size() - fit.used;
    total_sq += fit.rmse * fit.rmse * fit.used;
    total_count += fit.used;
  }

  result.rmse_total = total_count ? std::sqrt(total_sq / total_count) : 0.0;
  result.success = fitted > 0 && failed.empty();
  result.message = result.success ?
    ("fitted " + std::to_string(fitted) + " joints; rejected joint-pose samples: " +
    std::to_string(dropped)) :
    ("unobservable or non-positive gravity scale:" + failed);
  return result;
}

}  // namespace gravity_identification
}  // namespace microros_stm32h723_bridge
