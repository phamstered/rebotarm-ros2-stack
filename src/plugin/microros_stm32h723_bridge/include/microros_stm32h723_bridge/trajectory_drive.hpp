#ifndef MICROROS_STM32H723_BRIDGE__TRAJECTORY_DRIVE_HPP_
#define MICROROS_STM32H723_BRIDGE__TRAJECTORY_DRIVE_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include "microros_stm32h723_bridge/motor_mode_gate.hpp"

namespace microros_stm32h723_bridge
{
// ROS-independent boundary between JTC robot units and POS_VEL motor units.
// A speed cap is NOT signed trajectory velocity. No silently ignored effort,
// unsigned gripper scale, implicit mode switch, or inferred axis selection.
struct TrajectoryDrive
{
  using Values = std::array<double, 7>;
  struct PosVelFrame
  {
    std::array<float, 7> position{};
    std::array<float, 7> velocity_limit{};
  };

  // Normalize only measured startup seeds, never requested trajectory targets.
  // Arm: 0.01 rad; calibrated prismatic gripper: 0.2 mm (robot units).
  static bool initial_targets(uint32_t mask, const Values & measured,
    const Values & lower, const Values & upper, Values & targets, std::string & error)
  {
    targets = {};
    if (!mask || (mask & ~0x7fU)) {error = "invalid startup joint mask"; return false;}
    Values candidate{};
    for (std::size_t i = 0; i < 7; ++i) {
      if (!(mask & (1U << i))) {continue;}
      const double tolerance = i == 6 ? 0.0002 : 0.01;
      if (!std::isfinite(measured[i]) || !std::isfinite(lower[i]) ||
        !std::isfinite(upper[i]) || lower[i] > upper[i] ||
        measured[i] < lower[i] - tolerance || measured[i] > upper[i] + tolerance)
      {
        error = "joint" + std::to_string(i + 1) + " startup position=" +
          std::to_string(measured[i]) + " outside limits [" + std::to_string(lower[i]) +
          ", " + std::to_string(upper[i]) + "]; measurement margin=" + std::to_string(tolerance);
        return false;
      }
      candidate[i] = std::clamp(measured[i], lower[i], upper[i]);
    }
    targets = candidate;
    error.clear();
    return true;
  }

  static bool encode_pos_vel(
    uint32_t mask, const Values & targets, const Values & velocities,
    const Values & efforts, const Values & scales, const Values & offsets,
    const Values & lower, const Values & upper, const Values & speed_caps,
    const MotorModeGate::Snapshot & capabilities, PosVelFrame & frame,
    std::string & error)
  {
    frame = {};
    error.clear();
    if (!mask || (mask & ~0x7fU) ||
      (capabilities.verified_joint_mask & mask) != mask ||
      (capabilities.pos_vel_supported_mask & mask) != mask)
    {
      error = "POS_VEL requires a verified supported joint mask";
      return false;
    }
    PosVelFrame candidate;
    for (std::size_t i = 0; i < 7; ++i) {
      if (!(mask & (1U << i))) {continue;}
      const auto reject = [&](const char * reason) {
          error = "joint" + std::to_string(i + 1) + ": " + reason;
          return false;
        };
      if (capabilities.control_modes[i] != 2) {return reject("drive readback is not POS_VEL");}
      if (!std::isfinite(targets[i]) || !std::isfinite(velocities[i]) ||
        !std::isfinite(efforts[i]) || !std::isfinite(scales[i]) || scales[i] == 0 ||
        !std::isfinite(offsets[i]) || !std::isfinite(lower[i]) ||
        !std::isfinite(upper[i]) || lower[i] > upper[i] ||
        !std::isfinite(speed_caps[i]) || speed_caps[i] <= 0)
      {
        return reject("non-finite or invalid trajectory/configuration value");
      }
      if (efforts[i] != 0) {return reject("POS_VEL does not accept effort/gravity feed-forward");}
      if (targets[i] < lower[i] || targets[i] > upper[i]) {return reject("target outside robot limits");}
      if (std::abs(velocities[i]) > speed_caps[i]) {return reject("trajectory velocity exceeds configured cap");}
      const double raw_position = (targets[i] - offsets[i]) / scales[i];
      const double raw_speed = speed_caps[i] / std::abs(scales[i]);
      const float encoded_position = static_cast<float>(raw_position);
      const float encoded_speed = static_cast<float>(raw_speed);
      const auto min = capabilities.position_min[i], max = capabilities.position_max[i];
      const auto speed_max = capabilities.velocity_limit_max[i];
      if (!std::isfinite(raw_position) || !std::isfinite(raw_speed) ||
        !std::isfinite(encoded_position) || !std::isfinite(encoded_speed) || encoded_speed <= 0 ||
        !std::isfinite(min) || !std::isfinite(max) || min > max ||
        !std::isfinite(speed_max) || speed_max <= 0 ||
        encoded_position < min || encoded_position > max || encoded_speed > speed_max)
      {
        return reject("encoded target/speed outside firmware verified limits");
      }
      candidate.position[i] = encoded_position;
      candidate.velocity_limit[i] = encoded_speed;
    }
    frame = candidate;  // Failed conversion never leaks a partially valid frame.
    return true;
  }
};
}  // namespace microros_stm32h723_bridge
#endif
