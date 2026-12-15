#ifndef MICROROS_STM32H723_BRIDGE__MIT_EFFORT_LIMITS_HPP_
#define MICROROS_STM32H723_BRIDGE__MIT_EFFORT_LIMITS_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

namespace microros_stm32h723_bridge
{

inline constexpr std::array<const char *, 7> kProtocolJointNames = {
  "joint1", "joint2", "joint3", "joint4", "joint5", "joint6",
  "gripper_finger_left_joint"};

// MIT motor-side feed-forward only (N*m). 90% of DM4340P (27) / DM4310 (7)
// peak torque, neither a continuous rating nor a limit on the motor's PD term.
inline constexpr std::array<double, kProtocolJointNames.size()> kMitEffortLimits = {
  24.3, 24.3, 24.3, 6.3, 6.3, 6.3, 6.3};

// Controller order need not match the wire order. Never widen a user cap or
// enable a zero slot. The gripper is not part of the arm gravity model.
inline bool constrain_arm_effort_limits(
  const std::vector<std::string> & joints, std::vector<double> & limits)
{
  if (joints.size() != limits.size()) {return false;}
  const auto arm_end = kProtocolJointNames.end() - 1;
  for (std::size_t i = 0; i < joints.size(); ++i) {
    const auto joint = std::find(kProtocolJointNames.begin(), arm_end, joints[i]);
    if (joint == arm_end || !std::isfinite(limits[i]) || limits[i] < 0.0) {return false;}
    limits[i] = std::min(limits[i], kMitEffortLimits[joint - kProtocolJointNames.begin()]);
  }
  return true;
}

}  // namespace microros_stm32h723_bridge

#endif  // MICROROS_STM32H723_BRIDGE__MIT_EFFORT_LIMITS_HPP_
