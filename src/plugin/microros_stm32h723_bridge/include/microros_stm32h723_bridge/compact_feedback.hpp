#ifndef MICROROS_STM32H723_BRIDGE__COMPACT_FEEDBACK_HPP_
#define MICROROS_STM32H723_BRIDGE__COMPACT_FEEDBACK_HPP_

#include <chrono>
#include <cmath>
#include <cstdint>
#include <tuple>

#include "microros_stm32h723_bridge/mit_effort_limits.hpp"
#include "microros_stm32h723_bridge/msg/compact_joint_state.hpp"
#include "microros_stm32h723_bridge/msg/motor_control_status.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace microros_stm32h723_bridge
{

// Single executor. A status is identity evidence only. Neither the compact
// packet nor its last_command_sequence authorizes motion or proves STOP.
class CompactFeedback
{
public:
  using Time = std::chrono::steady_clock::time_point;

  CompactFeedback()
  {
    output_.header.frame_id = "base_link";
    output_.name.assign(kProtocolJointNames.begin(), kProtocolJointNames.end());
    output_.position.resize(kProtocolJointNames.size());
    output_.velocity.resize(kProtocolJointNames.size());
    output_.effort.resize(kProtocolJointNames.size());
  }

  void invalidate() {status_valid_ = false;}

  void observe(const msg::MotorControlStatus & status, Time now)
  {
    // The wire protocol is v4. PROTOCOL_VERSION in the original IDL is v2.
    status_valid_ = status.protocol_version == 4 && status.boot_id != 0 &&
      status.control_epoch != 0 && status.boot_id != retired_boot_ &&
      (status.boot_id != status_boot_ || status.control_epoch >= status_epoch_) &&
      (status.boot_id != boot_ || status.control_epoch >= epoch_);
    if (!status_valid_) {return;}
    status_boot_ = status.boot_id;
    status_epoch_ = status.control_epoch;
    status_time_ = now;
  }

  const sensor_msgs::msg::JointState * decode(const msg::CompactJointState & input, Time now)
  {
    static_assert(std::tuple_size<decltype(input.position)>::value == kProtocolJointNames.size());
    if (!status_valid_ || now < status_time_ || now - status_time_ > std::chrono::milliseconds(500) ||
      input.boot_id != status_boot_ || input.control_epoch != status_epoch_ ||
      input.format_version != msg::CompactJointState::FORMAT_VERSION || input.sequence == 0 ||
      input.valid_joint_mask != 0x7f || input.stamp.sec < 0 || input.stamp.nanosec >= 1000000000U)
    {
      return nullptr;
    }
    const bool reboot = input.boot_id != boot_;
    const bool clock_changed = input.clock_generation != generation_;
    const auto stamp = static_cast<uint64_t>(input.stamp.sec) * 1000000000ULL + input.stamp.nanosec;
    if (!reboot && (!newer(input.sequence, sequence_) ||
      (clock_changed && !newer(input.clock_generation, generation_)) ||
      (!clock_changed && stamp && stamp < last_nonzero_stamp_)))
    {
      return nullptr;
    }
    for (size_t i = 0; i < kProtocolJointNames.size(); ++i) {
      if (input.age_ms[i] > 100 || !std::isfinite(input.position[i]) ||
        !std::isfinite(input.velocity[i]) || !std::isfinite(input.effort[i]))
      {
        return nullptr;
      }
    }

    // Commit the replay guard only after validating all seven axes. A control
    // epoch or XRCE reconnect does not reset the MCU publication sequence.
    if (reboot) {retired_boot_ = boot_;}
    boot_ = input.boot_id;
    epoch_ = input.control_epoch;
    sequence_ = input.sequence;
    generation_ = input.clock_generation;
    if (reboot || clock_changed || stamp) {last_nonzero_stamp_ = stamp;}
    output_.header.stamp = input.stamp;  // Zero remains unsynchronized.
    for (size_t i = 0; i < kProtocolJointNames.size(); ++i) {
      output_.position[i] = input.position[i];
      output_.velocity[i] = input.velocity[i];
      output_.effort[i] = input.effort[i];
    }
    return &output_;
  }

private:
  static bool newer(uint32_t next, uint32_t previous)
  {
    const uint32_t delta = next - previous;
    return delta != 0 && delta < 0x80000000U;
  }

  bool status_valid_{false};
  Time status_time_{};
  uint64_t status_boot_{0}, boot_{0}, retired_boot_{0}, last_nonzero_stamp_{0};
  uint32_t status_epoch_{0}, epoch_{0}, sequence_{0}, generation_{0};
  sensor_msgs::msg::JointState output_;
};

}  // namespace microros_stm32h723_bridge
#endif  // MICROROS_STM32H723_BRIDGE__COMPACT_FEEDBACK_HPP_
