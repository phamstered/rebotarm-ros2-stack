#ifndef MICROROS_STM32H723_BRIDGE__MOTOR_MODE_GATE_HPP_
#define MICROROS_STM32H723_BRIDGE__MOTOR_MODE_GATE_HPP_

#include <array>
#include <chrono>
#include <cstdint>

namespace microros_stm32h723_bridge
{

// No ROS dependency: the same admission decisions can be tested on a host.
// Callers serialize access. Seeing a V2 endpoint is sticky for this lifecycle.
class MotorModeGate
{
public:
  using Clock = std::chrono::steady_clock;
  struct Snapshot
  {
    uint8_t protocol_version{0};
    uint64_t boot_id{0};
    uint64_t source_stamp{0};
    uint32_t control_epoch{0};
    uint32_t last_command_sequence{0};
    uint64_t owner_source_id{0};
    uint32_t lease_id{0};
    uint32_t verified_joint_mask{0};
    uint32_t enabled_joint_mask{0};
    uint32_t selected_joint_mask{0};
    uint32_t pos_vel_supported_mask{0};
    std::array<float, 7> position_min{};
    std::array<float, 7> position_max{};
    std::array<float, 7> velocity_limit_max{};
    bool disabled_verified{false};
    std::array<uint8_t, 7> control_modes{};
    bool switching{false};
    uint32_t operation_id{0};
    uint8_t operation_state{0};
    uint8_t mode{0};
    uint16_t fault_code{0};
    uint16_t error_code{0};
    uint32_t rejected_sequence{0};
    uint16_t reject_code{0};
  };

  void discovered() {observed_ = true;}

  bool command_sequence(uint32_t & sequence) const
  {
    if (snapshot_.boot_id == 0) {return false;}
    sequence = snapshot_.last_command_sequence;
    return true;
  }

  // Returns true on a boot change. The caller terminates an active lifecycle.
  bool observe(const Snapshot & next, Clock::time_point now)
  {
    observed_ = true;
    const bool reboot = next.boot_id != 0 && snapshot_.boot_id != 0 &&
      next.boot_id != snapshot_.boot_id;
    if (identity_exhausted_) {return false;}
    for (std::size_t index = 0; index < retired_count_; ++index) {
      if (next.boot_id == retired_boots_[index]) {return false;}
    }
    // Version 3 adds explicit drive recovery without changing this status layout.
    if ((next.protocol_version != 2 && next.protocol_version != 3 && next.protocol_version != 4) || next.boot_id == 0 || next.source_stamp == 0 ||
      next.control_epoch == 0 || next.operation_state > 4)
    {
      valid_ = false;
      return reboot;
    }
    if (!reboot && next.boot_id == snapshot_.boot_id &&
      next.source_stamp <= snapshot_.source_stamp)
    {
      return false;  // Replays never extend source freshness.
    }
    if (!reboot && next.boot_id == snapshot_.boot_id &&
      next.control_epoch < snapshot_.control_epoch)
    {
      valid_ = false;
      return false;  // Keep the epoch high-water mark after a rollback.
    }
    if (reboot) {
      if (retired_count_ == retired_boots_.size()) {
        valid_ = false;
        identity_exhausted_ = true;
        return true;  // Reconstruct the hardware instance before another boot.
      }
      retired_boots_[retired_count_++] = snapshot_.boot_id;
    }
    valid_ = true;
    snapshot_ = next;
    received_at_ = now;
    return reboot;
  }

  // Legacy MIT checks only its required joints. Managed MIT must additionally
  // match the activation identity, with all seven drives verified as MIT.
  const char * mit_rejection(
    uint32_t required_mask, bool require_v2, Clock::time_point now,
    std::chrono::milliseconds timeout, bool managed = false, uint64_t boot = 0,
    uint32_t epoch = 0) const
  {
    if (!observed_ && !managed && !require_v2) {return nullptr;}
    if (!valid_) {return "invalid or missing MotorControlStatus";}
    if (now < received_at_ || now - received_at_ >= timeout) {return "stale MotorControlStatus";}
    if (snapshot_.fault_code == 8) {return "CAN_TX";}
    if (snapshot_.fault_code == 11) {return "COMMAND_LOSS_LATCHED";}
    if (snapshot_.fault_code) {return "firmware fault";}
    if (snapshot_.error_code) {return "firmware operation error";}
    if (snapshot_.switching || snapshot_.operation_state == 1) {return "drive switching";}
    if (snapshot_.owner_source_id) {return "unexpected owner_source_id";}
    if (snapshot_.lease_id) {return "unexpected lease_id";}
    if (!required_mask || (required_mask & ~0x7fU)) {return "invalid joint mask";}
    if (managed) {
      if (snapshot_.protocol_version < 4) {return "protocol 4 required";}
      if (snapshot_.boot_id != boot) {return "boot_id changed";}
      if (snapshot_.control_epoch != epoch) {return "control_epoch changed";}
      if (snapshot_.enabled_joint_mask & ~required_mask) {return "unexpected enabled joint";}
    }
    const auto verify = managed ? 0x7fU : required_mask;
    if ((snapshot_.verified_joint_mask & verify) != verify) {return "unverified joint";}
    for (std::size_t index = 0; index < snapshot_.control_modes.size(); ++index) {
      if ((verify & (1U << index)) && snapshot_.control_modes[index] != 1) {
        return "drive mode mismatch";
      }
    }
    return nullptr;
  }

  bool allows_mit(
    uint32_t required_mask, bool require_v2, Clock::time_point now,
    std::chrono::milliseconds timeout) const
  {
    return !mit_rejection(required_mask, require_v2, now, timeout);
  }

  int64_t age_ms(Clock::time_point now) const
  {
    if (!valid_ || now < received_at_) {return -1;}
    return std::chrono::duration_cast<std::chrono::milliseconds>(now - received_at_).count();
  }

  // Readback only; it neither acquires permission nor refreshes the lease.
  bool fresh_snapshot(Snapshot & result, Clock::time_point now,
    std::chrono::milliseconds timeout) const
  {
    if (!valid_ || now < received_at_ || now - received_at_ >= timeout) {return false;}
    result = snapshot_;
    return true;
  }

  // One source of truth for both admission and the first fault diagnostic.
  // Static strings keep the success path allocation-free.
  const char * pos_vel_rejection(
    uint32_t mask, uint64_t source, uint32_t lease, uint64_t boot, uint32_t epoch,
    Clock::time_point now, std::chrono::milliseconds timeout) const
  {
    if (!source || !lease || !boot || !epoch || !mask || (mask & ~0x7fU)) {
      return "invalid local drive identity or mask";
    }
    if (!valid_) {return "invalid or missing MotorControlStatus";}
    if (now < received_at_ || now - received_at_ >= timeout) {return "stale MotorControlStatus";}
    if (snapshot_.boot_id != boot) {return "boot_id changed";}
    if (snapshot_.control_epoch != epoch) {return "control_epoch changed";}
    if (snapshot_.fault_code) {return "firmware fault";}
    if (snapshot_.error_code) {return "firmware operation error";}
    if (snapshot_.switching || snapshot_.operation_state == 1) {return "drive switching";}
    if (snapshot_.owner_source_id != source) {return "owner_source_id changed";}
    if (!snapshot_.lease_id) {return "lease revoked";}
    if (snapshot_.lease_id != lease) {return "lease_id changed";}
    if (snapshot_.selected_joint_mask != mask) {return "selected_joint_mask changed";}
    if ((snapshot_.verified_joint_mask & mask) != mask) {return "unverified joint";}
    if ((snapshot_.pos_vel_supported_mask & mask) != mask) {return "unsupported POS_VEL joint";}
    if (snapshot_.enabled_joint_mask & ~mask) {return "unexpected enabled joint";}
    for (std::size_t i = 0; i < 7; ++i) {
      if ((mask & (1U << i)) && snapshot_.control_modes[i] != 2) {return "drive mode mismatch";}
    }
    return nullptr;
  }

  bool allows_pos_vel(
    uint32_t mask, uint64_t source, uint32_t lease, uint64_t boot, uint32_t epoch,
    Clock::time_point now, std::chrono::milliseconds timeout) const
  {
    return !pos_vel_rejection(mask, source, lease, boot, epoch, now, timeout);
  }

  bool confirms_disable(
    uint32_t first_sequence, uint32_t last_sent_sequence,
    Clock::time_point now, std::chrono::milliseconds timeout) const
  {
    if (!observed_) {return true;}  // Legacy lifecycle keeps its existing proof.
    return valid_ && now >= received_at_ && now - received_at_ < timeout &&
      snapshot_.mode == 3 && snapshot_.enabled_joint_mask == 0 && snapshot_.disabled_verified &&
      static_cast<int32_t>(snapshot_.last_command_sequence - first_sequence) >= 0 &&
      static_cast<int32_t>(last_sent_sequence - snapshot_.last_command_sequence) >= 0;
  }

private:
  Snapshot snapshot_;
  Clock::time_point received_at_{};
  bool observed_{false};
  bool valid_{false};
  std::array<uint64_t, 16> retired_boots_{};
  std::size_t retired_count_{0};
  bool identity_exhausted_{false};
};

}  // namespace microros_stm32h723_bridge
#endif
