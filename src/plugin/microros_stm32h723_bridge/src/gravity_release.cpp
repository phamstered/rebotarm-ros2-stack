// SPDX-License-Identifier: MIT
#include "microros_stm32h723_bridge/micro_ros_system.hpp"

#include <algorithm>
#include <unistd.h>
#include "lifecycle_msgs/msg/state.hpp"

namespace microros_stm32h723_bridge
{
namespace
{
bool fresh_stop_stamps(
  const msg::HardwareStatus & hw, const MotorModeGate::Snapshot & motor, int64_t ros_now)
{
  const auto fresh = [ros_now](int64_t stamp) {
      return stamp > 0 && ros_now - stamp >= -50000000 && ros_now - stamp < 500000000;
    };
  const auto & stamp = hw.header.stamp;
  return stamp.nanosec < 1000000000U &&
         fresh(static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec) &&
         fresh(static_cast<int64_t>(motor.source_stamp));
}
}  // namespace

// The old plugin cannot attribute the new MCU's DISABLE to its own write loop.
// Bind the external receipt to both identities and the frozen motion sequence.
// Both status_mutex_ and motor_control_mutex_ are held by the caller.
bool MicroRosSystem::gravity_reset_proof_locked(
  const srv::PrepareGravityRelease::Request & request, MotorModeGate::Clock::time_point now) const
{
  const auto timeout = std::min(motor_control_status_timeout_, std::chrono::milliseconds(500));
  MotorModeGate::Snapshot current;
  if (!managed_drive_ || !gravity_identification_active() || pos_vel_drive_ != launch_pos_vel_ ||
    !active_.load() || !motion_inhibited_.load() || activation_in_progress_.load() ||
    rearm_ != Rearm::Blocked || !first_hold_ack_ || !drive_boot_id_ || !drive_epoch_ ||
    (launch_pos_vel_ ? (!drive_lease_id_ || !drive_source_id_) : drive_lease_id_ != 0) ||
    configured_joint_mask_ != 0x7fU || position_claimed_mask_ != 0x7fU ||
    velocity_claimed_mask_ != 0x7fU || effort_claimed_mask_ != (launch_pos_vel_ ? 0U : 0x3fU) ||
    request.manager_pid != static_cast<uint64_t>(::getpid()) ||
    request.previous_boot_id != drive_boot_id_ || request.previous_control_epoch != drive_epoch_ ||
    !request.last_publish_seq || request.last_publish_seq != publish_timing_.last_seq ||
    !request.boot_id || request.boot_id == drive_boot_id_ || !request.control_epoch ||
    !request.disable_sequence || !status_received_ || now < status_received_at_ ||
    now - status_received_at_ >= timeout || status_.active_joint_mask != 0x7fU ||
    status_.mode != msg::HardwareStatus::MODE_DISABLE || status_.fault_code ||
    status_.last_command_sequence != request.disable_sequence ||
    !motor_mode_gate_.fresh_snapshot(current, now, timeout))
  {
    return false;
  }
  return fresh_stop_stamps(status_, current, node_->now().nanoseconds()) &&
         current.protocol_version == 4 && current.boot_id == request.boot_id &&
         current.control_epoch == request.control_epoch &&
         current.last_command_sequence == request.disable_sequence &&
         current.mode == msg::HardwareStatus::MODE_DISABLE && current.disabled_verified &&
         current.verified_joint_mask == 0x7fU && !current.enabled_joint_mask &&
         !current.lease_id && !current.owner_source_id && !current.selected_joint_mask &&
         !current.switching && (current.operation_state == 0 || current.operation_state == 2) &&
         !current.fault_code && !current.error_code && !current.reject_code;
}

void MicroRosSystem::prepare_gravity_release(
  const std::shared_ptr<srv::PrepareGravityRelease::Request> request,
  std::shared_ptr<srv::PrepareGravityRelease::Response> response)
{
  std::scoped_lock lock(status_mutex_, motor_control_mutex_);
  gravity_release_deadline_ = {};
  const auto now = MotorModeGate::Clock::now();
  response->success = gravity_reset_proof_locked(*request, now);
  if (!response->success) {
    response->message = "Gravity release requires a retired identification group and matching new-boot DISABLE";
    return;
  }
  gravity_release_ = *request;
  gravity_release_deadline_ = now + std::chrono::seconds(2);
  response->message = "Only the complete inactive gravity group may release interfaces";
}

bool MicroRosSystem::gravity_release_allowed_locked(
  const std::vector<std::string> & start, const std::vector<std::string> & stop)
{
  const auto now = MotorModeGate::Clock::now();
  const auto timeout = std::min(motor_control_status_timeout_, std::chrono::milliseconds(500));
  MotorModeGate::Snapshot current;
  if (!start.empty() || !motor_mode_gate_.fresh_snapshot(current, now, timeout)) {
    return false;
  }
  if (current.boot_id == drive_boot_id_) {
    // safe_stop reaches DISABLE through write(), without calling the direct
    // disable service. A RETURN request alone is never evidence of shutdown.
    if ((!disable_requested_.load() && !safe_stop_requested_.load()) ||
      command_mode_.load() != msg::JointCommand::MODE_DISABLE || !disable_sequence_ ||
      !status_received_ || now < status_received_at_ || now - status_received_at_ >= timeout ||
      !fresh_stop_stamps(status_, current, node_->now().nanoseconds()) ||
      status_.fault_code || status_.mode != msg::HardwareStatus::MODE_DISABLE ||
      status_.active_joint_mask != 0x7fU || !status_.last_command_sequence ||
      status_.last_command_sequence != current.last_command_sequence ||
      current.protocol_version != 4 || current.control_epoch != drive_epoch_ ||
      current.verified_joint_mask != 0x7fU || current.fault_code || current.error_code ||
      current.switching || current.operation_state == 1 || current.lease_id ||
      current.owner_source_id != (launch_pos_vel_ ? drive_source_id_ : 0) ||
      // V2 DISABLE revokes the lease but retains the owner and selected axes.
      (launch_pos_vel_ && (!drive_source_id_ || !drive_lease_id_ ||
      current.selected_joint_mask != 0x7fU || current.pos_vel_supported_mask != 0x7fU ||
      current.operation_state != 2 || current.reject_code ||
      !std::all_of(current.control_modes.begin(), current.control_modes.end(),
      [](auto mode) {return mode == msg::JointCommandV2::CONTROL_POS_VEL;}))) ||
      !motor_mode_gate_.confirms_disable(disable_sequence_, sequence_, now, timeout))
    {
      return false;
    }
  } else if (now >= gravity_release_deadline_ ||
    get_state().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE ||
    !gravity_reset_proof_locked(gravity_release_, now))
  {
    return false;
  }
  // Called by both prepare and perform. Never admit a new claim or a partial
  // release. Only the MIT arm additionally owns six effort interfaces.
  if (pos_vel_drive_ != launch_pos_vel_ ||
    position_claimed_mask_ != 0x7fU || velocity_claimed_mask_ != 0x7fU ||
    effort_claimed_mask_ != (launch_pos_vel_ ? 0U : 0x3fU) || joint_names_.size() != kJointCount ||
    stop.size() != 2 * kJointCount + (launch_pos_vel_ ? 0 : 6))
  {
    return false;
  }
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const auto has = [&](const char * suffix) {
        return std::count(stop.begin(), stop.end(), joint_names_[i] + suffix) == 1;
      };
    if (!has("/position") || !has("/velocity") ||
      (!launch_pos_vel_ && configured_protocol_indices_[i] != 6 && !has("/effort")))
    {
      return false;
    }
  }
  return true;
}
}  // namespace microros_stm32h723_bridge
