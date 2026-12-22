#include "microros_stm32h723_bridge/micro_ros_system.hpp"

#include <cmath>
#include <limits>
#include <random>

namespace microros_stm32h723_bridge
{

// Lifecycle thread only. The ROS executor keeps receiving status and explicit
// disable requests; no feedback/mode mutex is held while waiting for a service.
bool MicroRosSystem::activate_managed_drive()
{
  using Clock = std::chrono::steady_clock;
  using Status = MotorModeGate::Snapshot;
  using Request = srv::MotorControl::Request;
  const auto started = Clock::now();
  const auto deadline = started + drive_activation_timeout_;
  const char * stage = "preflight";
  Clock::time_point acquire_requested{};
  auto fail = [this, started, &stage](const std::string & reason) {
      RCLCPP_ERROR(node_->get_logger(), "Drive activation refused: drive=%s stage=%s elapsed_ms=%ld reason=%s; no motion started",
        pos_vel_drive_ ? "POS_VEL" : "MIT", stage,
        static_cast<long>(std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - started).count()),
        reason.c_str());
      return false;
    };
  auto snapshot = [this](Status & status) {
      std::lock_guard<std::mutex> lock(motor_control_mutex_);
      return motor_mode_gate_.fresh_snapshot(status, Clock::now(), motor_control_status_timeout_);
    };
  auto paused = [this, deadline]() {
      std::unique_lock<std::mutex> lock(motor_control_mutex_);
      motor_control_cv_.wait_until(lock, std::min(deadline, Clock::now() + std::chrono::milliseconds(10)));
    };
  auto cancelled = [this, deadline]() {
      return disable_requested_.load() || !rclcpp::ok() || Clock::now() >= deadline;
    };

  Status initial;
  auto feedback_ready = [this]() {
      std::lock_guard<std::mutex> lock(feedback_mutex_);
      return feedback_.valid && required_joints_active_.load() &&
             Clock::now() - feedback_.received_at <= state_timeout_;
    };
  // DDS subscriptions match independently. MotorControlStatus can arrive before
  // JointState/HardwareStatus when controller_manager immediately activates us.
  // Wait within the same bounded deadline before issuing any configuration.
  while (!cancelled() && !(snapshot(initial) && feedback_ready())) {paused();}
  if (cancelled()) {return fail("cancelled or missing fresh firmware/joint feedback");}
  if (initial.protocol_version < 4 || !configured_joint_mask_ ||
    initial.mode != msg::HardwareStatus::MODE_DISABLE || !initial.disabled_verified ||
    initial.enabled_joint_mask || initial.switching || initial.operation_state == 1 ||
    initial.lease_id || initial.fault_code || !initial.last_command_sequence ||
    initial.control_epoch == std::numeric_limits<uint32_t>::max())
  {
    return fail("requires protocol 4, explicit fresh DISABLE proof, no lease/fault/pending operation");
  }
  // Firmware MIT admission is global even when the command mask is partial.
  // Do not silently reconfigure joints outside this hardware instance.
  if (!pos_vel_drive_) {
    for (std::size_t i = 0; i < kJointCount; ++i) {
      if (!(configured_joint_mask_ & (1U << i)) &&
        (initial.control_modes[i] != 1 || !(initial.verified_joint_mask & (1U << i))))
      {
        return fail("unselected joints must already have verified MIT configuration");
      }
    }
  } else if ((initial.pos_vel_supported_mask & configured_joint_mask_) != configured_joint_mask_) {
    return fail("POS_VEL is not qualified on every selected joint");
  }
  // Preflight measured holding targets before taking a short-lived lease.
  {
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    if (!feedback_.valid || !required_joints_active_.load() ||
      Clock::now() - feedback_.received_at > state_timeout_) {
      return fail("fresh feedback from every selected joint is required");
    }
    TrajectoryDrive::Values seed;
    std::string seed_error;
    if (!TrajectoryDrive::initial_targets(configured_joint_mask_, feedback_.position,
      lower_limits_, upper_limits_, seed, seed_error)) {return fail(seed_error);}
    if (pos_vel_drive_) {
      if (!TrajectoryDrive::fit_measured_pos_vel(configured_joint_mask_, seed, position_scales_,
        position_offsets_, lower_limits_, upper_limits_, initial, seed_error)) {return fail(seed_error);}
      Status capability = initial;
      for (const auto i : configured_protocol_indices_) {capability.control_modes[i] = 2;}
      capability.verified_joint_mask |= configured_joint_mask_;
      TrajectoryDrive::Values zero{}, speed{};
      for (const auto i : configured_protocol_indices_) {
        speed[i] = pos_vel_raw_speed_cap_ * std::abs(position_scales_[i]);
      }
      TrajectoryDrive::PosVelFrame encoded;
      std::string error;
      if (!TrajectoryDrive::encode_pos_vel(configured_joint_mask_, seed, zero, zero,
        position_scales_, position_offsets_, lower_limits_, upper_limits_, speed,
        capability, encoded, error)) {return fail(error);}
    }
  }
  while (!cancelled() && !motor_control_client_->service_is_ready()) {paused();}
  if (cancelled()) {return fail("MotorControl service unavailable or activation cancelled");}

  uint64_t source;
  try {
    std::random_device random;
    source = (static_cast<uint64_t>(random()) << 32) | random();
  } catch (const std::exception & error) {return fail(error.what());}
  if (!source || source == initial.owner_source_id) {return fail("could not allocate a new source identity");}

  // Source IDs distinguish controller lifecycles. Request IDs are monotonic
  // within one source and never recycled for retries with different fields.
  auto transact = [&](uint8_t action, uint32_t operation, const Status & before, Status & after) {
      auto request = std::make_shared<Request>();
      request->action = action;
      request->operation_id = operation;
      request->boot_id = initial.boot_id;
      request->expected_control_epoch = before.control_epoch;
      request->source_id = source;
      request->active_joint_mask = configured_joint_mask_;
      request->control_mode = pos_vel_drive_ ? 2 : 1;
      request->disable_sequence = initial.last_command_sequence;
      stage = action == Request::CONFIGURE ? "CONFIGURE" :
        (action == Request::ACQUIRE ? "ACQUIRE" : "RELEASE");
      if (action == Request::ACQUIRE) {acquire_requested = Clock::now();}
      auto pending = motor_control_client_->async_send_request(request);
      while (!cancelled() && pending.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
        paused();
      }
      if (cancelled()) {
        motor_control_client_->remove_pending_request(pending);
        return fail("MotorControl response timed out or activation cancelled");
      }
      const auto response = pending.get();
      if (!response->accepted || response->error_code || response->operation_id != operation ||
        response->control_epoch != before.control_epoch ||
        (action == Request::ACQUIRE ? response->lease_id == 0 : response->lease_id != 0)) {
        return fail("MotorControl rejected request or returned mismatched identity (error=" +
          std::to_string(response->error_code) + ")");
      }
      const auto expected_epoch = before.control_epoch + (action == Request::CONFIGURE ? 1U : 0U);
      while (!cancelled()) {
        Status next;
        if (!snapshot(next)) {paused(); continue;}
        if (next.boot_id != initial.boot_id || next.control_epoch > expected_epoch ||
          next.last_command_sequence != initial.last_command_sequence ||
          next.mode != msg::HardwareStatus::MODE_DISABLE || next.enabled_joint_mask ||
          !next.disabled_verified || next.fault_code) {
          return fail("shutdown proof, firmware identity or command sequence changed during activation");
        }
        if (next.source_stamp > before.source_stamp && next.operation_id == operation &&
          next.control_epoch == expected_epoch && !next.switching) {
          if (next.operation_state != 2 || next.error_code) {
            return fail("firmware operation did not complete successfully");
          }
          if (action == Request::RELEASE) {
            if (next.owner_source_id || next.lease_id || next.selected_joint_mask) {
              return fail("MIT ownership release is not confirmed");
            }
          } else if (next.owner_source_id != source || next.selected_joint_mask != configured_joint_mask_ ||
            next.lease_id != response->lease_id) {
            return fail("owner, lease or selected mask mismatch: owner_matches=" +
              std::to_string(next.owner_source_id == source) + " expected_lease=" +
              std::to_string(response->lease_id) + " lease=" + std::to_string(next.lease_id) +
              " expected_mask=" + std::to_string(configured_joint_mask_) +
              " selected=" + std::to_string(next.selected_joint_mask));
          }
          const uint32_t verify_mask = pos_vel_drive_ ? configured_joint_mask_ : 0x7fU;
          if ((next.verified_joint_mask & verify_mask) != verify_mask) {
            return fail("drive readback is not verified");
          }
          for (std::size_t i = 0; i < kJointCount; ++i) {
            if ((verify_mask & (1U << i)) && next.control_modes[i] != request->control_mode) {
              return fail("actual drive readback differs from requested mode");
            }
          }
          after = next;
          return true;
        }
        // A failure/cancel may end CONFIGURE without a usable new epoch.
        if (next.source_stamp > before.source_stamp && next.operation_id == operation &&
          (next.operation_state == 3 || next.operation_state == 4)) {
          return fail("firmware configuration failed or was cancelled");
        }
        paused();
      }
      return fail("firmware readback timed out or activation cancelled");
    };

  Status configured, admitted;
  if (!transact(Request::CONFIGURE, 1, initial, configured) ||
    !transact(pos_vel_drive_ ? Request::ACQUIRE : Request::RELEASE, 2, configured, admitted)) {
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(motor_control_mutex_);
    if (disable_requested_.load()) {return fail("activation cancelled by explicit DISABLE");}
    drive_source_id_ = source;
    drive_boot_id_ = admitted.boot_id;
    drive_epoch_ = admitted.control_epoch;
    drive_lease_id_ = admitted.lease_id;
    acquire_requested_at_ = acquire_requested;
    publish_timing_ = {};
    first_hold_sequence_ = 0;
    first_hold_ack_ = false;
  }
  RCLCPP_INFO(node_->get_logger(),
    "Drive %s verified, mask=0x%02x epoch=%u lease=%u sequence=%u; initializing measured target",
    pos_vel_drive_ ? "POS_VEL" : "MIT", configured_joint_mask_, admitted.control_epoch, admitted.lease_id, admitted.last_command_sequence);
  return true;
}

}  // namespace microros_stm32h723_bridge
