#ifndef MICROROS_STM32H723_BRIDGE__MICRO_ROS_SYSTEM_HPP_
#define MICROROS_STM32H723_BRIDGE__MICRO_ROS_SYSTEM_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "microros_stm32h723_bridge/identification_manager.hpp"
#include "microros_stm32h723_bridge/control_timing.hpp"
#include "microros_stm32h723_bridge/msg/hardware_status.hpp"
#include "microros_stm32h723_bridge/msg/joint_command.hpp"
#include "microros_stm32h723_bridge/msg/joint_command_v2.hpp"
#include "microros_stm32h723_bridge/msg/joint_command_masked.hpp"
#include "microros_stm32h723_bridge/trajectory_drive.hpp"
#include "microros_stm32h723_bridge/msg/motor_control_status.hpp"
#include "microros_stm32h723_bridge/srv/motor_control.hpp"
#include "microros_stm32h723_bridge/srv/prepare_gravity_release.hpp"
#include "microros_stm32h723_bridge/srv/prepare_trajectory_drive.hpp"
#include "microros_stm32h723_bridge/motor_mode_gate.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace microros_stm32h723_bridge
{

class MicroRosSystem : public hardware_interface::SystemInterface
{
public:
  static constexpr std::size_t kJointCount = 7;

  ~MicroRosSystem() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State & state) override;
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  friend struct MicroRosSystemTestAccess;

  struct Feedback
  {
    std::array<double, kJointCount> position{};
    std::array<double, kJointCount> velocity{};
    std::array<double, kJointCount> effort{};
    std::chrono::steady_clock::time_point received_at{};
    int64_t source_ns{0};
    bool valid{false};
  };

  struct Gains
  {
    std::array<double, kJointCount> kp{};
    std::array<double, kJointCount> kd{};
  };

  void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr message);
  void status_callback(const msg::HardwareStatus::SharedPtr message);
  void motor_control_callback(const msg::MotorControlStatus::SharedPtr message);
  bool motor_control_ready(const char * inhibit_stage = nullptr);
  bool activate_managed_drive(uint32_t previous_stop);
  bool stopped_session_locked(uint32_t sequence, MotorModeGate::Snapshot & snapshot) const;
  void prepare_gravity_release(
    const std::shared_ptr<srv::PrepareGravityRelease::Request> request,
    std::shared_ptr<srv::PrepareGravityRelease::Response> response);
  bool gravity_reset_proof_locked(
    const srv::PrepareGravityRelease::Request & request, MotorModeGate::Clock::time_point now) const;
  bool gravity_release_allowed_locked(
    const std::vector<std::string> & start, const std::vector<std::string> & stop);
  void prepare_trajectory_drive(
    const std::shared_ptr<srv::PrepareTrajectoryDrive::Request> request,
    std::shared_ptr<srv::PrepareTrajectoryDrive::Response> response);
  bool measured_hold_targets(const TrajectoryDrive::Values & measured,
    TrajectoryDrive::Values & targets, std::string & error);
  bool drive_ready_locked(const char * inhibit_stage = nullptr);
  long acquire_elapsed_ms() const;
  void inhibit_drive_locked(const char * stage, const char * reason, MotorModeGate::Clock::time_point now);
  bool publish_pos_vel(const std::array<double, kJointCount> & targets);
  void inhibit_motion(const char * reason);
  void request_safe_stop(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void report_trajectory_drive(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void request_switch_hold(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void request_hold(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void request_disable(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void stop_executor();
  bool load_gains(const std::string & path);
  bool all_finite(const std::array<double, kJointCount> & values) const;
  bool configured_positions_differ(
    const std::array<double, kJointCount> & lhs,
    const std::array<double, kJointCount> & rhs) const;
  bool configured_joints_at_zero() const;
  const Gains & selected_gains() const;

  std::array<double, kJointCount> state_position_{};
  std::array<double, kJointCount> state_velocity_{};
  std::array<double, kJointCount> state_effort_{};
  std::array<double, kJointCount> command_position_{};
  std::array<double, kJointCount> command_velocity_{};
  std::array<double, kJointCount> command_effort_{};
  std::array<bool, kJointCount> velocity_available_{};
  std::atomic<uint32_t> velocity_claimed_mask_{0U};
  std::atomic<uint32_t> position_claimed_mask_{0U};
  std::atomic<uint32_t> effort_claimed_mask_{0U};
  std::array<double, kJointCount> lower_limits_{};
  std::array<double, kJointCount> upper_limits_{};
  std::array<double, kJointCount> effort_limits_{};
  std::array<double, kJointCount> position_scales_{};
  std::array<double, kJointCount> position_offsets_{};
  std::array<double, kJointCount> return_start_{};
  std::array<double, kJointCount> switch_hold_target_{};
  std::atomic<bool> switch_hold_started_{false};
  std::atomic<bool> gravity_table_hold_{false};
  std::atomic<bool> switch_hold_requested_{false};

  Gains hold_gains_;
  Gains track_gains_;
  Gains return_gains_;
  Gains idle_gains_;

  std::mutex feedback_mutex_;
  std::condition_variable feedback_cv_;
  Feedback feedback_;
  std::mutex status_mutex_;
  msg::HardwareStatus status_;
  bool status_received_{false};  // Guarded by status_mutex_.
  MotorModeGate::Clock::time_point status_received_at_{};
  std::mutex motor_control_mutex_;
  MotorModeGate motor_mode_gate_;
  std::condition_variable motor_control_cv_;
  bool motor_boot_changed_{false};  // Guarded by motor_control_mutex_.

  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Publisher<msg::JointCommand>::SharedPtr command_publisher_;
  rclcpp::Publisher<msg::JointCommandV2>::SharedPtr pos_vel_publisher_;
  rclcpp::Publisher<msg::JointCommandMasked>::SharedPtr masked_mit_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_subscription_;
  rclcpp::Subscription<msg::HardwareStatus>::SharedPtr status_subscription_;
  rclcpp::Subscription<msg::MotorControlStatus>::SharedPtr motor_control_subscription_;
  rclcpp::Client<srv::MotorControl>::SharedPtr motor_control_client_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr safe_stop_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr disable_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr hold_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr switch_hold_service_;
  std::unique_ptr<ControlTiming> control_timing_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr timing_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr trajectory_drive_service_;
  rclcpp::Service<srv::PrepareTrajectoryDrive>::SharedPtr prepare_drive_service_;
  rclcpp::Service<srv::PrepareGravityRelease>::SharedPtr gravity_release_service_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread executor_thread_;

  // Only the single-threaded feedback callback accesses this layout.
  std::vector<std::string> feedback_names_;
  std::array<std::size_t, kJointCount> feedback_indices_{};
  std::vector<std::string> joint_names_;
  std::vector<std::size_t> configured_protocol_indices_;
  std::atomic<uint8_t> command_mode_{msg::JointCommand::MODE_HOLD};
  std::atomic<bool> active_{false};
  std::atomic<bool> activation_in_progress_{false};
  std::atomic<bool> required_joints_active_{false};
  std::atomic<bool> safe_stop_requested_{false};
  std::atomic<bool> disable_requested_{false};
  // Never clear on recovered feedback: only verified deactivation/reactivation.
  // This means no publication, not a claim that firmware HOLD was observed.
  std::atomic<bool> motion_inhibited_{false};
  std::chrono::steady_clock::time_point return_started_at_{};
  std::chrono::milliseconds state_timeout_{100};
  std::chrono::milliseconds activation_timeout_{3000};
  std::chrono::milliseconds drive_activation_timeout_{10000};
  std::chrono::milliseconds return_duration_{3000};
  uint32_t sequence_{0};
  uint32_t disable_sequence_{0};
  std::chrono::steady_clock::time_point managed_disable_sent_at_{};
  uint32_t required_joint_mask_{0x7FU};
  uint32_t configured_joint_mask_{0U};
  bool drag_teaching_{false};
  bool launch_pos_vel_{false};
  std::atomic<bool> pos_vel_drive_{false};
  bool managed_drive_{false};
  std::unique_ptr<identification::IdentificationManager> identification_manager_;
  std::atomic<bool> identification_used_{false};
  int64_t identification_source_ns_{0};
  uint64_t identification_cycle_{0};
  bool identification_busy() const
  {
    return identification_manager_ && identification_manager_->busy();
  }
  bool identification_protected() const
  {
    return identification_used_.load() || identification_busy();
  }
  bool identification_ready(int64_t stamp, identification::Frame * frame = nullptr);
  double pos_vel_raw_speed_cap_{0.2};
  // Guarded by motor_control_mutex_. A cold launch or an explicitly prepared
  // switch grants one activation attempt, even when the transaction fails.
  enum class Rearm {Cold, Blocked, Stopping, Retired, Prepared};
  Rearm rearm_{Rearm::Cold};
  uint32_t prepared_sequence_{0};
  MotorModeGate::Clock::time_point preparation_deadline_{};
  // Only for dropping all claims of an inhibited, superseded gravity session.
  // Guarded by motor_control_mutex_. Never grants activation or a command.
  srv::PrepareGravityRelease::Request gravity_release_{};
  MotorModeGate::Clock::time_point gravity_release_deadline_{};
  std::atomic<bool> session_fault_{false};
  // Established only by the explicit activation transaction, never by readback alone.
  uint64_t drive_source_id_{0};
  uint64_t drive_boot_id_{0};
  uint32_t drive_epoch_{0};
  uint32_t drive_lease_id_{0};
  // Only the inactive write loop publishes this heartbeat. All first-frame
  // fields below it are guarded by motor_control_mutex_.
  std::atomic<uint64_t> inactive_write_cycles_{0};
  std::chrono::steady_clock::time_point acquire_requested_at_{};
  std::chrono::steady_clock::time_point first_mit_ack_deadline_{};
  // Successful managed command publications only. Keep this allocation-free
  // and protected by the existing motor_control_mutex_, never a second lock.
  struct PublishTiming
  {
    MotorModeGate::Clock::time_point last{};
    MotorModeGate::Clock::time_point startup_until{};
    int64_t max_gap_us{0};
    uint32_t gap_end_seq{0};
    uint32_t last_seq{0};

    // Humble can run several overdue write cycles back to back after a
    // blocking lifecycle transition. Keep the first frame, coalesce only
    // subsequent bursts, and never wait on ROS time or sleep in write().
    bool defer_startup(MotorModeGate::Clock::time_point now) const
    {
      return last_seq && now < startup_until && now - last < std::chrono::milliseconds(5);
    }

    void record(MotorModeGate::Clock::time_point now, uint32_t seq)
    {
      if (last_seq) {
        const auto gap = std::chrono::duration_cast<std::chrono::microseconds>(now - last).count();
        if (gap > max_gap_us) {
          max_gap_us = gap;
          gap_end_seq = seq;
        }
      }
      last = now;
      last_seq = seq;
    }
  } publish_timing_;
  uint32_t first_hold_sequence_{0};
  bool first_hold_ack_{false};
  static constexpr double kDefaultZeroTolerance = 0.05;
  double zero_tolerance_{kDefaultZeroTolerance};
  std::string command_topic_{"/stm32/joint_commands"};
  std::string state_topic_{"/stm32/joint_states"};
  std::string status_topic_{"/stm32/status"};
  std::string motor_control_status_topic_{"/stm32/motor_control_status"};
  bool require_motor_control_status_{false};
  std::chrono::milliseconds motor_control_status_timeout_{1000};
};

}  // namespace microros_stm32h723_bridge

#endif  // MICROROS_STM32H723_BRIDGE__MICRO_ROS_SYSTEM_HPP_
