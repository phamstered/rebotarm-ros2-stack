#include "microros_stm32h723_bridge/micro_ros_system.hpp"
#include "microros_stm32h723_bridge/gravity_trace.hpp"
#include "microros_stm32h723_bridge/gravity_table.hpp"
#include "microros_stm32h723_bridge/mit_effort_limits.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <sstream>
#include <iomanip>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <unistd.h>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "yaml-cpp/yaml.h"

namespace microros_stm32h723_bridge
{
namespace
{

static_assert(MicroRosSystem::kJointCount == kMitEffortLimits.size());

double parameter_or(
  const hardware_interface::HardwareInfo & info, const std::string & key, double fallback)
{
  const auto item = info.hardware_parameters.find(key);
  return item == info.hardware_parameters.end() ? fallback : std::stod(item->second);
}

std::string parameter_or(
  const hardware_interface::HardwareInfo & info, const std::string & key,
  const std::string & fallback)
{
  const auto item = info.hardware_parameters.find(key);
  return item == info.hardware_parameters.end() ? fallback : item->second;
}

}  // namespace

MicroRosSystem::~MicroRosSystem()
{
  stop_executor();
}

hardware_interface::CallbackReturn MicroRosSystem::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (info_.joints.empty() || info_.joints.size() > kJointCount) {
    RCLCPP_ERROR(
      rclcpp::get_logger("MicroRosSystem"), "Expected 1 to 7 joints, got %zu",
      info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }

  try {
    position_scales_.fill(1.0);
    position_offsets_.fill(0.0);
    position_scales_[kJointCount - 1] = parameter_or(
      info_, "gripper_position_scale", 1.0);
    position_offsets_[kJointCount - 1] = parameter_or(
      info_, "gripper_position_offset", 0.0);
    if (std::abs(position_scales_[kJointCount - 1]) < 1e-12) {
      throw std::runtime_error("gripper_position_scale must be non-zero");
    }
    joint_names_.reserve(info_.joints.size());
    configured_protocol_indices_.reserve(info_.joints.size());
    for (const auto & joint : info_.joints) {
      const auto protocol_item = std::find_if(
        kProtocolJointNames.begin(), kProtocolJointNames.end(),
        [&joint](const char * name) {return joint.name == name;});
      if (protocol_item == kProtocolJointNames.end()) {
        throw std::runtime_error("joint is not part of the fixed STM32 protocol: " + joint.name);
      }
      const auto protocol_index = static_cast<std::size_t>(
        std::distance(kProtocolJointNames.begin(), protocol_item));
      const uint32_t protocol_bit = 1U << protocol_index;
      if ((configured_joint_mask_ & protocol_bit) != 0U) {
        throw std::runtime_error("duplicate hardware joint: " + joint.name);
      }
      if ((joint.command_interfaces.size() != 2 && joint.command_interfaces.size() != 3) ||
        joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION ||
        joint.command_interfaces[1].name != hardware_interface::HW_IF_EFFORT ||
        (joint.command_interfaces.size() == 3 &&
        joint.command_interfaces[2].name != hardware_interface::HW_IF_VELOCITY))
      {
        throw std::runtime_error(
                "command interface order must be position, effort, optional velocity");
      }
      velocity_available_[protocol_index] = joint.command_interfaces.size() == 3;
      if (joint.state_interfaces.size() != 3) {
        throw std::runtime_error("each joint must export position, velocity and effort state interfaces");
      }
      const std::array<std::string, 3> expected_states = {
        hardware_interface::HW_IF_POSITION,
        hardware_interface::HW_IF_VELOCITY,
        hardware_interface::HW_IF_EFFORT};
      for (std::size_t state_index = 0; state_index < expected_states.size(); ++state_index) {
        if (joint.state_interfaces[state_index].name != expected_states[state_index]) {
          throw std::runtime_error("state interface order must be position, velocity, effort");
        }
      }
      joint_names_.push_back(joint.name);
      configured_protocol_indices_.push_back(protocol_index);
      configured_joint_mask_ |= protocol_bit;
      lower_limits_[protocol_index] = std::stod(joint.command_interfaces[0].min);
      upper_limits_[protocol_index] = std::stod(joint.command_interfaces[0].max);
    }

    command_topic_ = parameter_or(info_, "command_topic", command_topic_);
    state_topic_ = parameter_or(info_, "state_topic", state_topic_);
    status_topic_ = parameter_or(info_, "status_topic", status_topic_);
    const auto separator = command_topic_.find_last_of('/');
    const auto parent = separator == std::string::npos ? std::string{} :
      command_topic_.substr(0, separator);
    motor_control_status_topic_ = parameter_or(
      info_, "motor_control_status_topic", parent + "/motor_control_status");
    const auto require_mode = parameter_or(info_, "require_motor_control_status", "false");
    if (require_mode != "true" && require_mode != "false") {
      throw std::runtime_error("require_motor_control_status must be true or false");
    }
    require_motor_control_status_ = require_mode == "true";
    const auto trajectory_drive = parameter_or(info_, "trajectory_drive_mode", "legacy");
    if (trajectory_drive != "legacy" && trajectory_drive != "MIT" && trajectory_drive != "POS_VEL") {
      throw std::runtime_error("trajectory_drive_mode must be legacy, MIT or POS_VEL");
    }
    managed_drive_ = trajectory_drive != "legacy";
    if (parameter_or(info_, "identification", "none") != "none") {
      throw std::runtime_error("Identification presets were removed. Use ordinary managed JTC and /identification");
    }
    launch_pos_vel_ = trajectory_drive == "POS_VEL";
    pos_vel_drive_.store(launch_pos_vel_);
    if (managed_drive_) {require_motor_control_status_ = true;}
    const double drive_timeout = parameter_or(info_, "drive_activation_timeout_ms", 10000.0);
    if (!std::isfinite(drive_timeout) || drive_timeout < 100 || drive_timeout > 30000) {
      throw std::runtime_error("drive_activation_timeout_ms must be within 100..30000");
    }
    drive_activation_timeout_ = std::chrono::milliseconds(static_cast<int64_t>(drive_timeout));
    pos_vel_raw_speed_cap_ = parameter_or(info_, "pos_vel_velocity_limit", 0.2);
    if (!std::isfinite(pos_vel_raw_speed_cap_) || pos_vel_raw_speed_cap_ <= 0) {
      throw std::runtime_error("pos_vel_velocity_limit must be positive and finite (motor rad/s)");
    }
    const double mode_timeout = parameter_or(info_, "motor_control_status_timeout_ms", 1000.0);
    if (!std::isfinite(mode_timeout) || mode_timeout < 1 || mode_timeout > 1000) {
      throw std::runtime_error("motor_control_status_timeout_ms must be within 1..1000");
    }
    motor_control_status_timeout_ = std::chrono::milliseconds(static_cast<int64_t>(mode_timeout));
    state_timeout_ = std::chrono::milliseconds(
      static_cast<int64_t>(parameter_or(info_, "state_timeout_ms", 100.0)));
    activation_timeout_ = std::chrono::milliseconds(
      static_cast<int64_t>(parameter_or(info_, "activation_timeout_ms", 3000.0)));
    return_duration_ = std::chrono::milliseconds(
      static_cast<int64_t>(parameter_or(info_, "return_duration_ms", 3000.0)));
    required_joint_mask_ = static_cast<uint32_t>(
      std::stoul(parameter_or(info_, "required_joint_mask", "0x7f"), nullptr, 0));
    if (required_joint_mask_ != configured_joint_mask_) {
      throw std::runtime_error(
              "required_joint_mask must exactly match joints exported by ros2_control");
    }
    zero_tolerance_ = parameter_or(info_, "zero_tolerance", kDefaultZeroTolerance);

    if (!load_gains(parameter_or(info_, "gains_file", ""))) {
      throw std::runtime_error("failed to load MIT gains");
    }

    drag_teaching_ = parameter_or(info_, "drag_teaching", "false") == "true";
    if (drag_teaching_ && managed_drive_) {
      throw std::runtime_error("trajectory drive management cannot be used for drag teaching");
    }
    if (drag_teaching_) {
      if (configured_joint_mask_ != 0x7fU) {
        throw std::runtime_error("drag teaching requires all six joints and calibrated gripper");
      }
      for (const auto * gains : {&hold_gains_, &track_gains_, &return_gains_, &idle_gains_}) {
        for (std::size_t i = 0; i < 6; ++i) {
          if (gains->kp[i] != 0.0 || !(gains->kd[i] > 0.0)) {
            throw std::runtime_error("drag teaching requires zero arm stiffness and positive damping");
          }
        }
        if (gains->kp[6] != 0.0 || gains->kd[6] != 0.0) {
          throw std::runtime_error("manual teaching requires zero gripper stiffness and damping");
        }
      }
      if (effort_limits_[6] != 0.0) {
        throw std::runtime_error("manual teaching requires zero gripper effort limit");
      }
    }
    node_ = std::make_shared<rclcpp::Node>("microros_stm32h723_hardware");
    const auto timing = std::getenv("REBOTARM_CONTROL_TIMING");
    if (timing && std::string(timing) == "1") {
      control_timing_ = std::make_unique<ControlTiming>();
      timing_service_ = node_->create_service<std_srvs::srv::Trigger>(
        "~/control_timing",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          response->message = control_timing_->json();
          response->success = true;
        });
    }
    rcl_interfaces::msg::ParameterDescriptor teaching_descriptor;
    teaching_descriptor.read_only = true;
    node_->declare_parameter("trajectory_drive_mode", trajectory_drive, teaching_descriptor);
    node_->declare_parameter("pos_vel_velocity_limit", pos_vel_raw_speed_cap_, teaching_descriptor);
    node_->declare_parameter("configured_joint_mask", static_cast<int64_t>(configured_joint_mask_), teaching_descriptor);
    node_->declare_parameter("drag_teaching", drag_teaching_, teaching_descriptor);
    node_->declare_parameter("manual_teaching_gripper", drag_teaching_, teaching_descriptor);
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    command_publisher_ = node_->create_publisher<msg::JointCommand>(command_topic_, qos);
    pos_vel_publisher_ = node_->create_publisher<msg::JointCommandV2>(command_topic_ + "_v2", qos);
    masked_mit_publisher_ = node_->create_publisher<msg::JointCommandMasked>(command_topic_ + "_masked", qos);
    state_subscription_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      state_topic_, qos, std::bind(&MicroRosSystem::joint_state_callback, this, std::placeholders::_1));
    status_subscription_ = node_->create_subscription<msg::HardwareStatus>(
      status_topic_, qos, std::bind(&MicroRosSystem::status_callback, this, std::placeholders::_1));
    motor_control_subscription_ = node_->create_subscription<msg::MotorControlStatus>(
      motor_control_status_topic_, qos,
      std::bind(&MicroRosSystem::motor_control_callback, this, std::placeholders::_1));
    motor_control_client_ = node_->create_client<srv::MotorControl>(
      parameter_or(info_, "motor_control_service", parent + "/motor_control"));
    safe_stop_service_ = node_->create_service<std_srvs::srv::Trigger>(
      "~/safe_stop",
      std::bind(&MicroRosSystem::request_safe_stop, this, std::placeholders::_1, std::placeholders::_2));
    trajectory_drive_service_ = node_->create_service<std_srvs::srv::Trigger>(
      "~/trajectory_drive_status",
      std::bind(&MicroRosSystem::report_trajectory_drive, this, std::placeholders::_1, std::placeholders::_2));
    if (managed_drive_) {
      prepare_drive_service_ = node_->create_service<srv::PrepareTrajectoryDrive>(
        "~/prepare_trajectory_drive",
        std::bind(&MicroRosSystem::prepare_trajectory_drive, this, std::placeholders::_1, std::placeholders::_2));
      if (configured_joint_mask_ == 0x7fU) {
        identification_manager_ = std::make_unique<identification::IdentificationManager>();
        gravity_release_service_ = node_->create_service<srv::PrepareGravityRelease>(
          "~/prepare_gravity_release",
          std::bind(&MicroRosSystem::prepare_gravity_release, this, std::placeholders::_1, std::placeholders::_2));
      }
    }
    switch_hold_service_ = node_->create_service<std_srvs::srv::Trigger>(
      "~/hold_for_switch",
      std::bind(&MicroRosSystem::request_switch_hold, this, std::placeholders::_1, std::placeholders::_2));
    hold_service_ = node_->create_service<std_srvs::srv::Trigger>(
      "~/hold",
      std::bind(&MicroRosSystem::request_hold, this, std::placeholders::_1, std::placeholders::_2));
    disable_service_ = node_->create_service<std_srvs::srv::Trigger>(
      "~/disable",
      std::bind(&MicroRosSystem::request_disable, this, std::placeholders::_1, std::placeholders::_2));
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    executor_thread_ = std::thread([this]() {executor_->spin();});
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("MicroRosSystem"), "Initialization failed: %s", error.what());
    stop_executor();
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> MicroRosSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  interfaces.reserve(joint_names_.size() * 3);
  for (std::size_t i = 0; i < joint_names_.size(); ++i) {
    const auto protocol_index = configured_protocol_indices_[i];
    interfaces.emplace_back(
      joint_names_[i], hardware_interface::HW_IF_POSITION, &state_position_[protocol_index]);
    interfaces.emplace_back(
      joint_names_[i], hardware_interface::HW_IF_VELOCITY, &state_velocity_[protocol_index]);
    interfaces.emplace_back(
      joint_names_[i], hardware_interface::HW_IF_EFFORT, &state_effort_[protocol_index]);
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> MicroRosSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.reserve(joint_names_.size() * 3);
  for (std::size_t i = 0; i < joint_names_.size(); ++i) {
    const auto protocol_index = configured_protocol_indices_[i];
    interfaces.emplace_back(
      joint_names_[i], hardware_interface::HW_IF_POSITION,
      &command_position_[protocol_index]);
    interfaces.emplace_back(
      joint_names_[i], hardware_interface::HW_IF_EFFORT,
      &command_effort_[protocol_index]);
    if (velocity_available_[protocol_index]) {
      interfaces.emplace_back(
        joint_names_[i], hardware_interface::HW_IF_VELOCITY,
        &command_velocity_[protocol_index]);
    }
  }
  return interfaces;
}

hardware_interface::return_type MicroRosSystem::prepare_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  // Pin the complete ordinary JTC group from the first task until a verified
  // DISABLE. There is no controller handover at the start or end of a task.
  if (identification_protected() && !start_interfaces.empty()) {
    std::lock_guard<std::mutex> lock(motor_control_mutex_);
    gravity_release_deadline_ = {};
    return hardware_interface::return_type::ERROR;
  }
  if (identification_protected() && !stop_interfaces.empty()) {
    std::scoped_lock lock(status_mutex_, motor_control_mutex_);
    if (!gravity_release_allowed_locked(start_interfaces, stop_interfaces)) {
      gravity_release_deadline_ = {};
      return hardware_interface::return_type::ERROR;
    }
  }
  // A late group switch cannot claim command interfaces once a stop has
  // started. Release-only switches remain valid, including after inhibition.
  if (!start_interfaces.empty() && managed_drive_ &&
    (!active_.load() || disable_requested_.load() || switch_hold_requested_.load() ||
    safe_stop_requested_.load()))
  {
    RCLCPP_ERROR(node_->get_logger(),
      "Controller activation refused: managed hardware inactive or stop already requested");
    return hardware_interface::return_type::ERROR;
  }
  if (!start_interfaces.empty() && (motion_inhibited_.load() || !motor_control_ready())) {
    RCLCPP_ERROR(node_->get_logger(),
      "Controller activation refused: drive=%s interface=%s reason=%s",
      pos_vel_drive_ ? "POS_VEL" : "MIT", start_interfaces.front().c_str(),
      motion_inhibited_.load() ? "motion already inhibited; see first Motion inhibited event" :
      (pos_vel_drive_ ? "POS_VEL lease or drive not ready" : "MIT not verified or V2 owner present"));
    return hardware_interface::return_type::ERROR;
  }
  if (pos_vel_drive_) {
    for (const auto & key : start_interfaces) {
      if (key.size() >= 7 && key.compare(key.size() - 7, 7, "/effort") == 0) {
        RCLCPP_ERROR(node_->get_logger(), "POS_VEL cannot activate an effort/gravity controller");
        return hardware_interface::return_type::ERROR;
      }
    }
  }
  auto positions = position_claimed_mask_.load();
  auto velocities = velocity_claimed_mask_.load();
  for (std::size_t i = 0; i < joint_names_.size(); ++i) {
    const auto index = configured_protocol_indices_[i];
    const uint32_t bit = 1U << index;
    const auto position = joint_names_[i] + "/position";
    const auto velocity = joint_names_[i] + "/velocity";
    auto has = [](const auto & list, const auto & key) {
        return std::find(list.begin(), list.end(), key) != list.end();
      };
    if (has(stop_interfaces, position)) {positions &= ~bit;}
    if (has(stop_interfaces, velocity)) {velocities &= ~bit;}
    if (has(start_interfaces, position)) {positions |= bit;}
    if (has(start_interfaces, velocity)) {
      if (!velocity_available_[index]) {return hardware_interface::return_type::ERROR;}
      velocities |= bit;
    }
  }
  if (drag_teaching_ && ((positions | velocities) != 0U ||
    std::find(start_interfaces.begin(), start_interfaces.end(),
      "gripper_finger_left_joint/effort") != start_interfaces.end()))
  {
    RCLCPP_ERROR(node_->get_logger(), "Position/velocity and gripper effort controllers are forbidden in manual teaching");
    return hardware_interface::return_type::ERROR;
  }
  // MIT velocity feed-forward is only valid alongside a position owner.
  return (velocities & ~positions) == 0U ? hardware_interface::return_type::OK :
         hardware_interface::return_type::ERROR;
}

hardware_interface::return_type MicroRosSystem::perform_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  if (prepare_command_mode_switch(start_interfaces, stop_interfaces) !=
    hardware_interface::return_type::OK)
  {
    return hardware_interface::return_type::ERROR;
  }
  if (identification_protected() && !stop_interfaces.empty()) {
    std::lock_guard<std::mutex> lock(motor_control_mutex_);
    gravity_release_deadline_ = {};
  }
  auto positions = position_claimed_mask_.load();
  auto velocities = velocity_claimed_mask_.load();
  auto efforts = effort_claimed_mask_.load();
  for (const auto & key : stop_interfaces) {
    for (std::size_t i = 0; i < joint_names_.size(); ++i) {
      const auto index = configured_protocol_indices_[i];
      if (key == joint_names_[i] + "/position") {positions &= ~(1U << index);}
      if (key == joint_names_[i] + "/effort") {
        efforts &= ~(1U << index);
        command_effort_[index] = 0.0;
      }
      if (key == joint_names_[i] + "/velocity") {
        velocities &= ~(1U << index);
        command_velocity_[index] = 0.0;
      }
    }
  }
  for (const auto & key : start_interfaces) {
    for (std::size_t i = 0; i < joint_names_.size(); ++i) {
      const auto index = configured_protocol_indices_[i];
      if (key == joint_names_[i] + "/position") {positions |= 1U << index;}
      if (key == joint_names_[i] + "/effort") {
        efforts |= 1U << index;
        command_effort_[index] = 0.0;
      }
      if (key == joint_names_[i] + "/velocity") {
        command_velocity_[index] = 0.0;
        velocities |= 1U << index;
      }
    }
  }
  position_claimed_mask_.store(positions);
  velocity_claimed_mask_.store(velocities);
  effort_claimed_mask_.store(efforts);
  return hardware_interface::return_type::OK;
}

hardware_interface::CallbackReturn MicroRosSystem::on_activate(const rclcpp_lifecycle::State &)
{
  uint32_t previous_stop = 0;
  if (active_.load() && motion_inhibited_.load()) {
    RCLCPP_ERROR(node_->get_logger(),
      "Motion inhibited; explicitly verify DISABLE and deactivate before a new lifecycle");
    return hardware_interface::CallbackReturn::ERROR;
  }
  {
    std::scoped_lock lock(status_mutex_, motor_control_mutex_);
    if (active_.load() || activation_in_progress_.load()) {
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (managed_drive_) {
      const auto admission = rearm_;
      rearm_ = Rearm::Blocked;
      if (admission == Rearm::Prepared) {
        previous_stop = prepared_sequence_;
        MotorModeGate::Snapshot snapshot;
        if (MotorModeGate::Clock::now() >= preparation_deadline_ ||
          !stopped_session_locked(previous_stop, snapshot))
        {
          RCLCPP_ERROR(node_->get_logger(), "Prepared drive lost its shutdown proof");
          return hardware_interface::CallbackReturn::ERROR;
        }
      } else if (admission != Rearm::Cold || disable_requested_.load()) {
        RCLCPP_ERROR(node_->get_logger(), "Activation cancelled or missing a fresh drive preparation");
        return hardware_interface::CallbackReturn::ERROR;
      }
    }
    activation_in_progress_.store(true);
    // Serialize with explicit DISABLE so a cancellation cannot be cleared.
    disable_requested_.store(false);
  }
  struct ActivationGuard {
    std::atomic<bool> & flag;
    ~ActivationGuard() {flag.store(false);}
  } guard{activation_in_progress_};
  try {
    if (managed_drive_ && !activate_managed_drive(previous_stop)) {
      return hardware_interface::CallbackReturn::ERROR;
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node_->get_logger(), "Drive activation failed: %s", error.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  std::unique_lock<std::mutex> lock(feedback_mutex_);
  if (!feedback_cv_.wait_for(
      lock, activation_timeout_,
      [this]() {
        return disable_requested_.load() || (feedback_.valid && required_joints_active_.load() && motor_control_ready() &&
               std::chrono::steady_clock::now() - feedback_.received_at <= state_timeout_);
      }))
  {
    std::lock_guard<std::mutex> mode_lock(motor_control_mutex_);
    const bool ready = drive_ready_locked(pos_vel_drive_ ? "activation_wait" : nullptr);
    RCLCPP_ERROR(node_->get_logger(),
      "Drive activation timeout: drive=%s stage=activation_wait fresh_state=%d required_joints=%d drive_ready=%d",
      pos_vel_drive_ ? "POS_VEL" : "MIT",
      feedback_.valid && std::chrono::steady_clock::now() - feedback_.received_at <= state_timeout_,
      required_joints_active_.load(), ready);
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (disable_requested_.load()) {return hardware_interface::CallbackReturn::ERROR;}
  state_position_ = feedback_.position;
  state_velocity_ = feedback_.velocity;
  state_effort_ = feedback_.effort;
  command_position_.fill(0.0);
  command_effort_.fill(0.0);
  if (managed_drive_) {
    std::string error;
    if (!measured_hold_targets(state_position_, command_position_, error))
    {
      RCLCPP_ERROR(node_->get_logger(), "Startup position changed during activation: %s", error.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    for (const auto i : configured_protocol_indices_) {
      if (command_position_[i] != state_position_[i]) {
        RCLCPP_WARN(node_->get_logger(), "joint%zu startup measurement %.8f normalized to limit %.8f",
          i + 1, state_position_[i], command_position_[i]);
      }
    }
  } else {
    for (const auto i : configured_protocol_indices_) {command_position_[i] = state_position_[i];}
  }
  command_velocity_.fill(0.0);
  {
    std::lock_guard<std::mutex> status_lock(status_mutex_);
    // A ros2_control restart must continue after the last sequence accepted by
    // the still-running STM32. Restarting at one would otherwise be rejected
    // as MOTOR_FAULT_STALE_SEQUENCE until the MCU is power-cycled.
    std::lock_guard<std::mutex> mode_lock(motor_control_mutex_);
    if (disable_requested_.load()) {return hardware_interface::CallbackReturn::ERROR;}
    sequence_ = status_.last_command_sequence;
    motor_mode_gate_.command_sequence(sequence_);
    motor_boot_changed_ = false;
  }
  {
    std::lock_guard<std::mutex> mode_lock(motor_control_mutex_);
    if (disable_requested_.load()) {return hardware_interface::CallbackReturn::ERROR;}
    if (!drive_ready_locked("activation_final_check")) {
      return hardware_interface::CallbackReturn::ERROR;
    }
    safe_stop_requested_.store(false);
    switch_hold_requested_.store(false);
    switch_hold_started_ = false;
    gravity_table_hold_.store(false);
    identification_used_.store(false);
    motion_inhibited_.store(false);
    session_fault_.store(false);
    disable_sequence_ = 0;
    managed_disable_sent_at_ = {};
    command_mode_.store(msg::JointCommand::MODE_HOLD);
    if (managed_drive_) {
      const auto now = MotorModeGate::Clock::now();
      publish_timing_.startup_until = now + std::chrono::milliseconds(200);
      if (!pos_vel_drive_) {first_mit_ack_deadline_ = now + std::chrono::seconds(3);}
    }
    if (control_timing_) {control_timing_->activated();}
    active_.store(true);
  }
  RCLCPP_INFO(node_->get_logger(), "Resuming command sequence after %u", sequence_);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn MicroRosSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  std::lock_guard<std::mutex> lock(status_mutex_);
  std::lock_guard<std::mutex> mode_lock(motor_control_mutex_);
  if (disable_sequence_ == 0 || status_.mode != msg::HardwareStatus::MODE_DISABLE ||
    status_.fault_code != 0 ||
    !motor_mode_gate_.confirms_disable(disable_sequence_, sequence_,
      std::chrono::steady_clock::now(), motor_control_status_timeout_) ||
    static_cast<int32_t>(status_.last_command_sequence - disable_sequence_) < 0 ||
    static_cast<int32_t>(sequence_ - status_.last_command_sequence) < 0)
  {
    RCLCPP_ERROR(node_->get_logger(),
      "Refusing deactivate: drive=%s no matching DISABLE proof for this lifecycle "
      "(requested_seq=%u last_sent=%u firmware_seq=%u mode=%u fault=%u)",
      pos_vel_drive_ ? "POS_VEL" : "MIT", disable_sequence_, sequence_,
      status_.last_command_sequence, status_.mode, status_.fault_code);
    return hardware_interface::CallbackReturn::ERROR;
  }
  rearm_ = rearm_ == Rearm::Stopping && !session_fault_.load() ? Rearm::Retired : Rearm::Blocked;
  active_.store(false);
  return hardware_interface::CallbackReturn::SUCCESS;
}

// Neither a cold activation nor a prepared drive may survive a transition
// through UNCONFIGURED/FINALIZED. Never send motor frames from these callbacks.
hardware_interface::CallbackReturn MicroRosSystem::on_cleanup(const rclcpp_lifecycle::State & state)
{
  std::lock_guard<std::mutex> lock(motor_control_mutex_);
  rearm_ = Rearm::Blocked;
  return hardware_interface::SystemInterface::on_cleanup(state);
}

hardware_interface::CallbackReturn MicroRosSystem::on_shutdown(const rclcpp_lifecycle::State & state)
{
  std::lock_guard<std::mutex> lock(motor_control_mutex_);
  rearm_ = Rearm::Blocked;
  return hardware_interface::SystemInterface::on_shutdown(state);
}

hardware_interface::CallbackReturn MicroRosSystem::on_error(const rclcpp_lifecycle::State & state)
{
  std::lock_guard<std::mutex> lock(motor_control_mutex_);
  rearm_ = Rearm::Blocked;
  return hardware_interface::SystemInterface::on_error(state);
}

hardware_interface::return_type MicroRosSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_.load()) {
    return hardware_interface::return_type::OK;
  }

  ControlTiming::Scope timing(control_timing_.get(), ControlTiming::Read);
  Feedback snapshot;
  {
    ControlTiming::Scope wait(control_timing_.get(), ControlTiming::ReadLock);
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    wait.finish();
    snapshot = feedback_;
  }
  if (!snapshot.valid || std::chrono::steady_clock::now() - snapshot.received_at > state_timeout_) {
    inhibit_motion("STM32 JointState timeout");
    return hardware_interface::return_type::ERROR;
  }
  if (control_timing_) {
    control_timing_->observe(ControlTiming::FeedbackAge, snapshot.received_at, ControlTiming::Clock::now());
  }
  state_position_ = snapshot.position;
  state_velocity_ = snapshot.velocity;
  state_effort_ = snapshot.effort;
  if (identification_manager_) {
    identification::Frame f;
    f.cycle = ++identification_cycle_;
    f.received = snapshot.received_at;
    identification_source_ns_ = snapshot.source_ns;
    auto & r = f.sample;
    r.source_ns = snapshot.source_ns;
    r.stamp = static_cast<double>(r.source_ns) * 1e-9;
    r.cycle = f.cycle;
    std::copy_n(state_position_.begin(), 6, r.position.begin());
    std::copy_n(state_velocity_.begin(), 6, r.velocity.begin());
    std::copy_n(state_effort_.begin(), 6, r.measured.begin());
    std::copy_n(command_position_.begin(), 6, f.reference.begin());
    r.gripper = f.gripper = state_position_[6];
    f.gripper_reference = command_position_[6];
    f.admitted = identification_ready(snapshot.source_ns, &f);
    identification_manager_->read(f);
  }
  // The synchronous gravity/calibration owner writes every read-update-write
  // cycle, including active HOLD. A skipped or failed update must not reuse
  // the previous torque. Leave POS_VEL untouched so its effort guard can trip.
  if (!pos_vel_drive_) {command_effort_.fill(0.0);}
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MicroRosSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_.load()) {
    // Humble calls write() for INACTIVE hardware. No command or lease here.
    if (managed_drive_) {inactive_write_cycles_.fetch_add(1, std::memory_order_relaxed);}
    return hardware_interface::return_type::OK;
  }

  ControlTiming::Scope timing(control_timing_.get(), ControlTiming::Write);
  // Latch admission loss under the same lock as the check. Never overwrite
  // firmware-local HOLD or another source with an automatic global DISABLE.
  motor_control_ready("write");
  const bool explicit_disable = disable_requested_.load() || disable_sequence_ != 0;
  if (managed_drive_ && explicit_disable && disable_sequence_ != 0) {
    std::lock_guard<std::mutex> lock(motor_control_mutex_);
    const auto now = std::chrono::steady_clock::now();
    MotorModeGate::Snapshot snapshot;
    const bool acknowledged = motor_mode_gate_.fresh_snapshot(
      snapshot, now, motor_control_status_timeout_) &&
      motor_mode_gate_.confirms_disable(
      disable_sequence_, sequence_, now, motor_control_status_timeout_);
    // Each STOP restarts the firmware's post-CAN-feedback proof window.
    // Leave time for that proof, and stop retries once a fresh ACK confirms it.
    // A reboot must first receive a new STOP in its own sequence space.
    if (!motor_boot_changed_ && (acknowledged ||
      now - managed_disable_sent_at_ < std::chrono::milliseconds(100)))
    {
      return hardware_interface::return_type::OK;
    }
  }
  if (motion_inhibited_.load() && !explicit_disable) {
    return hardware_interface::return_type::OK;
  }
  auto targets = command_position_;
  auto freeze_measured = [&]() {
    if (!switch_hold_started_) {
      // read() has copied the fresh robot state on this same control thread.
      // Freeze once: later JTC updates cannot resume the interrupted trajectory.
      if (pos_vel_drive_) {
        std::string error;
        if (!measured_hold_targets(state_position_, switch_hold_target_, error)) {
          inhibit_motion(error.c_str());
          return false;
        }
      } else {
        switch_hold_target_ = state_position_;
      }
      switch_hold_started_ = true;
    }
    targets = switch_hold_target_;
    return true;
  };
  if (switch_hold_requested_.load() && !explicit_disable && !freeze_measured()) {
    return hardware_interface::return_type::ERROR;
  }
  if (!explicit_disable && (!all_finite(targets) || !all_finite(command_effort_))) {
    inhibit_motion("Non-finite position or effort command");
    return hardware_interface::return_type::ERROR;
  }
  for (const auto protocol_index : configured_protocol_indices_) {
    if (managed_drive_ && !explicit_disable &&
      (targets[protocol_index] < lower_limits_[protocol_index] ||
      targets[protocol_index] > upper_limits_[protocol_index])) {
      RCLCPP_ERROR(node_->get_logger(), "joint%zu target %.8f outside [%.8f, %.8f]",
        protocol_index + 1, targets[protocol_index], lower_limits_[protocol_index], upper_limits_[protocol_index]);
      inhibit_motion("Trajectory target outside robot limits");
      return hardware_interface::return_type::ERROR;
    }
    targets[protocol_index] = std::clamp(
      targets[protocol_index], lower_limits_[protocol_index], upper_limits_[protocol_index]);
  }

  if (disable_requested_.load() || disable_sequence_ != 0) {
    // DISABLE remains terminal until on_activate resets this lifecycle.
    command_mode_.store(msg::JointCommand::MODE_DISABLE);
  } else if (switch_hold_requested_.load()) {
    command_mode_.store(msg::JointCommand::MODE_HOLD);
  } else if (safe_stop_requested_.load()) {
    const bool return_position_control_enabled = std::any_of(
      configured_protocol_indices_.begin(), configured_protocol_indices_.end(),
      [this](const auto index) {return std::abs(return_gains_.kp[index]) > 1e-9;});
    if (!return_position_control_enabled) {
      command_mode_.store(msg::JointCommand::MODE_DISABLE);
    } else {
      if (command_mode_.load() != msg::JointCommand::MODE_RETURN) {
        return_start_ = state_position_;
        return_started_at_ = std::chrono::steady_clock::now();
        command_mode_.store(msg::JointCommand::MODE_RETURN);
      }
      const auto elapsed = std::chrono::steady_clock::now() - return_started_at_;
      const double alpha = std::clamp(
        std::chrono::duration<double>(elapsed).count() /
        std::chrono::duration<double>(return_duration_).count(), 0.0, 1.0);
      for (const auto protocol_index : configured_protocol_indices_) {
        targets[protocol_index] = return_start_[protocol_index] * (1.0 - alpha);
      }
      if (alpha >= 1.0 && configured_joints_at_zero()) {
        command_mode_.store(msg::JointCommand::MODE_DISABLE);
      }
    }
  } else if (
    command_mode_.load() == msg::JointCommand::MODE_HOLD &&
    (configured_positions_differ(targets, state_position_) ||
    std::any_of(
      configured_protocol_indices_.begin(), configured_protocol_indices_.end(),
      [this](const auto index) {return std::abs(command_effort_[index]) > 1e-9;})))
  {
    command_mode_.store(msg::JointCommand::MODE_TRACK);
  }

  // Inspect both measured and commanded positions on this very write.
  // Keep the table interlock on an explicit return after identification.
  // An explicit DISABLE always wins, even with a stalled action worker.
  if (identification_busy()) {identification_used_.store(true);}
  if ((identification_busy() || (identification_used_ && safe_stop_requested_)) &&
    !switch_hold_started_.load() && command_mode_.load() != msg::JointCommand::MODE_DISABLE)
  {
    const auto clearance = [](const auto & positions) {
        gravity_identification::ArmValues q;
        std::copy_n(positions.begin(), q.size(), q.begin());
        return gravity_identification::table::minimum(q);
      };
    const auto measured = clearance(state_position_);
    const auto reference = clearance(targets);
    const auto h = measured.mm < reference.mm ? measured : reference;
    const bool table = !(h.mm >= gravity_identification::table::kLiveMm);
    const bool permitted = !identification_manager_ || identification_manager_->permit(targets);
    if (table || !permitted) {
      if (identification_manager_) {identification_manager_->trip();}
      gravity_table_hold_.store(table);
      switch_hold_requested_.store(true);
      safe_stop_requested_.store(false);
      if (!freeze_measured()) {return hardware_interface::return_type::ERROR;}
      command_mode_.store(msg::JointCommand::MODE_HOLD);
      RCLCPP_ERROR(node_->get_logger(), "Identification hold: %s clearance %.3f mm, reference permitted=%d", h.link, h.mm, permitted);
    }
  }

  if (pos_vel_drive_ && command_mode_.load() != msg::JointCommand::MODE_DISABLE) {
    return publish_pos_vel(targets) ? hardware_interface::return_type::OK :
           hardware_interface::return_type::ERROR;
  }

  const auto trace_token = identification_busy() ? gravity_trace::active_goal() : 0;
  msg::JointCommand message;
  message.header.stamp = node_->now();
  message.mode = command_mode_.load();
  uint32_t accepted_sequence = 0;
  bool has_v2_sequence = false;
  bool rebooted = false;
  {
    std::lock_guard<std::mutex> mode_lock(motor_control_mutex_);
    has_v2_sequence = motor_mode_gate_.command_sequence(accepted_sequence);
    rebooted = motor_boot_changed_;
    motor_boot_changed_ = false;
  }
  if (!has_v2_sequence) {
    std::lock_guard<std::mutex> status_lock(status_mutex_);
    accepted_sequence = status_received_ ? status_.last_command_sequence : sequence_;
  }
  const auto & gains = selected_gains();
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const bool configured = (configured_joint_mask_ & (1U << i)) != 0U;
    if (!configured || message.mode == msg::JointCommand::MODE_DISABLE ||
      (drag_teaching_ && i == 6))
    {
      message.position[i] = 0.0F;
      message.velocity[i] = 0.0F;
      message.kp[i] = 0.0F;
      message.kd[i] = 0.0F;
      message.effort[i] = 0.0F;
      continue;
    }
    const double raw_position =
      (targets[i] - position_offsets_[i]) / position_scales_[i];
    const bool velocity_enabled = message.mode == msg::JointCommand::MODE_TRACK &&
      (velocity_claimed_mask_.load() & (1U << i)) != 0U;
    const double raw_velocity = velocity_enabled ? command_velocity_[i] / position_scales_[i] : 0.0;
    if (!std::isfinite(raw_position) || !std::isfinite(static_cast<float>(raw_position)) ||
      !std::isfinite(raw_velocity) || !std::isfinite(static_cast<float>(raw_velocity)))
    {
      inhibit_motion("Position or velocity cannot be encoded as finite float32");
      return hardware_interface::return_type::ERROR;
    }
    message.position[i] = gains.kp[i] == 0.0 ? 0.0F : static_cast<float>(raw_position);
    message.velocity[i] = static_cast<float>(raw_velocity);
    message.kp[i] = static_cast<float>(gains.kp[i]);
    message.kd[i] = static_cast<float>(gains.kd[i]);
    // HOLD latches position, not the last TRACK torque.
    message.effort[i] = static_cast<float>(
      std::clamp(command_effort_[i], -effort_limits_[i], effort_limits_[i]));
  }
  {
    // Serialize the final admission check with reboot/status callbacks. No ROS
    // service waits are allowed here. Firmware still validates delivered frames.
    ControlTiming::Scope wait(control_timing_.get(), ControlTiming::PublishLock);
    std::lock_guard<std::mutex> lock(motor_control_mutex_);
    wait.finish();
    if (message.mode != msg::JointCommand::MODE_DISABLE &&
      (motion_inhibited_.load() || !drive_ready_locked("publish")))
    {
      return hardware_interface::return_type::OK;
    }
    if (managed_drive_ && message.mode != msg::JointCommand::MODE_DISABLE &&
      publish_timing_.defer_startup(MotorModeGate::Clock::now()))
    {
      return hardware_interface::return_type::OK;
    }
    if (rebooted || static_cast<int32_t>(accepted_sequence - sequence_) > 0) {
      sequence_ = accepted_sequence;
    }
    if (rebooted) {
      disable_sequence_ = 0;  // A previous boot cannot acknowledge this stop.
    }
    message.sequence = ++sequence_;
    if (message.sequence == 0) {
      message.sequence = ++sequence_;
    }
    if (message.mode == msg::JointCommand::MODE_DISABLE && disable_sequence_ == 0) {
      disable_sequence_ = message.sequence;
    }
    if (managed_drive_ && message.mode != msg::JointCommand::MODE_DISABLE) {
      msg::JointCommandMasked masked;
      masked.header = message.header; masked.sequence = message.sequence; masked.mode = message.mode;
      masked.active_joint_mask = configured_joint_mask_;
      masked.position = message.position; masked.velocity = message.velocity;
      masked.kp = message.kp; masked.kd = message.kd; masked.effort = message.effort;
      ControlTiming::publish(control_timing_.get(), masked.sequence,
        [&] { masked_mit_publisher_->publish(masked); });
      publish_timing_.record(MotorModeGate::Clock::now(), masked.sequence);
      if (!first_hold_sequence_) {
        first_hold_sequence_ = message.sequence;
        RCLCPP_INFO(node_->get_logger(), "MIT first hold published: sequence=%u mask=0x%02x",
          message.sequence, configured_joint_mask_);
      }
    } else {
      ControlTiming::publish(control_timing_.get(), message.sequence,
        [&] { command_publisher_->publish(message); });
      if (managed_drive_ && message.mode == msg::JointCommand::MODE_DISABLE) {
        managed_disable_sent_at_ = std::chrono::steady_clock::now();
      }
    }
    // Mirror only frames actually published. A retained status snapshot
    // acknowledges an earlier frame; it cannot prove receipt of this command.
    if (trace_token) {
      gravity_trace::Command c;
      c.source_ns = identification_source_ns_;
      c.mode = message.mode;
      c.sequence = message.sequence;
      c.q = message.position;
      c.dq = message.velocity;
      c.kp = message.kp;
      c.kd = message.kd;
      c.ff = message.effort;
      MotorModeGate::Snapshot status;
      if (motor_mode_gate_.fresh_snapshot(
          status, MotorModeGate::Clock::now(), motor_control_status_timeout_))
      {
        c.boot_id = status.boot_id;
        c.epoch = status.control_epoch;
        c.accepted = status.last_command_sequence;
        c.status_source_ns = status.source_stamp;
        c.fault = status.fault_code;
      }
      gravity_trace::published(trace_token, c);
    }
  }
  return hardware_interface::return_type::OK;
}

void MicroRosSystem::joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr message)
{
  ControlTiming::Scope timing(control_timing_.get(), ControlTiming::FeedbackCallback);
  if (message->name.size() < joint_names_.size() ||
    message->position.size() != message->name.size() ||
    message->velocity.size() != message->name.size() ||
    message->effort.size() != message->name.size())
  {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "Ignoring incomplete JointState");
    return;
  }
  // The firmware normally sends the same seven strings. Validate the full
  // order every time, but only build the lookup on the first frame or a change.
  if (feedback_names_ != message->name) {
    std::unordered_map<std::string_view, std::size_t> indices;
    indices.reserve(message->name.size());
    for (std::size_t i = 0; i < message->name.size(); ++i) {
      if (!indices.emplace(message->name[i], i).second) {return;}
    }
    std::array<std::size_t, kJointCount> next_indices{};
    for (std::size_t i = 0; i < joint_names_.size(); ++i) {
      const auto item = indices.find(joint_names_[i]);
      if (item == indices.end()) {return;}
      next_indices[i] = item->second;
    }
    feedback_names_ = message->name;
    feedback_indices_ = next_indices;
  }
  Feedback next;
  for (std::size_t i = 0; i < joint_names_.size(); ++i) {
    const auto index = feedback_indices_[i];
    const auto protocol_index = configured_protocol_indices_[i];
    next.position[protocol_index] =
      message->position[index] * position_scales_[protocol_index] +
      position_offsets_[protocol_index];
    next.velocity[protocol_index] =
      message->velocity[index] * position_scales_[protocol_index];
    next.effort[protocol_index] = message->effort[index];
  }
  if (!all_finite(next.position) || !all_finite(next.velocity) || !all_finite(next.effort)) {
    return;
  }
  const auto & stamp = message->header.stamp;
  if (stamp.nanosec < 1000000000U) {
    next.source_ns = static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
  }
  next.received_at = std::chrono::steady_clock::now();
  next.valid = true;
  {
    ControlTiming::Scope wait(control_timing_.get(), ControlTiming::FeedbackLock);
    std::lock_guard<std::mutex> lock(feedback_mutex_);
    wait.finish();
    feedback_ = next;
  }
  feedback_cv_.notify_all();
}

void MicroRosSystem::status_callback(const msg::HardwareStatus::SharedPtr message)
{
  const bool required_active =
    (message->active_joint_mask & required_joint_mask_) == required_joint_mask_;
  required_joints_active_.store(required_active);
  if (!required_active) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "Required STM32 joints are inactive");
  }
  std::lock_guard<std::mutex> lock(status_mutex_);
  status_ = *message;
  status_received_ = true;
  status_received_at_ = MotorModeGate::Clock::now();
  feedback_cv_.notify_all();
}

bool MicroRosSystem::identification_ready(int64_t stamp, identification::Frame * frame)
{
  if (motion_inhibited_.load() || disable_requested_.load() || switch_hold_requested_.load() ||
    safe_stop_requested_.load() || position_claimed_mask_.load() != 127 ||
    velocity_claimed_mask_.load() != 127 || effort_claimed_mask_.load() != (pos_vel_drive_ ? 0u : 63u) ||
    !required_joints_active_.load())
  {
    return false;
  }
  std::scoped_lock lock(status_mutex_, motor_control_mutex_);
  const auto now = MotorModeGate::Clock::now();
  const auto utc = node_->now().nanoseconds();
  const auto fresh = [utc](int64_t t) {
      return t > 0 && utc - t >= -50000000 && utc - t < 250000000;
    };
  MotorModeGate::Snapshot drive;
  const auto & hw = status_.header.stamp;
  if (frame) {
    frame->boot = drive_boot_id_;
    frame->epoch = drive_epoch_;
    frame->source = drive_source_id_;
    frame->lease = drive_lease_id_;
    frame->pos_vel = pos_vel_drive_.load();
    frame->speed_cap = pos_vel_raw_speed_cap_;
  }
  return first_hold_ack_ &&
         status_received_ && !status_.fault_code && status_.active_joint_mask == 127 &&
         now - status_received_at_ < std::chrono::milliseconds(250) &&
         status_.mode <= msg::HardwareStatus::MODE_TRACK && status_.last_command_sequence &&
         hw.nanosec < 1000000000U &&
         fresh(static_cast<int64_t>(hw.sec) * 1000000000LL + hw.nanosec) && fresh(stamp) &&
         drive_ready_locked() &&
         motor_mode_gate_.fresh_snapshot(drive, now, std::chrono::milliseconds(250)) &&
         drive.protocol_version == 4 && drive.verified_joint_mask == 127 &&
         drive.enabled_joint_mask == 127 && drive.selected_joint_mask == 127 &&
         (!pos_vel_drive_ || (drive.pos_vel_supported_mask == 127 &&
         drive.mode == msg::JointCommandV2::MODE_TRACK && status_.mode == msg::HardwareStatus::MODE_TRACK &&
         !drive.reject_code)) &&
         drive.mode <= msg::HardwareStatus::MODE_TRACK && drive.last_command_sequence &&
         fresh(static_cast<int64_t>(drive.source_stamp));
}

bool MicroRosSystem::motor_control_ready(const char * inhibit_stage)
{
  std::lock_guard<std::mutex> lock(motor_control_mutex_);
  if (motor_control_subscription_ && motor_control_subscription_->get_publisher_count() > 0) {
    motor_mode_gate_.discovered();
  }
  return drive_ready_locked(inhibit_stage);
}

bool MicroRosSystem::drive_ready_locked(const char * inhibit_stage)
{
  const auto now = std::chrono::steady_clock::now();
  const auto * reason = pos_vel_drive_ ?
    motor_mode_gate_.pos_vel_rejection(required_joint_mask_, drive_source_id_,
      drive_lease_id_, drive_boot_id_, drive_epoch_, now, motor_control_status_timeout_) :
    motor_mode_gate_.mit_rejection(required_joint_mask_, require_motor_control_status_, now,
      motor_control_status_timeout_, managed_drive_, drive_boot_id_, drive_epoch_);
  if (!reason && identification_busy() && pos_vel_drive_) {
    MotorModeGate::Snapshot drive;
    if (!pos_vel_drive_ || !motor_mode_gate_.fresh_snapshot(drive, now, motor_control_status_timeout_) ||
      drive.protocol_version != 4 || drive.pos_vel_supported_mask != 127 || drive.verified_joint_mask != 127 ||
      drive.reject_code)
    {
      reason = "gravity POS_VEL requires verified seven-axis protocol 4 without rejected commands";
    }
  }
  // MIT has no firmware lease to revoke on a missing first frame. Enforce
  // the deadline on both write and feedback, even if the helper has exited.
  if (!reason && managed_drive_ && !pos_vel_drive_ && active_.load() &&
    !first_hold_ack_ && !disable_requested_.load() && now >= first_mit_ack_deadline_)
  {
    reason = "first MIT hold not acknowledged within 3000 ms";
  }
  // Status queries and activation polling remain read-only.
  if (reason && inhibit_stage) {inhibit_drive_locked(inhibit_stage, reason, now);}
  return !reason;
}

bool MicroRosSystem::measured_hold_targets(const TrajectoryDrive::Values & measured,
  TrajectoryDrive::Values & targets, std::string & error)
{
  if (!TrajectoryDrive::initial_targets(configured_joint_mask_, measured, lower_limits_,
      upper_limits_, targets, error)) {return false;}
  if (!pos_vel_drive_) {return true;}
  std::lock_guard<std::mutex> lock(motor_control_mutex_);
  MotorModeGate::Snapshot status;
  if (!motor_mode_gate_.fresh_snapshot(status, std::chrono::steady_clock::now(), motor_control_status_timeout_)) {
    error = "missing fresh POS_VEL limits for measured hold";
    return false;
  }
  return TrajectoryDrive::fit_measured_pos_vel(configured_joint_mask_, targets, position_scales_,
    position_offsets_, lower_limits_, upper_limits_, status, error);
}

bool MicroRosSystem::publish_pos_vel(const std::array<double, kJointCount> & targets)
{
  ControlTiming::Scope wait(control_timing_.get(), ControlTiming::PublishLock);
  std::lock_guard<std::mutex> lock(motor_control_mutex_);
  wait.finish();
  // An explicit stop accepted since write() chose TRACK takes precedence.
  // Leave the loop running to send the requested stop on the next cycle.
  if (disable_requested_.load()) {return true;}
  MotorModeGate::Snapshot status;
  if (motion_inhibited_.load() || !drive_ready_locked("publish")) {return false;}
  const auto now = std::chrono::steady_clock::now();
  if (!motor_mode_gate_.fresh_snapshot(status, now, motor_control_status_timeout_)) {
    inhibit_drive_locked("publish", "stale MotorControlStatus", now);
    return false;
  }
  TrajectoryDrive::Values caps{}, velocities{};
  for (const auto i : configured_protocol_indices_) {
    caps[i] = pos_vel_raw_speed_cap_ * std::abs(position_scales_[i]);
    if (!switch_hold_requested_.load() && (velocity_claimed_mask_.load() & (1U << i))) {
      velocities[i] = command_velocity_[i];
    }
  }
  TrajectoryDrive::PosVelFrame encoded;
  std::string error;
  if (!TrajectoryDrive::encode_pos_vel(configured_joint_mask_, targets, velocities,
      command_effort_, position_scales_, position_offsets_, lower_limits_, upper_limits_,
      caps, status, encoded, error))
  {
    inhibit_motion(error.c_str());
    return false;
  }
  if (managed_drive_ && publish_timing_.defer_startup(now)) {return true;}
  if (static_cast<int32_t>(status.last_command_sequence - sequence_) > 0) {
    sequence_ = status.last_command_sequence;
  }
  if (++sequence_ == 0) {++sequence_;}
  msg::JointCommandV2 message;
  message.header.stamp = node_->now(); message.sequence = sequence_;
  message.boot_id = drive_boot_id_; message.control_epoch = drive_epoch_;
  message.source_id = drive_source_id_; message.lease_id = drive_lease_id_;
  message.control_mode = msg::JointCommandV2::CONTROL_POS_VEL;
  // TRACK with a measured initial target / final target is position holding.
  // mode=HOLD would latch measured position and discard the JTC final goal.
  message.mode = msg::JointCommandV2::MODE_TRACK;
  message.active_joint_mask = configured_joint_mask_;
  message.position = encoded.position; message.velocity_limit = encoded.velocity_limit;
  const auto trace_token = identification_busy() ? gravity_trace::active_goal() : 0;
  ControlTiming::publish(control_timing_.get(), message.sequence,
    [&] { pos_vel_publisher_->publish(message); });
  if (trace_token) {
    gravity_trace::Command c;
    c.source_ns = identification_source_ns_;
    c.mode = message.mode;
    c.sequence = message.sequence;
    c.q = message.position;
    c.velocity_limit = message.velocity_limit;
    c.boot_id = message.boot_id;
    c.epoch = message.control_epoch;
    c.source_id = message.source_id;
    c.lease_id = message.lease_id;
    c.accepted = status.last_command_sequence;
    c.status_source_ns = status.source_stamp;
    c.fault = status.fault_code;
    gravity_trace::published(trace_token, c);
  }
  publish_timing_.record(MotorModeGate::Clock::now(), message.sequence);
  if (!first_hold_sequence_) {
    first_hold_sequence_ = message.sequence;
    RCLCPP_INFO(node_->get_logger(),
      "POS_VEL first hold published: sequence=%u mask=0x%02x acquire_request_to_send_ms=%ld",
      message.sequence, configured_joint_mask_, acquire_elapsed_ms());
  }
  return true;
}

void MicroRosSystem::motor_control_callback(const msg::MotorControlStatus::SharedPtr message)
{
  MotorModeGate::Snapshot snapshot;
  snapshot.protocol_version = message->protocol_version;
  snapshot.boot_id = message->boot_id;
  const auto & stamp = message->header.stamp;
  if (stamp.sec >= 0 && stamp.nanosec < 1000000000U) {
    snapshot.source_stamp = static_cast<uint64_t>(stamp.sec) * 1000000000ULL + stamp.nanosec;
  }
  snapshot.control_epoch = message->control_epoch;
  snapshot.last_command_sequence = message->last_command_sequence;
  snapshot.owner_source_id = message->owner_source_id;
  snapshot.lease_id = message->lease_id;
  snapshot.verified_joint_mask = message->verified_joint_mask;
  snapshot.enabled_joint_mask = message->enabled_joint_mask;
  snapshot.selected_joint_mask = message->selected_joint_mask;
  snapshot.pos_vel_supported_mask = message->pos_vel_supported_mask;
  snapshot.position_min = message->position_min;
  snapshot.position_max = message->position_max;
  snapshot.velocity_limit_max = message->velocity_limit_max;
  snapshot.disabled_verified = message->disabled_verified;
  snapshot.control_modes = message->control_modes;
  snapshot.switching = message->switching;
  snapshot.operation_id = message->operation_id;
  snapshot.operation_state = message->operation_state;
  snapshot.mode = message->mode;
  snapshot.fault_code = message->fault_code;
  snapshot.error_code = message->error_code;
  snapshot.rejected_sequence = message->rejected_sequence;
  snapshot.reject_code = message->reject_code;
  {
    std::lock_guard<std::mutex> lock(motor_control_mutex_);
    if (motor_mode_gate_.observe(snapshot, std::chrono::steady_clock::now())) {
      motor_boot_changed_ = true;
      if (active_.load()) {inhibit_motion("MCU boot identity changed");}
    }
    // A transient owner/mode/fault transition must not disappear between two
    // write cycles just because a later callback restores a valid snapshot.
    if (active_.load() && drive_ready_locked("MotorControlStatus") &&
      managed_drive_ && first_hold_sequence_ &&
      !first_hold_ack_ && !motion_inhibited_.load() && !disable_requested_.load())
    {
      // Only the accepted snapshot (not a replayed message) can confirm the
      // seeded stream. Feedback may skip over the first sequence at 100 Hz.
      MotorModeGate::Snapshot current;
      if (motor_mode_gate_.fresh_snapshot(
          current, std::chrono::steady_clock::now(), motor_control_status_timeout_) &&
        current.enabled_joint_mask == configured_joint_mask_ &&
        (pos_vel_drive_ ? current.mode == msg::JointCommandV2::MODE_TRACK :
        (current.mode == msg::JointCommand::MODE_HOLD || current.mode == msg::JointCommand::MODE_TRACK)) &&
        static_cast<int32_t>(current.last_command_sequence - first_hold_sequence_) >= 0 &&
        static_cast<int32_t>(sequence_ - current.last_command_sequence) >= 0)
      {
        first_hold_ack_ = true;
        if (pos_vel_drive_) {
          RCLCPP_INFO(node_->get_logger(),
            "POS_VEL first hold acknowledged: first_seq=%u firmware_seq=%u acquire_request_to_ack_ms=%ld",
            first_hold_sequence_, current.last_command_sequence, acquire_elapsed_ms());
        } else {
          RCLCPP_INFO(node_->get_logger(), "MIT first hold acknowledged: first_seq=%u firmware_seq=%u",
            first_hold_sequence_, current.last_command_sequence);
        }
      }
    }
  }
  motor_control_cv_.notify_all();
  feedback_cv_.notify_all();
}

long MicroRosSystem::acquire_elapsed_ms() const
{
  if (acquire_requested_at_ == std::chrono::steady_clock::time_point{}) {return -1;}
  return static_cast<long>(std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - acquire_requested_at_).count());
}

void MicroRosSystem::inhibit_drive_locked(
  const char * stage, const char * reason, MotorModeGate::Clock::time_point now)
{
  if (motion_inhibited_.load()) {return;}
  MotorModeGate::Snapshot current;
  const bool fresh = motor_mode_gate_.fresh_snapshot(current, now, motor_control_status_timeout_);
  std::ostringstream out;
  const auto append_timing = [&]() {
      const auto since = publish_timing_.last_seq ?
        std::chrono::duration_cast<std::chrono::microseconds>(now - publish_timing_.last).count() : -1;
      out << " last_publish_seq=" << publish_timing_.last_seq << " since_publish_us=" << since
          << " max_publish_gap_us=" << publish_timing_.max_gap_us
          << " gap_end_seq=" << publish_timing_.gap_end_seq;
    };
  if (!pos_vel_drive_) {
    out << "drive=MIT";
    if (fresh) {out << " fault_code=" << current.fault_code;}
    out << " reason=" << reason << " stage=" << stage << " age_ms=" << motor_mode_gate_.age_ms(now);
    if (fresh) {
      out << " firmware_seq=" << current.last_command_sequence << " epoch=" << current.control_epoch
          << " boot=" << current.boot_id << " owner=" << current.owner_source_id
          << " lease=" << current.lease_id << " enabled=" << current.enabled_joint_mask
          << " verified=" << current.verified_joint_mask << " error_code=" << current.error_code;
    } else {
      out << " timeout_ms=" << motor_control_status_timeout_.count();
    }
    append_timing();
    inhibit_motion(out.str().c_str());
    return;
  }
  if (disable_requested_.load() && disable_sequence_ && fresh &&
    current.boot_id == drive_boot_id_ && current.control_epoch == drive_epoch_ &&
    !current.fault_code && !current.error_code && !current.lease_id &&
    current.mode == msg::HardwareStatus::MODE_DISABLE &&
    static_cast<int32_t>(current.last_command_sequence - disable_sequence_) >= 0 &&
    static_cast<int32_t>(sequence_ - current.last_command_sequence) >= 0)
  {
    // An explicit stop revokes the lease by design. Still latch inhibition;
    // only on_deactivate may accept the complete disabled proof.
    motion_inhibited_.store(true);
    RCLCPP_INFO(node_->get_logger(),
      "POS_VEL explicit DISABLE received: firmware_seq=%u disabled_verified=%s; lease released",
      current.last_command_sequence, current.disabled_verified ? "true" : "false");
    return;
  }
  out << "drive=POS_VEL stage=" << stage << " reason=" << reason
      << " phase=" << (!first_hold_sequence_ ? "before_first_send" :
      (first_hold_ack_ ? "running" : "awaiting_first_ack"))
      << " acquire_elapsed_ms=" << acquire_elapsed_ms() << " first_seq=" << first_hold_sequence_
      << " expected_lease=" << drive_lease_id_ << " expected_epoch=" << drive_epoch_
      << " expected_mask=" << configured_joint_mask_;
  if (fresh) {
    out << " lease=" << current.lease_id << " epoch=" << current.control_epoch
        << " firmware_seq=" << current.last_command_sequence << " selected=" << current.selected_joint_mask
        << " enabled=" << current.enabled_joint_mask << " verified=" << current.verified_joint_mask
        << " fault=" << current.fault_code << " error=" << current.error_code
        << " rejected_seq=" << current.rejected_sequence << " reject_code=" << current.reject_code;
  }
  append_timing();
  inhibit_motion(out.str().c_str());
}

void MicroRosSystem::inhibit_motion(const char * reason)
{
  // The expected POS_VEL lease release latches motion_inhibited_ directly.
  // Actual faults always disqualify this manager from resident reactivation.
  session_fault_.store(true);
  if (!motion_inhibited_.exchange(true)) {
    RCLCPP_ERROR(node_->get_logger(),
      "Motion inhibited: %s; command publication stopped, firmware HOLD/protection "
      "requires fresh feedback confirmation; no automatic DISABLE or trajectory resume", reason);
  }
}

void MicroRosSystem::request_safe_stop(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  if (!active_.load()) {
    response->success = false;
    response->message = "hardware is not active";
    return;
  }
  if (pos_vel_drive_) {
    response->success = false;
    response->message = "POS_VEL does not implement legacy RETURN; use trajectory stop/hold or explicit supported DISABLE";
    return;
  }
  if (motion_inhibited_.load()) {
    response->success = false;
    response->message = "motion inhibited; RETURN cannot resume old commands; inspect firmware hold/protection status";
    return;
  }
  if (gravity_table_hold_.load()) {
    response->success = false;
    response->message = "Gravity table hold latched. RETURN blocked. Verify support before DISABLE";
    return;
  }
  if (identification_busy()) {
    response->success = false;
    response->message = "Identification owns the trajectory. Cancel it and verify stop before RETURN";
    return;
  }
  safe_stop_requested_.store(true);
  response->success = true;
  response->message = "safe return requested; monitor /stm32/status for DISABLE confirmation";
}

void MicroRosSystem::report_trajectory_drive(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  struct Report
  {
    bool managed, launch_pos_vel, prepared, pos_vel, active, ready, ack, inhibited, hold;
    uint64_t inactive_cycles, boot, source;
    uint32_t mask, epoch, lease;
    double speed;
    PublishTiming timing;
  };
  const Report report = [this]() {
      std::lock_guard<std::mutex> lock(motor_control_mutex_);
      const bool active = active_.load();
      const bool inhibited = motion_inhibited_.load();
      // A completed safe return also latches DISABLE until the next activation.
      const bool ready = active && !inhibited && !disable_requested_.load() &&
        !disable_sequence_ && drive_ready_locked();
      return Report{
        managed_drive_, launch_pos_vel_, rearm_ == Rearm::Prepared, pos_vel_drive_.load(),
        active, ready, first_hold_ack_, inhibited, switch_hold_requested_.load(),
        inactive_write_cycles_.load(std::memory_order_relaxed), drive_boot_id_, drive_source_id_,
        configured_joint_mask_, drive_epoch_, drive_lease_id_, pos_vel_raw_speed_cap_, publish_timing_};
    }();
  // Stream formatting and allocations never hold the final publication lock.
  std::ostringstream json;
  json << std::boolalpha << std::setprecision(17)
    << "{\"schema_version\":1,\"managed\":" << report.managed
    << ",\"identification\":\"none\",\"identification_action_version\":" << (identification_manager_ ? 2 : 0)
    << ",\"identification_busy\":" << identification_busy()
    << ",\"identification_used\":" << identification_protected()
    << ",\"identification_locked\":" << (identification_manager_ && identification_manager_->locked())
    << ",\"gravity_table_version\":2"
    << ",\"gravity_table_hold\":" << gravity_table_hold_.load()
    << ",\"resident_switch\":" << report.managed
    << ",\"launch_drive_mode\":\"" << (report.launch_pos_vel ? "POS_VEL" : "MIT") << "\""
    << ",\"prepared\":" << report.prepared
    << ",\"drive_mode\":\"" << (report.pos_vel ? "POS_VEL" : "MIT") << "\""
    << ",\"active\":" << report.active << ",\"ready\":" << report.ready
    << ",\"manager_pid\":" << ::getpid()
    << ",\"inactive_write_cycles\":" << report.inactive_cycles
    << ",\"last_publish_seq\":" << report.timing.last_seq
    << ",\"max_publish_gap_us\":" << report.timing.max_gap_us
    << ",\"gap_end_seq\":" << report.timing.gap_end_seq
    << ",\"first_pos_vel_ack\":" << (report.pos_vel && report.ack)
    << ",\"first_mit_ack\":" << (!report.pos_vel && report.ack)
    << ",\"motion_inhibited\":" << report.inhibited
    << ",\"hold_for_switch\":" << report.hold
    << ",\"joint_mask\":" << report.mask
    << ",\"motor_speed_limit\":" << report.speed
    << ",\"boot_id\":\"" << report.boot << "\""
    << ",\"control_epoch\":" << report.epoch
    << ",\"source_id\":\"" << report.source << "\""
    << ",\"lease_id\":" << report.lease << "}";
  response->success = true;  // Successful observation, not motion admission.
  response->message = json.str();
}

void MicroRosSystem::request_switch_hold(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  std::lock_guard<std::mutex> lock(motor_control_mutex_);
  if (!active_.load() || motion_inhibited_.load() || disable_requested_.load() || !drive_ready_locked()) {
    response->success = false;
    response->message = "cannot establish controlled hold without active fresh drive admission";
    return;
  }
  switch_hold_requested_.store(true);
  response->success = true;
  response->message = "controlled hold requested; verify fresh stationary feedback before explicit supported DISABLE";
}

void MicroRosSystem::request_hold(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  std::lock_guard<std::mutex> lock(motor_control_mutex_);
  if (!active_.load()) {
    response->success = false;
    response->message = "hardware is not active; inspect firmware state";
    return;
  }
  // A healthy cancellation must not deliberately starve the MCU watchdog.
  // The control thread freezes its last read position once and ignores later
  // JTC references until an explicit new hardware session is established.
  if (!motion_inhibited_.load() && !disable_requested_.load() && drive_ready_locked()) {
    switch_hold_requested_.store(true);
    response->success = true;
    response->message = "controlled hold requested; old trajectory cannot resume; verify fresh stationary feedback";
    return;
  }
  // Lost ownership/mode/feedback cannot authorize a new hold command.
  inhibit_motion("Hold requested without valid drive admission");
  response->success = true;
  response->message = "command publication inhibited; firmware HOLD/protection must be confirmed from fresh feedback; explicit DISABLE remains available";
}

void MicroRosSystem::request_disable(
  const std::shared_ptr<std_srvs::srv::Trigger::Request>,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  // Explicit release of outputs for an on-site supported arm. This does not
  // clear firmware faults or relax the safe-return zero-position criteria.
  {
    std::lock_guard<std::mutex> lock(motor_control_mutex_);
    if (!active_.load() && !activation_in_progress_.load()) {
      response->success = false;
      response->message = "hardware is not active";
      if (managed_drive_) {
        // No admitted identity yet. Cancel a pending startup under the same
        // lock as on_activate, without publishing into an unrelated session.
        rearm_ = Rearm::Blocked;
        disable_requested_.store(true);
        response->message = "managed startup cancelled; inactive hardware sent no DISABLE; verify outputs";
      }
      return;
    }
    if (managed_drive_ && !disable_requested_.load() && active_.load() &&
      switch_hold_requested_.load() && switch_hold_started_.load() && first_hold_ack_ &&
      !safe_stop_requested_.load() && !motion_inhibited_.load() && drive_ready_locked())
    {
      rearm_ = Rearm::Stopping;
    }
    disable_requested_.store(true);
    if (!active_.load()) {
      // Activation has no write loop yet. This explicit user request also
      // invalidates an in-flight configure/lease transaction on the firmware.
      motor_mode_gate_.command_sequence(sequence_);
      if (++sequence_ == 0) {++sequence_;}
      msg::JointCommand stop;
      stop.header.stamp = node_->now();
      stop.sequence = sequence_;
      stop.mode = msg::JointCommand::MODE_DISABLE;
      disable_sequence_ = sequence_;
      command_publisher_->publish(stop);
    }
  }
  motor_control_cv_.notify_all();
  feedback_cv_.notify_all();
  response->success = true;
  response->message = "DISABLE requested; support the arm and wait for STM32 acknowledgement";
}

void MicroRosSystem::stop_executor()
{
  identification_manager_.reset();
  if (executor_) {
    executor_->cancel();
  }
  if (executor_thread_.joinable()) {
    executor_thread_.join();
  }
  if (executor_ && node_) {
    executor_->remove_node(node_);
  }
  executor_.reset();
  node_.reset();
}

bool MicroRosSystem::load_gains(const std::string & path)
{
  if (path.empty()) {
    return false;
  }
  const YAML::Node root = YAML::LoadFile(path);
  const auto load_group = [&root](const std::string & name, Gains & target) {
      const auto group = root[name];
      if (!group || !group["kp"] || !group["kd"] ||
        group["kp"].size() != kJointCount || group["kd"].size() != kJointCount)
      {
        throw std::runtime_error("invalid gains group: " + name);
      }
      for (std::size_t i = 0; i < kJointCount; ++i) {
        target.kp[i] = group["kp"][i].as<double>();
        target.kd[i] = group["kd"][i].as<double>();
      }
    };
  load_group("hold", hold_gains_);
  load_group("track", track_gains_);
  load_group("return", return_gains_);
  load_group("idle", idle_gains_);
  const auto limits = root["effort_limits"];
  if (!limits.IsSequence() || limits.size() != kJointCount) {
    throw std::runtime_error("effort_limits must contain 7 values");
  }
  for (std::size_t i = 0; i < kJointCount; ++i) {
    const double limit = limits[i].as<double>();
    if (!std::isfinite(limit) || limit < 0.0) {
      throw std::runtime_error("effort_limits must be finite and non-negative");
    }
    effort_limits_[i] = std::min(limit, kMitEffortLimits[i]);
  }
  return true;
}

bool MicroRosSystem::all_finite(const std::array<double, kJointCount> & values) const
{
  return std::all_of(values.begin(), values.end(), [](double value) {return std::isfinite(value);});
}

bool MicroRosSystem::configured_positions_differ(
  const std::array<double, kJointCount> & lhs,
  const std::array<double, kJointCount> & rhs) const
{
  return std::any_of(
    configured_protocol_indices_.begin(), configured_protocol_indices_.end(),
    [&lhs, &rhs](std::size_t index) {return lhs[index] != rhs[index];});
}

bool MicroRosSystem::configured_joints_at_zero() const
{
  return std::all_of(
    configured_protocol_indices_.begin(), configured_protocol_indices_.end(),
    [this](std::size_t index) {
      return std::abs(return_gains_.kp[index]) <= 1e-9 ||
             std::abs(state_position_[index]) <= zero_tolerance_;
    });
}

const MicroRosSystem::Gains & MicroRosSystem::selected_gains() const
{
  switch (command_mode_.load()) {
    case msg::JointCommand::MODE_TRACK:
      return track_gains_;
    case msg::JointCommand::MODE_RETURN:
      return return_gains_;
    case msg::JointCommand::MODE_DISABLE:
      return idle_gains_;
    default:
      return hold_gains_;
  }
}

}  // namespace microros_stm32h723_bridge
