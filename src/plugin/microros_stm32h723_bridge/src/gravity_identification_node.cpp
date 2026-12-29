// SPDX-License-Identifier: MIT
#include "microros_stm32h723_bridge/gravity_identification_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <thread>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "rcl_interfaces/msg/parameter.hpp"
#include "rcl_interfaces/msg/parameter_type.hpp"
#include "rcl_interfaces/msg/parameter_value.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rcl_interfaces/srv/set_parameters_atomically.hpp"
#include <filesystem>

namespace microros_stm32h723_bridge
{
namespace
{

using gravity_identification::kArmDof;
using gravity_identification::resolve_joint_mask;
using gravity_identification::joint_active;
using gravity_identification::fit_per_joint;

using gravity_identification::ArmValues;
using gravity_identification::MODE_URDF_90;
using gravity_identification::fresh_stamp;

int64_t stamp_ns(const std_msgs::msg::Header & header)
{
  const auto & stamp = header.stamp;
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) {return 0;}
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

double clamp_abs(double value, double limit)
{
  return std::clamp(value, -limit, limit);
}

std::string expand_home(const std::string & path)
{
  if (path.empty() || path[0] != '~') {
    return path;
  }
  const char * home = std::getenv("HOME");
  if (home == nullptr) {
    return path;
  }
  return std::string(home) + path.substr(1);
}

std::string iso8601_now_local()
{
  const auto now = std::chrono::system_clock::now();
  const std::time_t tt = std::chrono::system_clock::to_time_t(now);
  std::tm local_tm{};
  localtime_r(&tt, &local_tm);
  char buffer[64];
  std::strftime(buffer, sizeof(buffer), "%Y-%m-%dT%H:%M:%S%z", &local_tm);
  std::string text(buffer);
  // Insert colon in timezone offset: +0800 -> +08:00
  if (text.size() >= 5) {
    text.insert(text.size() - 2, ":");
  }
  return text;
}

}  // namespace

GravityIdentificationNode::GravityIdentificationNode(const rclcpp::NodeOptions & options)
: Node("gravity_identification", options)
{
  joint_names_ = declare_parameter<std::vector<std::string>>(
    "joints", {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"});
  model_urdf_path_ = declare_parameter<std::string>("model_urdf_path", "");
  command_topic_ = declare_parameter<std::string>("command_topic", "/stm32/joint_commands");
  state_topic_ = declare_parameter<std::string>("state_topic", "/stm32/joint_states");
  status_topic_ = declare_parameter<std::string>("status_topic", "/stm32/status");
  const auto drive_topic = declare_parameter<std::string>(
    "motor_control_status_topic", "/stm32/motor_control_status");
  default_yaml_path_ = declare_parameter<std::string>(
    "default_yaml_path", "~/.rebotarm/gravity_id_latest.yaml");
  controller_manager_name_ = declare_parameter<std::string>(
    "controller_manager_name", "/controller_manager");
  require_exclusive_bus_ = declare_parameter<bool>("require_exclusive_bus", true);
  attempt_controller_switch_ = declare_parameter<bool>("attempt_controller_switch", false);
  command_period_s_ = declare_parameter<double>("command_period_s", 0.02);
  position_tolerance_rad_ = declare_parameter<double>("position_tolerance_rad", 0.03);
  velocity_settle_threshold_ = declare_parameter<double>("velocity_settle_threshold", 0.02);
  minimum_model_span_nm_ = declare_parameter<double>("minimum_model_span_nm", 0.15);
  state_max_age_s_ = declare_parameter<double>("state_max_age_s", 0.25);
  capture_drift_rad_ = declare_parameter<double>("capture_drift_rad", 0.01);
  for (double value : {command_period_s_, position_tolerance_rad_, velocity_settle_threshold_,
      minimum_model_span_nm_, state_max_age_s_, capture_drift_rad_})
  {
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument("identification periods, thresholds and tolerances must be positive");
    }
  }

  auto effort_limits = declare_parameter<std::vector<double>>(
    "effort_limits", std::vector<double>(effort_limits_.begin(), effort_limits_.end()));
  auto track_kp = declare_parameter<std::vector<double>>(
    "track_kp", {40.0, 40.0, 40.0, 15.0, 15.0, 15.0});
  auto track_kd = declare_parameter<std::vector<double>>(
    "track_kd", {3.0, 3.0, 3.0, 1.5, 1.5, 1.5});
  auto hold_kp = declare_parameter<std::vector<double>>(
    "hold_kp", {20.0, 20.0, 20.0, 10.0, 10.0, 10.0});
  auto hold_kd = declare_parameter<std::vector<double>>(
    "hold_kd", {2.0, 2.0, 2.0, 1.5, 1.5, 1.5});
  auto pose_amplitudes = declare_parameter<std::vector<double>>(
    "pose_amplitudes", {0.45, 0.40, 0.45, 0.30, 0.25, 0.35});
  auto pose_centers = declare_parameter<std::vector<double>>(
    "pose_centers", {0.0, -0.70, -0.80, 0.0, 0.0, 0.0});
  prior_scales_ = declare_parameter<std::vector<double>>(
    "prior_gravity_scales", std::vector<double>(kArmDof, 1.0));
  prior_biases_ = declare_parameter<std::vector<double>>(
    "prior_torque_biases_nm", std::vector<double>(kArmDof, 0.0));

  if (joint_names_.size() != kArmDof || effort_limits.size() != kArmDof ||
    track_kp.size() != kArmDof || track_kd.size() != kArmDof ||
    hold_kp.size() != kArmDof || hold_kd.size() != kArmDof ||
    pose_amplitudes.size() != kArmDof || pose_centers.size() != kArmDof ||
    prior_scales_.size() != kArmDof || prior_biases_.size() != kArmDof)
  {
    throw std::runtime_error("gravity_identification parameters must all be length 6");
  }
  for (std::size_t i = 0; i < kArmDof; ++i) {
    if (joint_names_[i] != "joint" + std::to_string(i + 1) ||
      !std::isfinite(pose_amplitudes[i]) || !std::isfinite(pose_centers[i]) ||
      !std::isfinite(static_cast<float>(prior_scales_[i])) ||
      !std::isfinite(static_cast<float>(prior_biases_[i])))
    {
      throw std::invalid_argument("expected joint1..joint6 and finite poses and priors");
    }
    for (double value : {effort_limits[i], track_kp[i], track_kd[i], hold_kp[i], hold_kd[i]}) {
      if (!std::isfinite(static_cast<float>(value)) || value < 0.0) {
        throw std::invalid_argument("expected finite nonnegative gains and effort limits");
      }
    }
    effort_limits_[i] = effort_limits[i];
    track_kp_[i] = track_kp[i];
    track_kd_[i] = track_kd[i];
    hold_kp_[i] = hold_kp[i];
    hold_kd_[i] = hold_kd[i];
    pose_amplitudes_[i] = pose_amplitudes[i];
    pose_centers_[i] = pose_centers[i];
  }

  if (model_urdf_path_.empty()) {
    model_urdf_path_ =
      ament_index_cpp::get_package_share_directory("rebotarm_gazebo") + "/urdf/rebotarm.urdf";
  }
  gravity_identification::table::verify_geometry(
    model_urdf_path_, ament_index_cpp::get_package_share_directory("rebotarm_gazebo"));
  gravity_.initialize(model_urdf_path_, joint_names_);
  try {
    gravity_identification::ArmRanges urdf;
    for (std::size_t j = 0; j < kArmDof; ++j) {
      const auto limits = gravity_.revolute_limits(j);
      urdf[j] = {limits.first, limits.second};
    }
    wide_ranges_ = gravity_identification::wide_ranges(urdf);
    wide_preview_ = gravity_identification::preview(wide_ranges_);
  } catch (const std::exception & error) {
    RCLCPP_WARN(get_logger(), "Wide gravity mode unavailable: %s", error.what());
  }

  const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
  command_publisher_ = create_publisher<msg::JointCommand>(command_topic_, qos);
  state_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
    state_topic_, qos,
    std::bind(&GravityIdentificationNode::joint_state_callback, this, std::placeholders::_1));
  status_subscription_ = create_subscription<msg::HardwareStatus>(
    status_topic_, qos,
    std::bind(&GravityIdentificationNode::status_callback, this, std::placeholders::_1));
  drive_subscription_ = create_subscription<msg::MotorControlStatus>(
    drive_topic, qos,
    std::bind(&GravityIdentificationNode::drive_callback, this, std::placeholders::_1));
  command_timer_ = create_wall_timer(
    std::chrono::duration<double>(command_period_s_),
    std::bind(&GravityIdentificationNode::command_timer_callback, this));

  using namespace std::placeholders;
  action_server_ = rclcpp_action::create_server<GravityIdentification>(
    this,
    gravity_identification::ACTION_SERVER_NAME,
    std::bind(&GravityIdentificationNode::handle_goal, this, _1, _2),
    std::bind(&GravityIdentificationNode::handle_cancel, this, _1),
    std::bind(&GravityIdentificationNode::handle_accepted, this, _1));

  RCLCPP_INFO(
    get_logger(),
    "StartGravityID ready (model=%s command=%s state=%s). "
    "Run without MicroRosSystem write path (state_only or stop controller_manager).",
    model_urdf_path_.c_str(), command_topic_.c_str(), state_topic_.c_str());
}

rclcpp_action::GoalResponse GravityIdentificationNode::handle_goal(
  const rclcpp_action::GoalUUID &,
  std::shared_ptr<const GravityIdentification::Goal> goal)
{
  if (session_active_.load()) {
    RCLCPP_WARN(get_logger(), "Rejecting StartGravityID: session already active");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (goal->mode == GravityIdentification::Goal::MODE_PAYLOAD_SUBMODE) {
    RCLCPP_WARN(
      get_logger(),
      "Rejecting PAYLOAD_SUBMODE: v1 only supports FULL_ARM_GRAVITY "
      "(use joint4_calibration_controller for payload)");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (goal->max_effort_nm > gravity_identification::kIdentificationEffortLimits[0]) {
    RCLCPP_WARN(get_logger(), "Rejecting StartGravityID: max_effort_nm exceeds 28 Nm");
    return rclcpp_action::GoalResponse::REJECT;
  }
  const int mode = gravity_identification::standalone_mode(
    goal->mode, goal->pose_set_id, wide_preview_, goal->max_effort_nm);
  if (mode >= 0 && !gravity_identification::matches_table_preset(
      pose_centers_, pose_amplitudes_, mode == MODE_URDF_90))
  {
    RCLCPP_WARN(get_logger(), "V2 standard gravity path requires stock pose_centers and pose_amplitudes");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (mode < 0 || (mode == MODE_URDF_90 &&
    (goal->max_velocity_rad_s < 0.001F || goal->max_velocity_rad_s > 0.15F)))
  {
    RCLCPP_WARN(get_logger(), "Rejected identification mode, effort, wide speed or range preview for mode=%u", goal->mode);
    return rclcpp_action::GoalResponse::REJECT;
  }
  for (float value : {goal->settle_time_s, goal->capture_window_s, goal->max_effort_nm,
      goal->max_velocity_rad_s, goal->command_timeout_ms})
  {
    if (!std::isfinite(value) || value < 0.0F) {return rclcpp_action::GoalResponse::REJECT;}
  }
  if ((goal->joint_mask & ~gravity_identification::DEFAULT_JOINT_MASK) ||
    goal->capture_window_s > 60.0F || goal->settle_time_s > 60.0F)
  {
    return rclcpp_action::GoalResponse::REJECT;
  }
  // Reserve before starting the worker, so a second goal or early cancel cannot race it.
  if (session_active_.exchange(true)) {return rclcpp_action::GoalResponse::REJECT;}
  std::lock_guard<std::mutex> lock(abort_mutex_);
  abort_requested_.store(false);
  abort_reason_.clear();
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse GravityIdentificationNode::handle_cancel(
  const std::shared_ptr<GoalHandle>)
{
  request_abort("action canceled");
  return rclcpp_action::CancelResponse::ACCEPT;
}

void GravityIdentificationNode::handle_accepted(const std::shared_ptr<GoalHandle> goal_handle)
{
  auto self = std::static_pointer_cast<GravityIdentificationNode>(shared_from_this());
  std::thread([self, goal_handle]() {
      try {
        self->execute(goal_handle);
      } catch (const std::exception & error) {
        // A service exception or a canceled Action transport must not leave
        // the timer repeating the last TRACK frame.
        self->request_abort(error.what());
        self->disarm_session();
        RCLCPP_ERROR(self->get_logger(), "Gravity identification interrupted: %s", error.what());
        if (rclcpp::ok() && goal_handle->is_active()) {
          auto result = std::make_shared<GravityIdentification::Result>();
          result->success = false;
          result->message = error.what();
          try {
            if (goal_handle->is_canceling()) {goal_handle->canceled(result);}
            else {goal_handle->abort(result);}
          } catch (const std::exception & transport_error) {
            RCLCPP_ERROR(self->get_logger(), "Cannot report abort: %s", transport_error.what());
          }
        }
        self->session_active_.store(false);
      }
    }).detach();
}

void GravityIdentificationNode::execute(const std::shared_ptr<GoalHandle> goal_handle)
{
  const auto goal_msg = goal_handle->get_goal();
  SessionGoal goal;
  goal.joint_mask = resolve_joint_mask(goal_msg->joint_mask);
  goal.mode = gravity_identification::standalone_mode(
    goal_msg->mode, goal_msg->pose_set_id, wide_preview_, goal_msg->max_effort_nm);
  goal.settle_time_s = goal_msg->settle_time_s > 0.0F ? goal_msg->settle_time_s : 1.5;
  goal.capture_window_s = goal_msg->capture_window_s > 0.0F ? goal_msg->capture_window_s : 1.0;
  goal.write_yaml = goal_msg->write_yaml;
  goal.hot_reload = goal_msg->hot_reload;
  goal.output_yaml_path = goal_msg->output_yaml_path.empty() ?
    default_yaml_path_ : goal_msg->output_yaml_path;
  goal.max_effort_nm = goal_msg->max_effort_nm > 0.0F ? goal_msg->max_effort_nm : 10.0;
  goal.max_velocity_rad_s =
    goal_msg->max_velocity_rad_s > 0.0F ? goal_msg->max_velocity_rad_s : 0.15;
  if (goal.mode == MODE_URDF_90) {
    goal.max_velocity_rad_s = std::min(0.15, goal.max_velocity_rad_s);
  }
  goal.command_timeout_ms =
    goal_msg->command_timeout_ms > 0.0F ? goal_msg->command_timeout_ms : 100.0;
  goal.lock_gripper = goal_msg->lock_gripper;
  active_joint_mask_ = goal.joint_mask;

  auto result = std::make_shared<GravityIdentification::Result>();
  result->gravity_scales.assign(kArmDof, 1.0F);
  result->torque_biases_nm.assign(kArmDof, 0.0F);
  result->rmse_per_joint.assign(kArmDof, 0.0F);
  result->success = false;
  result->fault_code = 0;
  result->rmse_total = 0.0F;

  bool armed = false;
  const auto fail = [&](const std::string & message, uint16_t fault = 0) {
      const auto reason = abort_requested_.load() ? abort_reason() : message;
      if (armed) {abort_to_hold(reason);}
      publish_feedback(goal_handle, GravityIdentification::Feedback::PHASE_FAILED, 0, 0, reason);
      result->success = false;
      {
        std::lock_guard<std::mutex> lock(status_mutex_);
        result->fault_code = latest_status_.fault_code ? latest_status_.fault_code : fault;
      }
      result->message = reason;
      if (goal_handle->is_canceling()) {goal_handle->canceled(result);}
      else {goal_handle->abort(result);}
      if (armed) {disarm_session();}
      session_active_.store(false);
    };

  publish_feedback(
    goal_handle, GravityIdentification::Feedback::PHASE_ARMING, 0, 0, "arming session");
  std::string message;
  // Check observability on the actual URDF before taking control. In particular,
  // a vertical base axis cannot provide a gravity scale, even with a full sweep.
  std::vector<ArmValues> poses;
  std::vector<std::vector<double>> predicted(kArmDof);
  try {
    poses = gravity_identification::gravity_poses(
      pose_centers_, pose_amplitudes_, goal.mode == MODE_URDF_90 ? &wide_ranges_ : nullptr);
    for (std::size_t i = 1; i < poses.size(); ++i) {
      check_segment(poses[i - 1], poses[i], goal, i + 1);
    }
    for (const auto & pose : poses) {
      const auto torque = gravity_.compute(std::vector<double>(pose.begin(), pose.end()));
      for (std::size_t j = 0; j < kArmDof; ++j) {predicted[j].push_back(torque[j]);}
    }
  } catch (const std::exception & error) {
    fail(std::string("preflight model failed: ") + error.what());
    return;
  }
  const auto preflight = fit_per_joint(
    goal.joint_mask, predicted, predicted, minimum_model_span_nm_, prior_scales_, prior_biases_);
  if (!preflight.success) {
    fail(preflight.message + "; select only observable axes, no motion started");
    return;
  }
  if (!arm_session(goal, poses.front(), message)) {
    {
      std::lock_guard<std::mutex> lock(status_mutex_);
      armed = drive_boot_ != 0;
    }
    fail(message);
    return;
  }

  armed = true;
  publish_feedback(
    goal_handle, GravityIdentification::Feedback::PHASE_ARMED, 0, 0, "armed; starting poses");
  const uint16_t pose_count = static_cast<uint16_t>(poses.size());
  std::vector<PoseSample> samples;
  samples.reserve(poses.size());

  for (uint16_t pose_index = 0; pose_index < pose_count; ++pose_index) {
    if (abort_requested_.load() || goal_handle->is_canceling()) {
      fail(abort_reason());
      return;
    }
    if (!move_to_pose(poses[pose_index], goal, goal_handle, pose_index, pose_count, message)) {
      fail(message);
      return;
    }
    PoseSample sample;
    if (!settle_and_capture(poses[pose_index], goal, goal_handle, pose_index, pose_count, sample, message)) {
      fail(message);
      return;
    }
    samples.push_back(sample);
  }

  publish_feedback(
    goal_handle, GravityIdentification::Feedback::PHASE_FITTING, pose_count, pose_count,
    "fitting per-joint scale/bias");

  std::vector<std::vector<double>> model(kArmDof);
  std::vector<std::vector<double>> meas(kArmDof);
  for (const auto & sample : samples) {
    for (std::size_t j = 0; j < kArmDof; ++j) {
      if (!joint_active(goal.joint_mask, j)) {
        continue;
      }
      model[j].push_back(sample.model_effort[j]);
      meas[j].push_back(sample.measured_effort[j]);
    }
  }

  const auto fit = fit_per_joint(
    goal.joint_mask, model, meas, minimum_model_span_nm_, prior_scales_, prior_biases_);
  if (!fit.success) {
    fail(fit.message);
    return;
  }

  for (std::size_t j = 0; j < kArmDof; ++j) {
    result->gravity_scales[j] = static_cast<float>(fit.gravity_scales[j]);
    result->torque_biases_nm[j] = static_cast<float>(fit.torque_biases_nm[j]);
    result->rmse_per_joint[j] = static_cast<float>(fit.rmse_per_joint[j]);
  }
  result->rmse_total = static_cast<float>(fit.rmse_total);

  publish_feedback(
    goal_handle, GravityIdentification::Feedback::PHASE_WRITING, pose_count, pose_count,
    "writing YAML / hot_reload", nullptr, static_cast<float>(fit.rmse_total));

  if (abort_requested_.load() || goal_handle->is_canceling()) {fail(abort_reason()); return;}
  if (goal.write_yaml) {
    std::string yaml_path;
    if (!write_yaml_file(goal, fit, pose_count, yaml_path, message)) {
      fail(message);
      return;
    }
    result->yaml_path = yaml_path;
  }

  if (abort_requested_.load() || goal_handle->is_canceling()) {fail(abort_reason()); return;}
  if (goal.hot_reload) {
    std::string reload_message;
    bool confirmed = false;
    try {
      confirmed = try_hot_reload(fit, reload_message);
    } catch (const std::exception & error) {
      reload_message = std::string("parameter update unconfirmed: ") + error.what();
    }
    if (!confirmed) {
      // Honest soft-fail: YAML may still be written; document manual reload.
      RCLCPP_WARN(get_logger(), "hot_reload deferred: %s", reload_message.c_str());
      result->message = fit.message + "; hot_reload deferred: " + reload_message;
    } else {
      result->message = fit.message + "; hot_reload ok";
    }
  } else {
    result->message = fit.message;
  }

  if (abort_requested_.load() || goal_handle->is_canceling()) {fail(abort_reason()); return;}
  abort_to_hold("session complete");
  publish_feedback(
    goal_handle, GravityIdentification::Feedback::PHASE_DONE, pose_count, pose_count,
    result->message, nullptr, static_cast<float>(fit.rmse_total));
  result->success = true;
  result->fault_code = 0;
  goal_handle->succeed(result);
  disarm_session();
  session_active_.store(false);
}

void GravityIdentificationNode::request_abort(const std::string & reason)
{
  std::lock_guard<std::mutex> lock(abort_mutex_);
  if (!abort_requested_.load()) {
    abort_reason_ = reason;
    abort_requested_.store(true);
  }
}

std::string GravityIdentificationNode::abort_reason()
{
  std::lock_guard<std::mutex> lock(abort_mutex_);
  return abort_reason_.empty() ? "action canceled" : abort_reason_;
}

void GravityIdentificationNode::joint_state_callback(
  const sensor_msgs::msg::JointState::SharedPtr message)
{
  const auto stamp = stamp_ns(message->header);
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!fresh_stamp(stamp, now().nanoseconds(), state_max_age_s_) ||
    stamp <= latest_state_stamp_) {return;}
  state_valid_ = gravity_identification::decode_state(
    joint_names_, message->name, message->position, message->velocity, message->effort,
    latest_position_, latest_velocity_, latest_effort_, latest_gripper_);
  if (!state_valid_) {
    if (session_active_.load()) {request_abort("incomplete or invalid JointState");}
    return;
  }
  // Latch even one low frame between samples. The command timer sees the
  // abort before issuing another track command and switches to HOLD.
  if (session_active_.load()) {
    const auto h = gravity_identification::table::minimum(latest_position_);
    constexpr double limit = gravity_identification::table::kLiveMm;
    if (!(h.mm >= limit)) {request_abort(gravity_identification::table::violation(h, limit));}
  }
  // The sampling worker runs more slowly than JointState. Preserve even a
  // one-frame motion excursion between two otherwise stationary snapshots.
  if (std::any_of(latest_velocity_.begin(), latest_velocity_.end(),
    [this](double v) {return std::abs(v) > velocity_settle_threshold_;}))
  {
    last_motion_stamp_ = stamp;
  }
  latest_state_stamp_ = stamp;
  state_receipt_ = std::chrono::steady_clock::now();
}

void GravityIdentificationNode::status_callback(const msg::HardwareStatus::SharedPtr message)
{
  const auto stamp = stamp_ns(message->header);
  std::lock_guard<std::mutex> lock(status_mutex_);
  if (!fresh_stamp(stamp, now().nanoseconds(), state_max_age_s_) ||
    stamp <= latest_status_stamp_) {return;}
  latest_status_ = *message;
  latest_status_stamp_ = stamp;
  status_receipt_ = std::chrono::steady_clock::now();
  status_valid_ = true;
  if (session_active_.load() && message->fault_code != 0) {
    request_abort("firmware fault_code=" + std::to_string(message->fault_code));
  }
}

void GravityIdentificationNode::drive_callback(const msg::MotorControlStatus::SharedPtr message)
{
  MotorModeGate::Snapshot next;
  next.protocol_version = message->protocol_version;
  next.boot_id = message->boot_id;
  next.source_stamp = stamp_ns(message->header);
  next.control_epoch = message->control_epoch;
  next.last_command_sequence = message->last_command_sequence;
  next.owner_source_id = message->owner_source_id;
  next.lease_id = message->lease_id;
  next.enabled_joint_mask = message->enabled_joint_mask;
  next.disabled_verified = message->disabled_verified;
  next.verified_joint_mask = message->verified_joint_mask;
  next.control_modes = message->control_modes;
  next.switching = message->switching;
  next.operation_state = message->operation_state;
  next.mode = message->mode;
  next.fault_code = message->fault_code;
  next.error_code = message->error_code;
  std::lock_guard<std::mutex> lock(status_mutex_);
  drive_gate_.observe(next, std::chrono::steady_clock::now());
  if (session_active_.load() && drive_boot_) {
    std::string reason;
    MotorModeGate::Snapshot snapshot;
    if (!drive_ready_locked(snapshot, reason)) {request_abort(reason);}
  }
}

// All V1 commands address seven drives, irrespective of the *fit* mask.
bool GravityIdentificationNode::drive_ready_locked(
  MotorModeGate::Snapshot & snapshot, std::string & reason)
{
  const auto at = std::chrono::steady_clock::now();
  const auto ros_now = now().nanoseconds();
  const auto timeout = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::duration<double>(state_max_age_s_));
  if (!status_valid_ || latest_status_.fault_code || latest_status_.active_joint_mask != 0x7fU ||
    at - status_receipt_ >= timeout || !fresh_stamp(latest_status_stamp_, ros_now, state_max_age_s_))
  {
    reason = "fresh, fault-free seven-axis HardwareStatus required";
    return false;
  }
  if (const auto error = drive_gate_.mit_rejection(0x7fU, true, at, timeout)) {
    reason = error;
    return false;
  }
  if (!drive_gate_.fresh_snapshot(snapshot, at, timeout) ||
    !fresh_stamp(snapshot.source_stamp, ros_now, state_max_age_s_) ||
    (drive_boot_ && (drive_boot_ != snapshot.boot_id || drive_epoch_ != snapshot.control_epoch)))
  {
    reason = "MotorControlStatus expired or drive identity changed";
    return false;
  }
  return true;
}

bool GravityIdentificationNode::exclusive_bus()
{
  // The Desk bridge keeps its publishers for emergency DISABLE. A live
  // MicroRosSystem, even with no active controller, can still send HOLD.
  for (const std::string suffix : {"", "_masked", "_v2"}) {
    bool self = false;
    for (const auto & info : get_publishers_info_by_topic(command_topic_ + suffix)) {
      if (info.node_name() == "easy_debug_bridge") {continue;}
      if (suffix.empty() && !self && info.node_name() == get_name() &&
        info.node_namespace() == get_namespace())
      {
        self = true;
        continue;
      }
      return false;
    }
  }
  return true;
}

void GravityIdentificationNode::command_timer_callback()
{
  std::scoped_lock lock(command_mutex_, status_mutex_);
  if (!command_streaming_) {return;}
  MotorModeGate::Snapshot drive;
  std::string reason;
  if (!drive_ready_locked(drive, reason) || !command_publisher_->get_subscription_count() ||
    static_cast<int32_t>(drive.last_command_sequence - command_sequence_) > 0 ||
    static_cast<int32_t>(latest_status_.last_command_sequence - command_sequence_) > 0 ||
    (first_hold_ && ((drive.mode == msg::JointCommand::MODE_DISABLE &&
    static_cast<int32_t>(drive.last_command_sequence - first_hold_) >= 0) ||
    (latest_status_.mode == msg::JointCommand::MODE_DISABLE &&
    static_cast<int32_t>(latest_status_.last_command_sequence - first_hold_) >= 0))))
  {
    // Never re-enable following external DISABLE or a loss of drive ownership.
    command_streaming_ = false;
    request_abort(reason.empty() ? "command bus changed or externally disabled" : reason);
    return;
  }
  ArmValues p{}, v{}, e{};
  if (!snapshot_state(p, v, e, state_max_age_s_)) {request_abort("lost JointState freshness");}
  if (abort_requested_.load()) {
    command_mode_ = msg::JointCommand::MODE_HOLD;
    command_velocity_.fill(0.0);
    command_effort_.fill(0.0);
  }
  msg::JointCommand command;
  command.header.stamp = now();
  command.sequence = ++command_sequence_;
  if (command.sequence == 0) {
    command.sequence = ++command_sequence_;
  }
  if (!first_hold_) {first_hold_ = command.sequence;}
  command.mode = command_mode_;
  for (std::size_t i = 0; i < 7; ++i) {
    command.position[i] = 0.0F;
    command.velocity[i] = 0.0F;
    command.kp[i] = 0.0F;
    command.kd[i] = 0.0F;
    command.effort[i] = 0.0F;
  }
  const bool is_hold = command_mode_ == msg::JointCommand::MODE_HOLD;
  for (std::size_t i = 0; i < kArmDof; ++i) {
    command.position[i] = command_wide_ ?
      gravity_identification::wire_position(command_position_[i], wide_ranges_[i]) :
      static_cast<float>(command_position_[i]);
    command.velocity[i] = static_cast<float>(command_velocity_[i]);
    command.kp[i] = static_cast<float>(is_hold ? hold_kp_[i] : track_kp_[i]);
    command.kd[i] = static_cast<float>(is_hold ? hold_kd_[i] : track_kd_[i]);
    // Identification HOLD is intentionally torque-free, even on feed-forward firmware.
    command.effort[i] = is_hold ? 0.0F : static_cast<float>(command_effort_[i]);
  }
  if (gripper_locked_) {
    command.position[6] = static_cast<float>(gripper_hold_position_);
    command.velocity[6] = 0.0F;
    command.kp[6] = is_hold ? 2.0F : 100.0F;
    command.kd[6] = 3.0F;
    command.effort[6] = 0.0F;
  }
  command_publisher_->publish(command);
}

bool GravityIdentificationNode::arm_session(
  const SessionGoal & goal, const ArmValues & first, std::string & message)
{
  if (require_exclusive_bus_ && !exclusive_bus()) {
    message = "another command publisher is present; use state_only:=true";
    return false;
  }
  if (attempt_controller_switch_ && !deactivate_competing_controllers(message)) {return false;}

  ArmValues position{}, velocity{}, effort{};
  double gripper = 0.0;
  if (!snapshot_state(position, velocity, effort, state_max_age_s_, nullptr, &gripper) ||
    !gravity_identification::stationary(position, position, velocity, velocity_settle_threshold_, capture_drift_rad_) ||
    (goal.lock_gripper && !std::isfinite(gripper)))
  {
    message = "fresh stationary JointState required including the gripper when locked";
    return false;
  }
  try {
    check_segment(position, first, goal, 1);
  } catch (const std::exception & error) {
    message = std::string("approach preflight failed: ") + error.what();
    return false;
  }
  {
    std::scoped_lock lock(status_mutex_, command_mutex_);
    MotorModeGate::Snapshot drive;
    if (!drive_ready_locked(drive, message)) {return false;}
    if (abort_requested_.load() || !command_publisher_->get_subscription_count() ||
      drive.mode != msg::JointCommand::MODE_DISABLE || !drive.disabled_verified ||
      drive.enabled_joint_mask || !drive.last_command_sequence ||
      drive.mode != latest_status_.mode ||
      drive.last_command_sequence != latest_status_.last_command_sequence)
    {
      message = "need command subscriber and matching verified DISABLE sequence on both status streams";
      return false;
    }
    command_sequence_ = drive.last_command_sequence;
    drive_boot_ = drive.boot_id;
    drive_epoch_ = drive.control_epoch;
    first_hold_ = 0;
    command_position_ = position;
    command_velocity_.fill(0.0);
    command_effort_.fill(0.0);
    command_mode_ = msg::JointCommand::MODE_HOLD;
    gripper_locked_ = goal.lock_gripper;
    gripper_hold_position_ = gripper_locked_ ? gripper : 0.0;
    command_wide_ = goal.mode == MODE_URDF_90;
    command_streaming_ = true;
  }
  // Never advance to TRACK until fresh feedback has acknowledged this session.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (!abort_requested_.load() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    std::scoped_lock lock(status_mutex_, command_mutex_);
    MotorModeGate::Snapshot drive;
    if (!drive_ready_locked(drive, message)) {return false;}
    if (first_hold_ && drive.mode == msg::JointCommand::MODE_HOLD &&
      latest_status_.mode == msg::JointCommand::MODE_HOLD && drive.enabled_joint_mask == 0x7fU &&
      static_cast<int32_t>(drive.last_command_sequence - first_hold_) >= 0 &&
      static_cast<int32_t>(latest_status_.last_command_sequence - first_hold_) >= 0)
    {
      return true;
    }
  }
  message = "initial HOLD not acknowledged";
  return false;
}

void GravityIdentificationNode::disarm_session()
{
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    command_mode_ = msg::JointCommand::MODE_HOLD;
    command_velocity_.fill(0.0);
    command_effort_.fill(0.0);
    // Keep streaming HOLD briefly so firmware does not see command loss, then stop.
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  std::scoped_lock lock(command_mutex_, status_mutex_);
  command_streaming_ = false;
  drive_boot_ = 0;
}

void GravityIdentificationNode::publish_hold_command()
{
  std::array<double, kArmDof> position{};
  std::array<double, kArmDof> velocity{};
  std::array<double, kArmDof> effort{};
  if (snapshot_state(position, velocity, effort, 1.0)) {
    std::lock_guard<std::mutex> lock(command_mutex_);
    command_position_ = position;
  }
  std::lock_guard<std::mutex> lock(command_mutex_);
  command_velocity_.fill(0.0);
  command_effort_.fill(0.0);
  command_mode_ = msg::JointCommand::MODE_HOLD;
}

void GravityIdentificationNode::publish_track_command(
  const std::array<double, kArmDof> & position,
  const std::array<double, kArmDof> & velocity,
  const std::array<double, kArmDof> & effort,
  bool)
{
  std::lock_guard<std::mutex> lock(command_mutex_);
  command_position_ = position;
  command_velocity_ = velocity;
  command_effort_ = effort;
  command_mode_ = msg::JointCommand::MODE_TRACK;
}

void GravityIdentificationNode::abort_to_hold(const std::string & reason)
{
  RCLCPP_WARN(get_logger(), "StartGravityID -> HOLD: %s", reason.c_str());
  publish_hold_command();
}

bool GravityIdentificationNode::move_to_pose(
  const std::array<double, kArmDof> & target,
  const SessionGoal & goal,
  const std::shared_ptr<GoalHandle> & goal_handle,
  uint16_t pose_index,
  uint16_t pose_count,
  std::string & message)
{
  publish_feedback(
    goal_handle, GravityIdentification::Feedback::PHASE_MOVING, pose_index, pose_count,
    "moving to pose " + std::to_string(pose_index));

  std::array<double, kArmDof> start{};
  std::array<double, kArmDof> velocity{};
  std::array<double, kArmDof> effort{};
  if (!snapshot_state(start, velocity, effort, state_max_age_s_)) {
    message = "lost joint state while moving";
    return false;
  }

  const bool wide = goal.mode == MODE_URDF_90;
  try {
    check_segment(start, target, goal, pose_index + 1);
  } catch (const std::exception & error) {
    message = std::string("segment preflight failed: ") + error.what();
    return false;
  }
  const double max_delta = gravity_identification::largest_delta(start, target);
  // For the wide path the cubic peaks at 1.5 times the average speed.
  const double duration = std::max(1.0, wide ? 1.5 * max_delta / goal.max_velocity_rad_s :
    max_delta / std::max(goal.max_velocity_rad_s, 1e-3));
  const auto start_time = std::chrono::steady_clock::now();

  while (true) {
    if (abort_requested_.load() || goal_handle->is_canceling()) {
      message = abort_reason();
      return false;
    }
    ArmValues current{};
    if (!snapshot_state(current, velocity, effort, state_max_age_s_)) {
      message = "lost joint state during move";
      return false;
    }
    const double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_time).count();
    if (wide && !gravity_identification::inside(current, wide_ranges_)) {
      message = "measured position outside wide range during motion";
      return false;
    }
    const double progress = std::clamp(elapsed / duration, 0.0, 1.0);
    const double alpha = wide ? gravity_identification::smooth_fraction(progress) : progress;
    const double rate = wide ? gravity_identification::smooth_rate(progress) : 1.0;
    std::array<double, kArmDof> command_position{};
    std::array<double, kArmDof> command_velocity{};
    for (std::size_t j = 0; j < kArmDof; ++j) {
      command_position[j] = wide && progress >= 1.0 ?
        target[j] : start[j] + alpha * (target[j] - start[j]);
      command_velocity[j] = alpha >= 1.0 ? 0.0 :
        clamp_abs(rate * (target[j] - start[j]) / duration, goal.max_velocity_rad_s);
    }

    std::vector<double> model;
    try {
      gravity_identification::table::require_clearance(
        current, gravity_identification::table::kLiveMm, pose_index + 1);
      gravity_identification::table::require_clearance(
        command_position, gravity_identification::table::kLiveMm, pose_index + 1);
      model = gravity_.compute(
        std::vector<double>(command_position.begin(), command_position.end()));
      check_model_effort(model, goal.max_effort_nm);
    } catch (const std::exception & error) {
      message = std::string("gravity model failed: ") + error.what();
      return false;
    }
    std::array<double, kArmDof> model_effort{};
    for (std::size_t j = 0; j < kArmDof; ++j) {
      model_effort[j] = model[j];
    }
    const auto limited = clamp_effort(model_effort, goal.max_effort_nm);
    publish_track_command(command_position, command_velocity, limited, goal.lock_gripper);
    publish_feedback(
      goal_handle, GravityIdentification::Feedback::PHASE_MOVING, pose_index, pose_count,
      "moving to pose " + std::to_string(pose_index));

    if (alpha >= 1.0) {
      bool reached = true;
      for (std::size_t j = 0; j < kArmDof; ++j) {
        if (std::abs(current[j] - target[j]) > position_tolerance_rad_) {
          reached = false;
          break;
        }
      }
      if (reached) {return true;}
      if (elapsed > duration + 2.0) {
        message = "pose " + std::to_string(pose_index) + " not reached within tolerance";
        return false;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
}

bool GravityIdentificationNode::settle_and_capture(
  const ArmValues & target,
  const SessionGoal & goal,
  const std::shared_ptr<GoalHandle> & goal_handle,
  uint16_t pose_index,
  uint16_t pose_count,
  PoseSample & sample,
  std::string & message)
{
  publish_feedback(
    goal_handle, GravityIdentification::Feedback::PHASE_HOLD_SETTLE, pose_index, pose_count,
    "settling (TRACK@v≈0 + gravity FF)");

  using Clock = std::chrono::steady_clock;
  const auto settle_deadline = Clock::now() + std::chrono::duration<double>(goal.settle_time_s + 5.0);
  Clock::time_point quiet_since{};
  Clock::time_point capture_start{};
  ArmValues reference{};
  int64_t last_stamp = 0;
  std::vector<PoseSample> readings;
  while (true) {
    const auto at = Clock::now();
    if (abort_requested_.load() || goal_handle->is_canceling()) {
      message = abort_reason();
      return false;
    }
    if (capture_start != Clock::time_point{}) {
      if (at - capture_start >= std::chrono::duration<double>(goal.capture_window_s)) {break;}
    } else if (at >= settle_deadline) {
      message = "failed to settle for the full requested interval";
      return false;
    }
    PoseSample reading;
    ArmValues velocity{};
    int64_t stamp = 0, motion_stamp = 0;
    if (!snapshot_state(reading.position, velocity, reading.measured_effort,
      state_max_age_s_, &stamp, nullptr, &motion_stamp))
    {
      message = "lost joint state during settle or capture";
      return false;
    }
    if (goal.mode == MODE_URDF_90 && !gravity_identification::inside(reading.position, wide_ranges_)) {
      message = "measured position outside wide range during static capture";
      return false;
    }
    if (stamp == last_stamp) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }
    const bool moved = last_stamp != 0 && motion_stamp > last_stamp;
    last_stamp = stamp;
    if (quiet_since == Clock::time_point{}) {reference = reading.position;}
    const bool still = !moved && gravity_identification::stationary(
      reading.position, reference, velocity, velocity_settle_threshold_, capture_drift_rad_);
    if (capture_start != Clock::time_point{} && !still) {
      message = "motion detected during static capture";
      return false;
    }
    try {
      gravity_identification::table::require_clearance(
        reading.position, gravity_identification::table::kLiveMm, pose_index + 1);
      const auto model = gravity_.compute(
        std::vector<double>(reading.position.begin(), reading.position.end()));
      check_model_effort(model, goal.max_effort_nm);
      for (std::size_t j = 0; j < kArmDof; ++j) {
        if (!std::isfinite(model[j])) {throw std::runtime_error("nonfinite model torque");}
        reading.model_effort[j] = model[j];
      }
    } catch (const std::exception & error) {
      message = std::string("gravity model failed: ") + error.what();
      return false;
    }
    // The timer may not have sent the last interpolation point yet. Keep
    // the wide target through settling, but fit the measured position.
    publish_track_command(
      goal.mode == MODE_URDF_90 ? target : reading.position, {},
      clamp_effort(reading.model_effort, goal.max_effort_nm), goal.lock_gripper);
    if (!still) {
      quiet_since = {};
    } else if (quiet_since == Clock::time_point{}) {
      quiet_since = at;
    } else if (at - quiet_since >= std::chrono::duration<double>(goal.settle_time_s)) {
      if (capture_start == Clock::time_point{}) {capture_start = at;}
      readings.push_back(reading);
    }
    const bool capturing = capture_start != Clock::time_point{};
    publish_feedback(
      goal_handle,
      capturing ? GravityIdentification::Feedback::PHASE_CAPTURING :
      GravityIdentification::Feedback::PHASE_HOLD_SETTLE, pose_index, pose_count,
      capturing ? "capturing" : "settling", &reading);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  if (readings.size() < 5) {
    message = "capture needs at least five distinct stationary JointState frames";
    return false;
  }
  for (std::size_t j = 0; j < kArmDof; ++j) {
    std::vector<double> positions, measured, model;
    for (const auto & reading : readings) {
      positions.push_back(reading.position[j]);
      measured.push_back(reading.measured_effort[j]);
      model.push_back(reading.model_effort[j]);
    }
    sample.position[j] = gravity_identification::median(positions);
    sample.measured_effort[j] = gravity_identification::median(measured);
    sample.model_effort[j] = gravity_identification::median(model);
  }
  return true;
}

void GravityIdentificationNode::publish_feedback(
  const std::shared_ptr<GoalHandle> & goal_handle,
  uint8_t phase,
  uint16_t pose_index,
  uint16_t pose_count,
  const std::string & message,
  const PoseSample * sample,
  float rmse_running)
{
  auto feedback = std::make_shared<GravityIdentification::Feedback>();
  feedback->phase = phase;
  feedback->pose_index = pose_index;
  feedback->pose_count = pose_count;
  feedback->active_joint_mask = active_joint_mask_;
  feedback->residual_nm.assign(kArmDof, 0.0F);
  feedback->measured_effort_nm.assign(kArmDof, 0.0F);
  feedback->model_effort_nm.assign(kArmDof, 0.0F);
  feedback->rmse_running = rmse_running;
  feedback->message = message;
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    feedback->fault_code = status_valid_ ? latest_status_.fault_code : 0;
  }
  if (sample != nullptr) {
    for (std::size_t j = 0; j < kArmDof; ++j) {
      feedback->measured_effort_nm[j] = static_cast<float>(sample->measured_effort[j]);
      feedback->model_effort_nm[j] = static_cast<float>(sample->model_effort[j]);
      feedback->residual_nm[j] = static_cast<float>(
        sample->measured_effort[j] - sample->model_effort[j]);
    }
  }
  goal_handle->publish_feedback(feedback);
}

bool GravityIdentificationNode::write_yaml_file(
  const SessionGoal & goal,
  const gravity_identification::JointFitResult & fit,
  uint16_t pose_count,
  std::string & path_out,
  std::string & message)
{
  const std::string path = expand_home(goal.output_yaml_path);
  try {
    const std::filesystem::path parent = std::filesystem::path(path).parent_path();
    if (!parent.empty() && !std::filesystem::exists(parent)) {
      if (!std::filesystem::create_directories(parent)) {
        message = "failed to create directory for " + path;
        return false;
      }
    }
  } catch (const std::exception & error) {
    message = std::string("yaml path error: ") + error.what();
    return false;
  }

  std::ofstream out(path);
  if (!out) {
    message = "failed to open yaml for write: " + path;
    return false;
  }
  out << std::fixed << std::setprecision(6);
  out << "# reBotArm gravity identification output\n";
  out << "schema_version: 1\n";
  out << "identified_at: \"" << iso8601_now_local() << "\"\n";
  out << "source_action: StartGravityID\n";
  out << "mode: full_arm_gravity\n";
  if (goal.mode == MODE_URDF_90) {
    out << "pose_set: URDF_90\n";
    out << "range_preview: \"" << wide_preview_ << "\"\n";
  }
  out << "joint_mask: " << goal.joint_mask << "\n";
  out << "joints: [joint1, joint2, joint3, joint4, joint5, joint6]\n";
  out << "gravity_scales: [";
  for (std::size_t i = 0; i < kArmDof; ++i) {
    out << fit.gravity_scales[i] << (i + 1 < kArmDof ? ", " : "");
  }
  out << "]\n";
  out << "torque_biases_nm: [";
  for (std::size_t i = 0; i < kArmDof; ++i) {
    out << fit.torque_biases_nm[i] << (i + 1 < kArmDof ? ", " : "");
  }
  out << "]\n";
  out << "rmse_per_joint_nm: [";
  for (std::size_t i = 0; i < kArmDof; ++i) {
    out << fit.rmse_per_joint[i] << (i + 1 < kArmDof ? ", " : "");
  }
  out << "]\n";
  out << "rmse_total_nm: " << fit.rmse_total << "\n";
  out << "pose_count: " << pose_count << "\n";
  out << "payload:\n";
  out << "  enabled: false\n";
  out << "  frame: camera_link\n";
  out << "  mass_kg: 0.0\n";
  out << "  gravity_scale_joint4: 1.0\n";
  out << "  bias_joint4_nm: 0.0\n";
  out << "model_urdf_path: \"" << model_urdf_path_ << "\"\n";
  out << "notes: \"generated by /StartGravityID v1 FULL_ARM\"\n";
  out.close();
  if (!out) {message = "failed to finish writing " + path; return false;}
  path_out = path;
  message = "wrote " + path;
  return true;
}

bool GravityIdentificationNode::try_hot_reload(
  const gravity_identification::JointFitResult & fit, std::string & message)
{
  using List = controller_manager_msgs::srv::ListControllers;
  auto manager = create_client<List>(controller_manager_name_ + "/list_controllers");
  if (!manager->wait_for_service(std::chrono::seconds(1))) {
    message = "controller manager unavailable";
    return false;
  }
  auto list = manager->async_send_request(std::make_shared<List::Request>());
  if (list.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {
    message = "controller query timed out";
    return false;
  }
  // An unconfigured controller may already expose its parameters but does not
  // yet enforce the expected_gravity_params precondition.
  std::size_t found = 0;
  const auto controllers = list.get();
  for (const auto & controller : controllers->controller) {
    if (controller.name != "gravity_compensation_controller") {continue;}
    if (controller.type != "microros_stm32h723_bridge/GravityCompensationController" ||
      (controller.state != "active" && controller.state != "inactive"))
    {
      message = "unexpected or unconfigured gravity controller";
      return false;
    }
    ++found;
  }
  if (found != 1 || abort_requested_.load()) {
    message = "expected exactly one configured gravity controller";
    return false;
  }
  using Get = rcl_interfaces::srv::GetParameters;
  using Set = rcl_interfaces::srv::SetParametersAtomically;
  using Type = rcl_interfaces::msg::ParameterType;
  const std::string base = "/gravity_compensation_controller/";
  auto get = create_client<Get>(base + "get_parameters");
  auto set = create_client<Set>(base + "set_parameters_atomically");
  if (!get->wait_for_service(std::chrono::seconds(1)) ||
    !set->wait_for_service(std::chrono::seconds(1)))
  {
    message = "controller parameter service unavailable";
    return false;
  }
  auto read = [&](std::vector<double> & scales, std::vector<double> & biases) {
      auto query = std::make_shared<Get::Request>();
      query->names = {"joints", "gravity_scales", "torque_biases", "expected_gravity_params"};
      auto reply = get->async_send_request(query);
      if (reply.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {return false;}
      const auto values = reply.get()->values;
      if (values.size() != 4 || values[0].type != Type::PARAMETER_STRING_ARRAY ||
        values[0].string_array_value != joint_names_ || values[3].type != Type::PARAMETER_DOUBLE_ARRAY)
      {
        return false;
      }
      for (const auto index : {1, 2}) {
        const auto & array = values[index].double_array_value;
        if (values[index].type != Type::PARAMETER_DOUBLE_ARRAY || array.size() != kArmDof ||
          !std::all_of(array.begin(), array.end(), [](double v) {return std::isfinite(v);}))
        {
          return false;
        }
      }
      scales = values[1].double_array_value;
      biases = values[2].double_array_value;
      return true;
    };
  std::vector<double> scales, biases;
  if (!read(scales, biases) || abort_requested_.load()) {
    message = "cannot verify joint order, current parameters or atomic update support";
    return false;
  }
  // The controller compares this precondition while holding its parameter lock.
  // Legacy controllers without this guard are read-only for identification.
  auto expected = scales;
  expected.insert(expected.end(), biases.begin(), biases.end());
  for (std::size_t j = 0; j < kArmDof; ++j) {
    if (!joint_active(active_joint_mask_, j)) {continue;}
    scales[j] = fit.gravity_scales[j];
    biases[j] = fit.torque_biases_nm[j];
  }
  auto request = std::make_shared<Set::Request>();
  request->parameters = {
    rclcpp::Parameter("expected_gravity_params", expected).to_parameter_msg(),
    rclcpp::Parameter("gravity_scales", scales).to_parameter_msg(),
    rclcpp::Parameter("torque_biases", biases).to_parameter_msg()};
  if (abort_requested_.load()) {message = "canceled before update"; return false;}
  auto future = set->async_send_request(request);
  if (future.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {
    message = "atomic update timed out; controller state unknown";
    return false;
  }
  auto result = future.get()->result;
  if (!result.successful) {message = "controller rejected update: " + result.reason; return false;}
  std::vector<double> actual_scales, actual_biases;
  if (!read(actual_scales, actual_biases) || actual_scales != scales || actual_biases != biases) {
    message = "controller update not confirmed by readback";
    return false;
  }
  message = "updated selected gravity parameters";
  return true;
}

bool GravityIdentificationNode::deactivate_competing_controllers(std::string & message)
{
  const std::string service_name = controller_manager_name_ + "/switch_controller";
  auto client = create_client<controller_manager_msgs::srv::SwitchController>(service_name);
  if (!client->wait_for_service(std::chrono::milliseconds(500))) {
    message = "controller_manager not available";
    return false;
  }
  auto request = std::make_shared<controller_manager_msgs::srv::SwitchController::Request>();
  // Humble field names are start_controllers / stop_controllers.
  request->stop_controllers = {
    "gravity_compensation_controller",
    "joint4_calibration_controller",
    "arm_teleop_controller",
    "arm_trajectory_controller",
    "vla_position_controller",
  };
  request->start_controllers = {};
  request->strictness = request->BEST_EFFORT;
  request->start_asap = false;
  request->timeout.sec = 0;
  request->timeout.nanosec = 0;
  auto future = client->async_send_request(request);
  if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
    message = "switch_controller timed out";
    return false;
  }
  const auto response = future.get();
  if (!response->ok) {
    message = "switch_controller returned not ok";
    return false;
  }
  message = "deactivated competing controllers";
  return true;
}

void GravityIdentificationNode::check_model_effort(
  const std::vector<double> & effort, double maximum) const
{
  for (std::size_t j = 0; j < kArmDof; ++j) {
    const double limit = gravity_identification::effort_limit(j, effort_limits_[j], maximum);
    if (!std::isfinite(effort.at(j)) || std::abs(effort[j]) > limit) {
      throw std::runtime_error("gravity effort limit on joint" + std::to_string(j + 1) +
        ": model " + std::to_string(effort[j]) + " Nm, limit " + std::to_string(limit) + " Nm");
    }
  }
}

void GravityIdentificationNode::check_segment(
  const ArmValues & start, const ArmValues & target, const SessionGoal & goal,
  std::size_t destination)
{
  gravity_identification::preflight_segment(
    start, target, goal.mode == MODE_URDF_90 ? &wide_ranges_ : nullptr,
    [this, &goal](const ArmValues & q) {
      if (abort_requested_.load()) {throw std::runtime_error(abort_reason());}
      check_model_effort(gravity_.compute(std::vector<double>(q.begin(), q.end())), goal.max_effort_nm);
    }, destination);
}

std::array<double, kArmDof> GravityIdentificationNode::clamp_effort(
  const std::array<double, kArmDof> & effort, double max_effort_nm) const
{
  std::array<double, kArmDof> out{};
  for (std::size_t j = 0; j < kArmDof; ++j) {
    const double limit = gravity_identification::effort_limit(j, effort_limits_[j], max_effort_nm);
    out[j] = gravity_identification::bounded_effort(effort[j], limit);
  }
  return out;
}

bool GravityIdentificationNode::snapshot_state(
  std::array<double, kArmDof> & position,
  std::array<double, kArmDof> & velocity,
  std::array<double, kArmDof> & effort,
  double max_age_s, int64_t * stamp, double * gripper, int64_t * last_motion) const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!state_valid_) {
    return false;
  }
  if (!fresh_stamp(latest_state_stamp_, now().nanoseconds(), max_age_s) ||
    std::chrono::steady_clock::now() - state_receipt_ >= std::chrono::duration<double>(max_age_s))
  {
    return false;
  }
  if (stamp) {*stamp = latest_state_stamp_;}
  if (last_motion) {*last_motion = last_motion_stamp_;}
  if (gripper) {*gripper = latest_gripper_;}
  position = latest_position_;
  velocity = latest_velocity_;
  effort = latest_effort_;
  return true;
}

}  // namespace microros_stm32h723_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<microros_stm32h723_bridge::GravityIdentificationNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
