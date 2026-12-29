#include <gtest/gtest.h>
#include <algorithm>
#include <limits>
#include <cmath>
#include <unistd.h>
#include "microros_stm32h723_bridge/mit_effort_limits.hpp"
#include "microros_stm32h723_bridge/micro_ros_system.hpp"

namespace microros_stm32h723_bridge
{
// Exercise the actual write/deactivate implementation with isolated ROS topics.
struct MicroRosSystemTestAccess
{
  static void prepare(MicroRosSystem & system)
  {
    if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
    system.node_ = std::make_shared<rclcpp::Node>("stop_lifecycle_test");
    system.command_publisher_ = system.node_->create_publisher<msg::JointCommand>(
      "/robot_console_tests/stop_commands", rclcpp::QoS(100).best_effort());
    system.active_.store(true);
    system.configured_joint_mask_ = 0x7f;
    system.configured_protocol_indices_ = {0, 1, 2, 3, 4, 5, 6};
    system.joint_names_ = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "gripper_finger_left_joint"};
    system.velocity_available_.fill(true);
    system.velocity_available_[6] = false;
    system.position_scales_.fill(1.0);
    system.track_gains_.kp.fill(40.0);
    system.track_gains_.kd.fill(3.0);
    system.effort_limits_.fill(10.0);
    system.lower_limits_.fill(-3.0);
    system.upper_limits_.fill(3.0);
    system.command_position_.fill(0.2);
    system.command_velocity_.fill(0.1);
    system.command_effort_.fill(1.0);
    system.idle_gains_.kp.fill(0.0);
    system.idle_gains_.kd.fill(1.0);
    system.return_gains_.kp.fill(10.0);
    system.return_gains_.kd.fill(1.0);
  }

  static void pos_vel(MicroRosSystem & system)
  {
    system.pos_vel_drive_ = true; system.managed_drive_ = true;
    system.required_joint_mask_ = system.configured_joint_mask_ = 0x41;
    system.configured_protocol_indices_ = {0, 6};
    system.joint_names_ = {"joint1", "gripper_finger_left_joint"};
    system.drive_source_id_ = 9; system.drive_lease_id_ = 4;
    system.drive_boot_id_ = 123; system.drive_epoch_ = 1;
    system.pos_vel_publisher_ = system.node_->create_publisher<msg::JointCommandV2>(
      "/robot_console_tests/trajectory_v2", rclcpp::QoS(100).best_effort());
    system.command_effort_.fill(0);
    system.command_velocity_.fill(0);
    system.position_claimed_mask_.store(0x41);
    system.velocity_claimed_mask_.store(0x41);
    system.position_scales_[6] = -.01;
    system.command_position_[6] = .01;
    system.command_velocity_[6] = .001;
    auto status = std::make_shared<msg::MotorControlStatus>();
    status->protocol_version = 4; status->boot_id = 123; status->control_epoch = 1;
    status->owner_source_id = 9; status->lease_id = 4;
    status->selected_joint_mask = 0x41;
    status->verified_joint_mask = status->pos_vel_supported_mask = 0x7f;
    status->control_modes.fill(2); status->position_min.fill(-3); status->position_max.fill(3);
    status->velocity_limit_max.fill(1); status->header.stamp = system.node_->now();
    system.motor_control_callback(status);
  }

  static void teaching(MicroRosSystem & system)
  {
    system.drag_teaching_ = true;
    system.velocity_available_[6] = true;
    system.return_gains_.kp.fill(0.0);
    system.track_gains_.kp.fill(0.0);
    system.track_gains_.kd[6] = 0.0;
  }
  static void velocity(MicroRosSystem & system, double value) {system.command_velocity_.fill(value);}
  static void installed_gains(MicroRosSystem & system, const std::string & filename)
  {
    ASSERT_TRUE(system.load_gains(MIT_GAINS_DIR + filename));
  }
  static void effort(MicroRosSystem & system, double value) {system.command_effort_.fill(value);}
  static void legacy(MicroRosSystem & system) {system.velocity_available_.fill(false);}
  static void hold(MicroRosSystem & system)
  {
    system.command_mode_.store(msg::JointCommand::MODE_HOLD);
    system.command_position_ = system.state_position_;
    system.command_effort_.fill(0.0);
  }
  static void returning(MicroRosSystem & system)
  {
    system.safe_stop_requested_.store(true);
    system.command_mode_.store(msg::JointCommand::MODE_RETURN);
    system.return_start_.fill(0.2);
    system.return_started_at_ = std::chrono::steady_clock::now();
  }

  static void write(MicroRosSystem & system)
  {
    ASSERT_EQ(system.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
      hardware_interface::return_type::OK);
  }

  static void completed_return(MicroRosSystem & system)
  {
    system.safe_stop_requested_.store(true);
    system.command_mode_.store(msg::JointCommand::MODE_RETURN);
    system.return_started_at_ = std::chrono::steady_clock::now() - std::chrono::seconds(10);
    system.state_position_.fill(0.0);
  }

  static void assert_disabled(const MicroRosSystem & system)
  {
    ASSERT_EQ(system.command_mode_.load(), msg::JointCommand::MODE_DISABLE);
  }

  static void set_return_feedback(
    MicroRosSystem & system, const std::array<double, 7> & position)
  {
    system.state_position_ = position;
    system.return_gains_.kp[6] = 0.0;  // Teleop leaves the gripper passive on RETURN.
  }

  static void assert_returning(const MicroRosSystem & system)
  {
    ASSERT_EQ(system.command_mode_.load(), msg::JointCommand::MODE_RETURN);
    ASSERT_EQ(system.disable_sequence_, 0U);
  }

  static void disable(MicroRosSystem & system)
  {
    auto response = std::make_shared<std_srvs::srv::Trigger::Response>();
    system.request_disable(std::make_shared<std_srvs::srv::Trigger::Request>(), response);
    ASSERT_TRUE(response->success);
  }

  static void request_hold(MicroRosSystem & system, bool healthy = true)
  {
    auto response = std::make_shared<std_srvs::srv::Trigger::Response>();
    system.request_hold(std::make_shared<std_srvs::srv::Trigger::Request>(), response);
    ASSERT_TRUE(response->success);
    EXPECT_EQ(response->message.find(healthy ? "controlled hold requested" : "command publication inhibited"), 0U);
  }
  static void out_of_range(MicroRosSystem & system) {system.command_position_[0] = 4.0;}

  static void reject_inactive_disable(MicroRosSystem & system)
  {
    system.active_.store(false);
    auto response = std::make_shared<std_srvs::srv::Trigger::Response>();
    system.request_disable(std::make_shared<std_srvs::srv::Trigger::Request>(), response);
    EXPECT_FALSE(response->success);
    EXPECT_FALSE(system.disable_requested_.load());
  }

  static void acknowledge(MicroRosSystem & system, uint32_t sequence, uint8_t mode, uint16_t fault)
  {
    auto status = std::make_shared<msg::HardwareStatus>();
    status->last_command_sequence = sequence;
    status->mode = mode;
    status->fault_code = fault;
    system.status_callback(status);
  }

  static uint32_t first_disable(const MicroRosSystem & system) {return system.disable_sequence_;}
  static void retry_due(MicroRosSystem & system)
  {
    system.managed_disable_sent_at_ = std::chrono::steady_clock::now() -
      std::chrono::milliseconds(101);
  }
  static uint32_t sequence(const MicroRosSystem & system) {return system.sequence_;}
  static void check_publish_timing(MicroRosSystem & system)
  {
    using namespace std::chrono;
    const auto now = steady_clock::now();
    auto & timing = system.publish_timing_;
    timing.startup_until = now + milliseconds(200);
    EXPECT_FALSE(timing.defer_startup(now));
    timing.record(now, std::numeric_limits<uint32_t>::max());
    EXPECT_TRUE(timing.defer_startup(now));
    EXPECT_TRUE(timing.defer_startup(now + microseconds(4999)));
    EXPECT_FALSE(timing.defer_startup(now + milliseconds(5)));
    EXPECT_FALSE(timing.defer_startup(now + milliseconds(10)));
    EXPECT_EQ(timing.max_gap_us, 0);
    timing.record(now + microseconds(45678), 1);
    timing.record(now + microseconds(55678), 2);
    EXPECT_EQ(timing.max_gap_us, 45678);
    EXPECT_EQ(timing.gap_end_seq, 1U);
    EXPECT_EQ(timing.last_seq, 2U);
    auto response = std::make_shared<std_srvs::srv::Trigger::Response>();
    system.report_trajectory_drive(std::make_shared<std_srvs::srv::Trigger::Request>(), response);
    EXPECT_NE(response->message.find("\"max_publish_gap_us\":45678,"), std::string::npos);
    timing.record(now + milliseconds(199), 3);
    EXPECT_FALSE(timing.defer_startup(now + milliseconds(200)));
    timing = {};
    timing.record(now + seconds(100), 101);
    EXPECT_EQ(timing.max_gap_us, 0);
    EXPECT_EQ(timing.gap_end_seq, 0U);
  }
  static void near_wrap(MicroRosSystem & system)
  {
    system.sequence_ = std::numeric_limits<uint32_t>::max() - 1;
  }

  static void drive_status(
    MicroRosSystem & system, uint8_t drive, uint64_t owner = 0,
    uint64_t boot = 123, uint32_t sequence = 0,
    uint8_t mode = 0, bool disabled_verified = false, uint16_t fault = 0)
  {
    auto status = std::make_shared<msg::MotorControlStatus>();
    status->protocol_version = 2;
    status->boot_id = boot;
    status->last_command_sequence = sequence;
    status->mode = mode;
    status->disabled_verified = disabled_verified;
    status->fault_code = fault;
    status->control_epoch = 1;
    status->header.stamp = system.node_->now();
    status->verified_joint_mask = 0x7f;
    status->control_modes.fill(drive);
    status->owner_source_id = owner;
    system.motor_control_callback(status);
  }

  static void assert_inhibited(const MicroRosSystem & system)
  {
    EXPECT_TRUE(system.motion_inhibited_.load());
    EXPECT_FALSE(system.disable_requested_.load());
    EXPECT_EQ(system.disable_sequence_, 0U);
  }
  static void expire_status(MicroRosSystem & system)
  {
    system.motor_control_status_timeout_ = std::chrono::milliseconds(0);
  }
  static void fresh_status(MicroRosSystem & system)
  {
    system.motor_control_status_timeout_ = std::chrono::milliseconds(1000);
    drive_status(system, 1);
  }
  static void feedback(MicroRosSystem & system, bool fresh, double position = 0.0)
  {
    system.feedback_.position.fill(position);
    system.feedback_.valid = true;
    system.feedback_.received_at = std::chrono::steady_clock::now() -
      (fresh ? std::chrono::seconds(0) : std::chrono::seconds(10));
    system.required_joints_active_.store(true);
  }
  static void reject_safe_return(MicroRosSystem & system)
  {
    auto response = std::make_shared<std_srvs::srv::Trigger::Response>();
    system.request_safe_stop(std::make_shared<std_srvs::srv::Trigger::Request>(), response);
    EXPECT_FALSE(response->success);
  }

  static void invalid_target(MicroRosSystem & system)
  {
    system.command_position_[0] = std::numeric_limits<double>::quiet_NaN();
  }

  static std::shared_ptr<rclcpp::Node> node(MicroRosSystem & system) {return system.node_;}

  static std::vector<std::string> gravity_group(const MicroRosSystem & s)
  {
    std::vector<std::string> stop;
    for (const auto & joint : s.joint_names_) {
      stop.push_back(joint + "/position");
      stop.push_back(joint + "/velocity");
      if (!s.launch_pos_vel_ && joint != s.joint_names_.back()) {stop.push_back(joint + "/effort");}
    }
    return stop;
  }

  static void check_gravity_return(MicroRosSystem & s)
  {
    using Result = hardware_interface::return_type;
    using Trigger = std_srvs::srv::Trigger;
    prepare(s);
    s.managed_drive_ = true;
    s.identification_ = "gravity";
    s.first_hold_ack_ = true;
    s.drive_boot_id_ = 31;
    s.drive_epoch_ = 9;
    s.required_joint_mask_ = 0x7f;
    s.velocity_available_[6] = true;
    s.masked_mit_publisher_ = s.node_->create_publisher<msg::JointCommandMasked>(
      "/robot_console_tests/return_commands", rclcpp::QoS(100).best_effort());
    s.position_claimed_mask_ = s.velocity_claimed_mask_ = 0x7f;
    s.effort_claimed_mask_ = 0x3f;
    const auto stop = gravity_group(s);
    MotorModeGate::Snapshot m;
    m.protocol_version = 4;
    m.boot_id = s.drive_boot_id_;
    m.control_epoch = s.drive_epoch_;
    m.verified_joint_mask = 127;
    m.control_modes.fill(1);
    m.last_command_sequence = 40;
    m.mode = msg::HardwareStatus::MODE_TRACK;
    m.enabled_joint_mask = 127;
    auto observe = [&](MotorModeGate::Snapshot frame) {
        frame.source_stamp = s.node_->now().nanoseconds();
        s.motor_mode_gate_.observe(frame, MotorModeGate::Clock::now());
      };
    observe(m);
    auto reply = std::make_shared<Trigger::Response>();
    s.request_safe_stop(std::make_shared<Trigger::Request>(), reply);
    ASSERT_TRUE(reply->success);
    s.state_position_[0] = .4;
    write(s);
    assert_returning(s);
    s.return_started_at_ -= std::chrono::seconds(10);
    write(s);
    assert_returning(s);
    EXPECT_EQ(s.prepare_command_mode_switch({}, stop), Result::ERROR);

    s.state_position_[0] = 0;
    write(s);
    assert_disabled(s);
    const auto seq = s.disable_sequence_;
    ASSERT_NE(seq, 0U);
    EXPECT_EQ(s.prepare_command_mode_switch({}, stop), Result::ERROR);
    s.status_received_at_ = MotorModeGate::Clock::now();
    s.status_received_ = true;
    s.status_.header.stamp = s.node_->now();
    s.status_.mode = msg::HardwareStatus::MODE_DISABLE;
    s.status_.active_joint_mask = 127;
    s.status_.last_command_sequence = seq;
    m.mode = msg::HardwareStatus::MODE_DISABLE;
    m.enabled_joint_mask = 0;
    m.last_command_sequence = seq;
    observe(m);
    EXPECT_EQ(s.prepare_command_mode_switch({}, stop), Result::ERROR);
    m.disabled_verified = true;
    observe(m);
    s.report_trajectory_drive(std::make_shared<Trigger::Request>(), reply);
    EXPECT_NE(reply->message.find("\"ready\":false"), std::string::npos);
    ASSERT_EQ(s.prepare_command_mode_switch({}, stop), Result::OK);
    auto partial = stop;
    partial.pop_back();
    EXPECT_EQ(s.prepare_command_mode_switch({}, partial), Result::ERROR);
    partial.push_back(stop.front());
    EXPECT_EQ(s.prepare_command_mode_switch({}, partial), Result::ERROR);
    EXPECT_EQ(s.prepare_command_mode_switch({"joint1/position"}, stop), Result::ERROR);
    s.disable_sequence_ = 0;
    EXPECT_EQ(s.prepare_command_mode_switch({}, stop), Result::ERROR);
    s.disable_sequence_ = seq;
    s.status_.header.stamp.sec -= 2;
    EXPECT_EQ(s.prepare_command_mode_switch({}, stop), Result::ERROR);
    s.status_.header.stamp = s.node_->now();
    s.status_.last_command_sequence--;
    EXPECT_EQ(s.perform_command_mode_switch({}, stop), Result::ERROR);
    s.status_.last_command_sequence = seq;
    s.status_received_at_ -= std::chrono::seconds(2);
    EXPECT_EQ(s.prepare_command_mode_switch({}, stop), Result::ERROR);
    s.status_received_at_ = MotorModeGate::Clock::now();
    auto invalid = m;
    invalid.enabled_joint_mask = 1;
    observe(invalid);
    EXPECT_EQ(s.prepare_command_mode_switch({}, stop), Result::ERROR);
    invalid = m;
    invalid.fault_code = 1;
    observe(invalid);
    EXPECT_EQ(s.prepare_command_mode_switch({}, stop), Result::ERROR);
    invalid = m;
    invalid.verified_joint_mask = 63;
    observe(invalid);
    EXPECT_EQ(s.prepare_command_mode_switch({}, stop), Result::ERROR);
    invalid = m;
    invalid.last_command_sequence++;
    observe(invalid);
    s.status_.last_command_sequence++;
    EXPECT_EQ(s.prepare_command_mode_switch({}, stop), Result::ERROR);
    s.status_.last_command_sequence = seq;
    observe(m);
    ASSERT_EQ(s.prepare_command_mode_switch({}, stop), Result::OK);
    write(s);
    EXPECT_EQ(s.sequence_, seq);
    m.control_epoch++;
    observe(m);
    EXPECT_EQ(s.perform_command_mode_switch({}, stop), Result::ERROR);
    EXPECT_EQ(s.effort_claimed_mask_, 0x3fU);
  }

  static void check_pos_vel_gravity(MicroRosSystem & s)
  {
    using Result = hardware_interface::return_type;
    prepare(s);
    s.identification_ = "gravity_pos_vel";
    s.launch_pos_vel_ = true;
    s.managed_drive_ = true;
    s.pos_vel_drive_ = true;
    s.drive_boot_id_ = 31;
    s.drive_epoch_ = 9;
    s.drive_source_id_ = 43;
    s.drive_lease_id_ = 8;
    s.required_joint_mask_ = 127;
    s.required_joints_active_ = true;
    s.first_hold_ack_ = true;
    s.position_claimed_mask_ = s.velocity_claimed_mask_ = 127;
    s.effort_claimed_mask_ = 0;
    s.status_received_at_ = MotorModeGate::Clock::now();
    s.status_received_ = true;
    s.status_.header.stamp = s.node_->now();
    s.status_.mode = msg::HardwareStatus::MODE_TRACK;
    s.status_.active_joint_mask = 127;
    s.status_.last_command_sequence = 41;
    MotorModeGate::Snapshot m;
    m.protocol_version = 4;
    m.boot_id = 31; m.control_epoch = 9; m.owner_source_id = 43; m.lease_id = 8;
    m.selected_joint_mask = m.verified_joint_mask = m.pos_vel_supported_mask = 127;
    m.enabled_joint_mask = 127;
    m.control_modes.fill(2);
    m.operation_state = 2; m.last_command_sequence = 41;
    m.mode = msg::HardwareStatus::MODE_TRACK;
    auto stamp = s.node_->now().nanoseconds();
    auto observe = [&](MotorModeGate::Snapshot frame) {
        frame.source_stamp = ++stamp;
        s.motor_mode_gate_.observe(frame, MotorModeGate::Clock::now());
      };
    observe(m);
    EXPECT_TRUE(s.identification_ready(stamp));
    s.effort_claimed_mask_ = 1;
    EXPECT_FALSE(s.identification_ready(stamp));
    s.effort_claimed_mask_ = 0;
    EXPECT_FALSE(s.identification_ready(stamp - 300000000));
    auto wrong = m; wrong.lease_id++; observe(wrong);
    EXPECT_FALSE(s.identification_ready(stamp));
    wrong = m; wrong.owner_source_id++; observe(wrong);
    EXPECT_FALSE(s.identification_ready(stamp));
    wrong = m; wrong.control_modes[6] = 1; observe(wrong);
    EXPECT_FALSE(s.identification_ready(stamp));
    wrong = m; wrong.pos_vel_supported_mask = 63; observe(wrong);
    EXPECT_FALSE(s.identification_ready(stamp));
    wrong = m; wrong.protocol_version = 3; observe(wrong);
    EXPECT_FALSE(s.identification_ready(stamp));
    const auto stop = gravity_group(s);
    EXPECT_EQ(stop.size(), 14U);
    observe(m);
    EXPECT_EQ(s.prepare_command_mode_switch({}, stop), Result::ERROR);
    s.disable_requested_ = true;
    s.command_mode_ = msg::JointCommand::MODE_DISABLE;
    s.sequence_ = s.disable_sequence_ = 42;
    s.status_.mode = m.mode = msg::HardwareStatus::MODE_DISABLE;
    s.status_.last_command_sequence = m.last_command_sequence = 42;
    m.lease_id = m.enabled_joint_mask = 0;
    m.disabled_verified = true;
    for (int fault = 0; fault < 7; ++fault) {
      wrong = m;
      switch (fault) {
        case 0: wrong.owner_source_id = 0; break;
        case 1: wrong.owner_source_id++; break;
        case 2: wrong.selected_joint_mask = 63; break;
        case 3: wrong.lease_id = 8; break;
        case 4: wrong.control_modes[1] = 1; break;
        case 5: wrong.disabled_verified = false; break;
        case 6: wrong.reject_code = 1; break;
      }
      observe(wrong);
      EXPECT_EQ(s.prepare_command_mode_switch({}, stop), Result::ERROR);
    }
    observe(m);
    auto partial = stop;
    partial.pop_back();
    EXPECT_EQ(s.prepare_command_mode_switch({}, partial), Result::ERROR);
    partial.push_back("joint1/effort");
    EXPECT_EQ(s.prepare_command_mode_switch({}, partial), Result::ERROR);
    EXPECT_EQ(s.prepare_command_mode_switch({}, stop), Result::OK);
    EXPECT_EQ(s.perform_command_mode_switch({}, stop), Result::OK);
  }

  static void check_retired_gravity(MicroRosSystem & s, bool pos_vel = false)
  {
    using Result = hardware_interface::return_type;
    using Permit = srv::PrepareGravityRelease;
    prepare(s);
    s.set_state(rclcpp_lifecycle::State(2, "inactive"));
    s.managed_drive_ = true;
    s.identification_ = pos_vel ? "gravity_pos_vel" : "gravity";
    s.launch_pos_vel_ = pos_vel;
    s.pos_vel_drive_ = pos_vel;
    s.drive_source_id_ = pos_vel ? 45 : 0;
    s.drive_lease_id_ = pos_vel ? 7 : 0;
    s.motion_inhibited_ = true;
    s.rearm_ = MicroRosSystem::Rearm::Blocked;
    s.first_hold_ack_ = true;
    s.publish_timing_.last_seq = 123;
    s.drive_boot_id_ = 31;
    s.drive_epoch_ = 9;
    s.position_claimed_mask_ = s.velocity_claimed_mask_ = 0x7f;
    s.effort_claimed_mask_ = pos_vel ? 0 : 0x3f;
    const auto now = MotorModeGate::Clock::now();
    s.status_received_at_ = now;
    s.status_received_ = true;
    s.status_.header.stamp = s.node_->now();
    s.status_.mode = 3;
    s.status_.active_joint_mask = 127;
    s.status_.last_command_sequence = 4;
    MotorModeGate::Snapshot m;
    m.protocol_version = 4; m.boot_id = 32; m.control_epoch = 1;
    m.mode = 3; m.disabled_verified = true; m.last_command_sequence = 4; m.verified_joint_mask = 127;
    m.source_stamp = s.node_->now().nanoseconds();
    s.motor_mode_gate_.observe(m, now);
    Permit::Request req;
    req.manager_pid = ::getpid(); req.previous_boot_id = 31; req.previous_control_epoch = 9;
    req.last_publish_seq = 123; req.boot_id = 32; req.control_epoch = 1; req.disable_sequence = 4;
    auto permit = [&](const Permit::Request & r) {
        auto reply = std::make_shared<Permit::Response>();
        s.prepare_gravity_release(std::make_shared<Permit::Request>(r), reply);
        return reply->success;
      };
    const auto stop = gravity_group(s);
    EXPECT_EQ(s.prepare_command_mode_switch({}, stop), Result::ERROR);
    auto bad = req; bad.manager_pid++;
    EXPECT_FALSE(permit(bad));
    bad = req; bad.previous_control_epoch++;
    EXPECT_FALSE(permit(bad));
    bad = req; bad.boot_id = req.previous_boot_id;
    EXPECT_FALSE(permit(bad));
    bad = req; bad.disable_sequence = 0;
    EXPECT_FALSE(permit(bad));
    s.motion_inhibited_ = false;
    EXPECT_FALSE(permit(req));
    s.motion_inhibited_ = true;
    s.status_received_at_ = now - std::chrono::seconds(1);
    EXPECT_FALSE(permit(req));
    s.status_received_at_ = now;
    auto update = [&](MotorModeGate::Snapshot frame) {
        frame.source_stamp = ++m.source_stamp;
        s.motor_mode_gate_.observe(frame, now);
      };
    auto invalid = m; invalid.enabled_joint_mask = 1; update(invalid);
    EXPECT_FALSE(permit(req));
    invalid = m; invalid.disabled_verified = false; update(invalid);
    EXPECT_FALSE(permit(req));
    invalid = m; invalid.verified_joint_mask = 63; update(invalid);
    EXPECT_FALSE(permit(req));
    invalid = m; invalid.lease_id = 2; update(invalid);
    EXPECT_FALSE(permit(req));
    invalid = m; invalid.switching = true; update(invalid);
    EXPECT_FALSE(permit(req));
    invalid = m; invalid.fault_code = 1; update(invalid);
    EXPECT_FALSE(permit(req));
    update(m);
    ASSERT_TRUE(permit(req));
    EXPECT_EQ(s.prepare_command_mode_switch({"joint1/position"}, stop), Result::ERROR);
    EXPECT_EQ(s.prepare_command_mode_switch({}, stop), Result::ERROR);
    ASSERT_TRUE(permit(req));
    auto partial = stop; partial.pop_back();
    EXPECT_EQ(s.prepare_command_mode_switch({}, partial), Result::ERROR);
    ASSERT_TRUE(permit(req));
    partial.push_back(stop.front());
    EXPECT_EQ(s.prepare_command_mode_switch({}, partial), Result::ERROR);
    ASSERT_TRUE(permit(req));
    s.set_state(rclcpp_lifecycle::State(3, "active"));
    EXPECT_EQ(s.prepare_command_mode_switch({}, stop), Result::ERROR);
    s.set_state(rclcpp_lifecycle::State(2, "inactive"));
    ASSERT_TRUE(permit(req));
    s.gravity_release_deadline_ = now;
    EXPECT_EQ(s.prepare_command_mode_switch({}, stop), Result::ERROR);
    ASSERT_TRUE(permit(req));
    ASSERT_EQ(s.prepare_command_mode_switch({}, stop), Result::OK);
    s.status_.last_command_sequence++;
    EXPECT_EQ(s.perform_command_mode_switch({}, stop), Result::ERROR);
    s.status_.last_command_sequence--;
    ASSERT_TRUE(permit(req));
    s.publish_timing_.last_seq++;
    EXPECT_EQ(s.perform_command_mode_switch({}, stop), Result::ERROR);
    s.publish_timing_.last_seq--;
    ASSERT_TRUE(permit(req));
    ASSERT_EQ(s.prepare_command_mode_switch({}, stop), Result::OK);
    EXPECT_EQ(s.perform_command_mode_switch({}, stop), Result::OK);
    EXPECT_EQ(s.position_claimed_mask_, 0U);
    EXPECT_EQ(s.velocity_claimed_mask_, 0U);
    EXPECT_EQ(s.effort_claimed_mask_, 0U);
    EXPECT_FALSE(permit(req));
    EXPECT_TRUE(s.motion_inhibited_);
    EXPECT_FALSE(s.disable_requested_);
    EXPECT_EQ(s.prepare_command_mode_switch({"joint1/position"}, {}), Result::ERROR);
  }
};

TEST(MotorModeAdmission, PosVelGravityRequiresBoundLeaseAndPostStopOwner)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::check_pos_vel_gravity(system);
}

TEST(MotorModeAdmission, GravityReturnRequiresOwnTerminalDisableAndFreshProof)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::check_gravity_return(system);
}

TEST(MotorModeAdmission, RetiredGravityRequiresExplicitBoundReceiptAndCompleteRelease)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::check_retired_gravity(system);
  MicroRosSystem pos_vel;
  MicroRosSystemTestAccess::check_retired_gravity(pos_vel, true);
}

TEST(MotorModeAdmission, PublishTimingIsSessionScopedAndSurvivesSequenceWrap)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::check_publish_timing(system);
}

TEST(MotorModeAdmission, PosVelRejectsControllerClaimsAndPreservesFirmwareOwner)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::drive_status(system, 2);
  EXPECT_EQ(system.prepare_command_mode_switch({"joint1/position"}, {}),
    hardware_interface::return_type::ERROR);
  MicroRosSystemTestAccess::invalid_target(system);
  MicroRosSystemTestAccess::write(system);  // Inhibition bypasses invalid targets without publishing.
  MicroRosSystemTestAccess::assert_inhibited(system);
  MicroRosSystemTestAccess::drive_status(system, 1);
  MicroRosSystemTestAccess::write(system);  // Restored MIT cannot resume stale goals.
  MicroRosSystemTestAccess::assert_inhibited(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), 0U);
}

TEST(MotorModeAdmission, MitCanTxFaultInhibitsBeforeWatchdogAndSurvivesLaterFeedback)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::drive_status(system, 1, 0, 123, 42, 0, false, 8);
  MicroRosSystemTestAccess::assert_inhibited(system);
  MicroRosSystemTestAccess::drive_status(system, 1, 0, 123, 42, 0, false, 11);
  MicroRosSystemTestAccess::drive_status(system, 1);
  MicroRosSystemTestAccess::write(system);
  MicroRosSystemTestAccess::assert_inhibited(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), 0U);
}

TEST(MotorModeAdmission, ConfirmedMitStillRejectsV2Ownership)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::drive_status(system, 1, 42);
  EXPECT_EQ(system.prepare_command_mode_switch({"joint1/position"}, {}),
    hardware_interface::return_type::ERROR);
  MicroRosSystemTestAccess::write(system);
  MicroRosSystemTestAccess::assert_inhibited(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), 0U);
}

TEST(MotorModeAdmission, RebootInhibitsMotionAndExplicitStopRebasesSequence)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::near_wrap(system);
  const auto previous = std::numeric_limits<uint32_t>::max() - 1;
  MicroRosSystemTestAccess::drive_status(system, 1, 0, 123, previous);
  MicroRosSystemTestAccess::write(system);
  MicroRosSystemTestAccess::acknowledge(system, previous, msg::HardwareStatus::MODE_TRACK, 0);
  MicroRosSystemTestAccess::drive_status(system, 1, 0, 124, 0);
  MicroRosSystemTestAccess::write(system);
  MicroRosSystemTestAccess::assert_inhibited(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), previous + 1);
  MicroRosSystemTestAccess::disable(system);
  MicroRosSystemTestAccess::write(system);
  MicroRosSystemTestAccess::assert_disabled(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), 1U);
  EXPECT_EQ(MicroRosSystemTestAccess::first_disable(system), 1U);
  MicroRosSystemTestAccess::write(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), 2U);
}

TEST(MotorModeAdmission, DeactivateRequiresVerifiedPhysicalStopForV2Firmware)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::drive_status(system, 2);
  MicroRosSystemTestAccess::disable(system);
  MicroRosSystemTestAccess::write(system);
  const auto sequence = MicroRosSystemTestAccess::sequence(system);
  MicroRosSystemTestAccess::acknowledge(system, sequence, msg::HardwareStatus::MODE_DISABLE, 0);
  MicroRosSystemTestAccess::drive_status(system, 2, 0, 123, sequence, 3, false);
  EXPECT_EQ(system.on_deactivate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::ERROR);
  MicroRosSystemTestAccess::drive_status(system, 2, 0, 123, sequence, 3, true);
  EXPECT_EQ(system.on_deactivate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
}

TEST(MotorModeAdmission, TransientOwnershipChangeBetweenWritesStillInhibits)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::drive_status(system, 1);
  MicroRosSystemTestAccess::write(system);
  const auto before = MicroRosSystemTestAccess::sequence(system);
  MicroRosSystemTestAccess::drive_status(system, 1, 42);
  MicroRosSystemTestAccess::drive_status(system, 1);
  MicroRosSystemTestAccess::write(system);
  MicroRosSystemTestAccess::assert_inhibited(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), before);
}

TEST(TrajectoryPosVel, ExplicitHoldKeepsPublishingAndAllowsExplicitDisable)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::pos_vel(system);
  MicroRosSystemTestAccess::write(system);
  const auto sequence = MicroRosSystemTestAccess::sequence(system);
  MicroRosSystemTestAccess::request_hold(system);
  MicroRosSystemTestAccess::write(system);
  EXPECT_GT(MicroRosSystemTestAccess::sequence(system), sequence);
  MicroRosSystemTestAccess::disable(system);
  MicroRosSystemTestAccess::write(system);
  EXPECT_GT(MicroRosSystemTestAccess::sequence(system), sequence);
  MicroRosSystemTestAccess::assert_disabled(system);
}

TEST(TrajectoryPosVel, HoldCannotReviveLostAdmission)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::pos_vel(system);
  MicroRosSystemTestAccess::write(system);
  const auto sequence = MicroRosSystemTestAccess::sequence(system);
  MicroRosSystemTestAccess::drive_status(system, 1, 42);
  MicroRosSystemTestAccess::request_hold(system, false);
  MicroRosSystemTestAccess::write(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), sequence);
  MicroRosSystemTestAccess::assert_inhibited(system);
}

TEST(ManagedStop, LeavesFeedbackWindowRetriesMissingProofAndStopsAfterFreshProof)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::pos_vel(system);
  MicroRosSystemTestAccess::disable(system);
  MicroRosSystemTestAccess::write(system);
  const auto first = MicroRosSystemTestAccess::sequence(system);
  ASSERT_NE(first, 0U);
  // Repeated control-loop calls must not restart the MCU's post-STOP window.
  for (int i = 0; i < 5; ++i) {MicroRosSystemTestAccess::write(system);}
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), first);
  MicroRosSystemTestAccess::retry_due(system);
  MicroRosSystemTestAccess::write(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), first + 1);
  EXPECT_EQ(MicroRosSystemTestAccess::first_disable(system), first);
  MicroRosSystemTestAccess::drive_status(system, 2, 0, 123, first + 1, 3, false);
  MicroRosSystemTestAccess::retry_due(system);
  MicroRosSystemTestAccess::write(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), first + 2);
  // An ACK for an earlier retry is valid, but physical proof is mandatory.
  MicroRosSystemTestAccess::drive_status(system, 2, 0, 123, first + 1, 3, true);
  MicroRosSystemTestAccess::retry_due(system);
  MicroRosSystemTestAccess::write(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), first + 2);
  MicroRosSystemTestAccess::expire_status(system);
  MicroRosSystemTestAccess::write(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), first + 3);
}

TEST(ManagedStop, RebootCannotAcknowledgePreviousBootStopOrDelayNewStop)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::pos_vel(system);
  MicroRosSystemTestAccess::disable(system);
  MicroRosSystemTestAccess::write(system);
  MicroRosSystemTestAccess::drive_status(system, 2, 0, 124, 40, 3, true);
  MicroRosSystemTestAccess::write(system);
  EXPECT_EQ(MicroRosSystemTestAccess::first_disable(system), 41U);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), 41U);
  MicroRosSystemTestAccess::retry_due(system);
  MicroRosSystemTestAccess::write(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), 42U);
  MicroRosSystemTestAccess::drive_status(system, 2, 0, 124, 41, 3, true);
  MicroRosSystemTestAccess::retry_due(system);
  MicroRosSystemTestAccess::write(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), 42U);
}

TEST(TrajectoryPosVel, OutOfRangeTargetIsRejectedInsteadOfSilentlyClamped)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::pos_vel(system);
  MicroRosSystemTestAccess::out_of_range(system);
  const auto sequence = MicroRosSystemTestAccess::sequence(system);
  EXPECT_EQ(system.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01)), hardware_interface::return_type::ERROR);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), sequence);
  MicroRosSystemTestAccess::assert_inhibited(system);
}

TEST(MotorModeAdmission, StatusTimeoutLatchesAndRequiresVerifiedExplicitShutdownToReactivate)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::drive_status(system, 1);
  MicroRosSystemTestAccess::write(system);
  const auto before = MicroRosSystemTestAccess::sequence(system);
  MicroRosSystemTestAccess::expire_status(system);
  MicroRosSystemTestAccess::returning(system); // An anomaly must also stop RETURN.
  MicroRosSystemTestAccess::write(system);
  MicroRosSystemTestAccess::assert_inhibited(system);
  MicroRosSystemTestAccess::fresh_status(system);
  MicroRosSystemTestAccess::write(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), before);
  MicroRosSystemTestAccess::reject_safe_return(system);
  EXPECT_EQ(system.prepare_command_mode_switch({"joint1/position"}, {}), hardware_interface::return_type::ERROR);
  EXPECT_EQ(system.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::ERROR);
  EXPECT_EQ(system.on_deactivate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::ERROR);
  MicroRosSystemTestAccess::disable(system);
  MicroRosSystemTestAccess::invalid_target(system);
  MicroRosSystemTestAccess::write(system);
  MicroRosSystemTestAccess::assert_disabled(system);
  const auto stopped = MicroRosSystemTestAccess::sequence(system);
  EXPECT_GT(stopped, before);
  MicroRosSystemTestAccess::acknowledge(system, stopped, 3, 0);
  MicroRosSystemTestAccess::drive_status(system, 1, 0, 123, stopped, 3, true);
  ASSERT_EQ(system.on_deactivate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  MicroRosSystemTestAccess::feedback(system, true);
  ASSERT_EQ(system.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  MicroRosSystemTestAccess::write(system);
  EXPECT_GT(MicroRosSystemTestAccess::sequence(system), stopped);
}

TEST(MotorModeAdmission, StaleJointFeedbackCannotResumeWhenFeedbackReturns)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::feedback(system, false);
  EXPECT_EQ(system.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01)), hardware_interface::return_type::ERROR);
  MicroRosSystemTestAccess::assert_inhibited(system);
  MicroRosSystemTestAccess::feedback(system, true);
  EXPECT_EQ(system.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01)), hardware_interface::return_type::OK);
  MicroRosSystemTestAccess::write(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), 0U);
}

TEST(MotorModeAdmission, InvalidCommandsLatchWithoutPublishingAndExplicitDisableStillWorks)
{
  for (int field = 0; field < 3; ++field) {
    for (double invalid : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::max()}) {
      MicroRosSystem system;
      MicroRosSystemTestAccess::prepare(system);
      ASSERT_EQ(system.perform_command_mode_switch({"joint1/position", "joint1/velocity"}, {}), hardware_interface::return_type::OK);
      auto interfaces = system.export_command_interfaces();
      const auto name = field == 0 ? "joint1/position" : field == 1 ? "joint1/velocity" : "joint1/effort";
      auto item = std::find_if(interfaces.begin(), interfaces.end(), [&](const auto & i) {return i.get_name() == name;});
      ASSERT_NE(item, interfaces.end());
      // Position clamps and effort limits intentionally accept finite huge values.
      if (field != 1 && std::isfinite(invalid)) {continue;}
      item->set_value(invalid);
      EXPECT_EQ(system.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01)), hardware_interface::return_type::ERROR);
      MicroRosSystemTestAccess::assert_inhibited(system);
      item->set_value(0.1);
      const auto before = MicroRosSystemTestAccess::sequence(system);
      MicroRosSystemTestAccess::write(system);
      EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), before);
      MicroRosSystemTestAccess::disable(system);
      MicroRosSystemTestAccess::write(system);
      MicroRosSystemTestAccess::assert_disabled(system);
    }
  }
}

TEST(MotorModeAdmission, InhibitedPublisherEmitsNoFramesAndDoesNotDisturbPosVelHold)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  auto node = MicroRosSystemTestAccess::node(system);
  std::vector<msg::JointCommand> messages;
  auto sub = node->create_subscription<msg::JointCommand>(
    "/robot_console_tests/stop_commands", rclcpp::QoS(100).best_effort(),
    [&messages](const msg::JointCommand::SharedPtr value) {messages.push_back(*value);});
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (sub->get_publisher_count() == 0 && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node); std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_GT(sub->get_publisher_count(), 0U);
  MicroRosSystemTestAccess::drive_status(system, 2, 42); // Existing POS_VEL HOLD owned elsewhere.
  for (int n = 0; n < 20; ++n) {
    MicroRosSystemTestAccess::write(system);
    rclcpp::spin_some(node); std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_TRUE(messages.empty());
  MicroRosSystemTestAccess::fresh_status(system); // Returning MIT cannot replay the old goal.
  MicroRosSystemTestAccess::write(system);
  rclcpp::spin_some(node);
  EXPECT_TRUE(messages.empty());
  MicroRosSystemTestAccess::disable(system);
  MicroRosSystemTestAccess::write(system);
  while (messages.empty() && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node); std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_EQ(messages.size(), 1U);
  EXPECT_EQ(messages[0].mode, msg::JointCommand::MODE_DISABLE);
  for (unsigned i = 0; i < 7; ++i) {
    EXPECT_FLOAT_EQ(messages[0].position[i], 0); EXPECT_FLOAT_EQ(messages[0].velocity[i], 0);
    EXPECT_FLOAT_EQ(messages[0].kp[i], 0); EXPECT_FLOAT_EQ(messages[0].kd[i], 0);
    EXPECT_FLOAT_EQ(messages[0].effort[i], 0);
  }
}

TEST(TrajectoryPosVel, PublishesConvertedMaskedTargetsAndRejectsGravityClaims)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::pos_vel(system);
  EXPECT_EQ(system.prepare_command_mode_switch({"joint1/effort"}, {}), hardware_interface::return_type::ERROR);
  EXPECT_EQ(system.prepare_command_mode_switch({"joint1/position", "joint1/velocity"}, {}), hardware_interface::return_type::OK);
  auto node = MicroRosSystemTestAccess::node(system);
  std::vector<msg::JointCommandV2> messages;
  auto sub = node->create_subscription<msg::JointCommandV2>(
    "/robot_console_tests/trajectory_v2", rclcpp::QoS(100).best_effort(),
    [&messages](const msg::JointCommandV2::SharedPtr value) {messages.push_back(*value);});
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (sub->get_publisher_count() == 0 && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node); std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_GT(sub->get_publisher_count(), 0U);
  MicroRosSystemTestAccess::write(system);
  while (messages.empty() && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node); std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_EQ(messages.size(), 1U);
  EXPECT_EQ(messages[0].active_joint_mask, 0x41U);
  EXPECT_EQ(messages[0].mode, msg::JointCommandV2::MODE_TRACK);
  EXPECT_EQ(messages[0].source_id, 9U); EXPECT_EQ(messages[0].lease_id, 4U);
  EXPECT_NEAR(messages[0].position[0], .2F, 1e-6);
  EXPECT_NEAR(messages[0].position[6], -1.F, 1e-6);
  EXPECT_NEAR(messages[0].velocity_limit[6], .2F, 1e-6);
  for (unsigned i = 1; i < 6; ++i) {
    EXPECT_EQ(messages[0].position[i], 0); EXPECT_EQ(messages[0].velocity_limit[i], 0);
  }
  MicroRosSystemTestAccess::effort(system, .1);
  EXPECT_EQ(system.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01)), hardware_interface::return_type::ERROR);
  MicroRosSystemTestAccess::assert_inhibited(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), 1U);
}

TEST(StopLifecycle, TeleopResidualsCompleteOnlyAfterReturnInterpolation)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  const std::array<double, 7> feedback = {
    -0.03185, -0.01545, -0.00553, -0.03033, 0.00591, -0.00019, 0.0};
  MicroRosSystemTestAccess::returning(system);
  MicroRosSystemTestAccess::set_return_feedback(system, feedback);
  MicroRosSystemTestAccess::write(system);
  MicroRosSystemTestAccess::assert_returning(system);

  MicroRosSystemTestAccess::completed_return(system);
  MicroRosSystemTestAccess::set_return_feedback(system, feedback);
  MicroRosSystemTestAccess::write(system);
  MicroRosSystemTestAccess::assert_disabled(system);
}

TEST(StopLifecycle, EveryReturningArmJointMustBeWithinInclusiveZeroTolerance)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::completed_return(system);
  const std::array<double, 7> boundary = {-0.05, -0.05, -0.05, 0.05, -0.05, 0.05, 0.42};
  for (std::size_t index = 0; index < 6; ++index) {
    SCOPED_TRACE(index);
    std::array<double, 7> outside{};
    outside[index] = std::nextafter(boundary[index], 2.0 * boundary[index]);
    MicroRosSystemTestAccess::set_return_feedback(system, outside);
    MicroRosSystemTestAccess::write(system);
    MicroRosSystemTestAccess::assert_returning(system);
  }
  MicroRosSystemTestAccess::set_return_feedback(system, boundary);
  MicroRosSystemTestAccess::write(system);
  MicroRosSystemTestAccess::assert_disabled(system);
}

TEST(StopLifecycle, CompletedReturnRemainsDisabledAndSequencesAdvance)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::completed_return(system);
  for (unsigned frame = 1; frame <= 100; ++frame) {
    MicroRosSystemTestAccess::write(system);
    MicroRosSystemTestAccess::assert_disabled(system);
    EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), frame);
    EXPECT_EQ(MicroRosSystemTestAccess::first_disable(system), 1U);
  }
}

TEST(StopLifecycle, InactiveHardwareRejectsDisableRequest)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::reject_inactive_disable(system);
}

TEST(StopLifecycle, LateManagedGroupSwitchCannotClaimAfterHoldOrDisableButCanRelease)
{
  for (const bool disable : {true, false}) {
    MicroRosSystem system;
    MicroRosSystemTestAccess::prepare(system);
    MicroRosSystemTestAccess::pos_vel(system);
    const std::vector<std::string> interfaces{"joint1/position", "joint1/velocity"};
    ASSERT_EQ(system.prepare_command_mode_switch(interfaces, {}), hardware_interface::return_type::OK);
    if (disable) {
      MicroRosSystemTestAccess::disable(system);
    } else {
      MicroRosSystemTestAccess::request_hold(system);
    }
    EXPECT_EQ(system.perform_command_mode_switch(interfaces, {}), hardware_interface::return_type::ERROR);
    EXPECT_EQ(system.perform_command_mode_switch({}, interfaces), hardware_interface::return_type::OK);
  }
}

TEST(StopLifecycle, ExplicitDisableZerosAllFieldsAndHandlesSequenceWrap)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  auto node = MicroRosSystemTestAccess::node(system);
  std::vector<msg::JointCommand> messages;
  auto subscription = node->create_subscription<msg::JointCommand>(
    "/robot_console_tests/stop_commands", rclcpp::QoS(100).best_effort(),
    [&messages](const msg::JointCommand::SharedPtr message) {messages.push_back(*message);});
  MicroRosSystemTestAccess::disable(system);
  MicroRosSystemTestAccess::near_wrap(system);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (subscription->get_publisher_count() == 0 && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  for (unsigned frame = 0; frame < 3; ++frame) {
    MicroRosSystemTestAccess::write(system);
    rclcpp::spin_some(node);
  }
  while (messages.size() < 3 && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_EQ(messages.size(), 3U);
  EXPECT_EQ(messages[0].sequence, std::numeric_limits<uint32_t>::max());
  EXPECT_EQ(messages[1].sequence, 1U);
  EXPECT_EQ(messages[2].sequence, 2U);
  for (const auto & message : messages) {
    EXPECT_EQ(message.mode, msg::JointCommand::MODE_DISABLE);
    for (std::size_t i = 0; i < 7; ++i) {
      EXPECT_EQ(message.position[i], 0.0F);
      EXPECT_EQ(message.velocity[i], 0.0F);
      EXPECT_EQ(message.kp[i], 0.0F);
      EXPECT_EQ(message.kd[i], 0.0F);
      EXPECT_EQ(message.effort[i], 0.0F);
    }
  }
}

TEST(StopLifecycle, DeactivateRequiresFaultFreeDisableAcknowledgement)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  EXPECT_EQ(system.on_deactivate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::ERROR);
  MicroRosSystemTestAccess::disable(system);
  MicroRosSystemTestAccess::write(system);
  MicroRosSystemTestAccess::write(system);
  MicroRosSystemTestAccess::acknowledge(system, 0, 3, 0);
  EXPECT_EQ(system.on_deactivate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::ERROR);
  MicroRosSystemTestAccess::acknowledge(system, 100, 3, 0);
  EXPECT_EQ(system.on_deactivate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::ERROR);
  MicroRosSystemTestAccess::acknowledge(system, 2, 0, 0);
  EXPECT_EQ(system.on_deactivate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::ERROR);
  MicroRosSystemTestAccess::acknowledge(system, 2, 3, 11);
  EXPECT_EQ(system.on_deactivate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::ERROR);
  MicroRosSystemTestAccess::acknowledge(system, 2, 3, 0);
  EXPECT_EQ(system.on_deactivate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
}


TEST(TrajectoryVelocity, OptionalInterfacesAndOwnershipSwitchClearResidualVelocity)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  auto interfaces = system.export_command_interfaces();
  EXPECT_EQ(interfaces.size(), 20U);  // 6 x position/effort/velocity + gripper position/effort
  EXPECT_EQ(system.prepare_command_mode_switch({"joint1/velocity"}, {}),
    hardware_interface::return_type::ERROR);
  EXPECT_EQ(system.prepare_command_mode_switch({"gripper_finger_left_joint/position", "gripper_finger_left_joint/velocity"}, {}),
    hardware_interface::return_type::ERROR);
  ASSERT_EQ(system.perform_command_mode_switch({"joint1/position", "joint1/velocity"}, {}),
    hardware_interface::return_type::OK);
  auto velocity = std::find_if(interfaces.begin(), interfaces.end(), [](const auto & interface) {
      return interface.get_name() == "joint1/velocity";
    });
  ASSERT_NE(velocity, interfaces.end());
  EXPECT_EQ(velocity->get_value(), 0.0);
  velocity->set_value(0.17);
  EXPECT_EQ(system.prepare_command_mode_switch({}, {"joint1/position"}),
    hardware_interface::return_type::ERROR);
  ASSERT_EQ(system.perform_command_mode_switch({}, {"joint1/position", "joint1/velocity"}),
    hardware_interface::return_type::OK);
  EXPECT_EQ(velocity->get_value(), 0.0);
  ASSERT_EQ(system.perform_command_mode_switch({"joint1/position", "joint1/velocity"}, {}),
    hardware_interface::return_type::OK);
  EXPECT_EQ(velocity->get_value(), 0.0);
  MicroRosSystem legacy;
  MicroRosSystemTestAccess::prepare(legacy);
  MicroRosSystemTestAccess::legacy(legacy);
  EXPECT_EQ(legacy.export_command_interfaces().size(), 14U);
  EXPECT_EQ(legacy.perform_command_mode_switch({"joint1/position"}, {}), hardware_interface::return_type::OK);
  EXPECT_EQ(legacy.prepare_command_mode_switch({"joint1/velocity"}, {}), hardware_interface::return_type::ERROR);
}

TEST(TrajectoryVelocity, TrackForwardsOwnedVelocityButHoldReturnAndDisableDoNot)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  auto node = MicroRosSystemTestAccess::node(system);
  std::vector<msg::JointCommand> messages;
  auto subscription = node->create_subscription<msg::JointCommand>(
    "/robot_console_tests/stop_commands", rclcpp::QoS(100).best_effort(),
    [&messages](const msg::JointCommand::SharedPtr message) {messages.push_back(*message);});
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (subscription->get_publisher_count() == 0 && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node); std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  auto frame = [&]() {
      const auto count = messages.size();
      MicroRosSystemTestAccess::write(system);
      while (messages.size() == count && std::chrono::steady_clock::now() < deadline) {
        rclcpp::spin_some(node); std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      EXPECT_GT(messages.size(), count);
      return messages.empty() ? msg::JointCommand() : messages.back();
    };
  ASSERT_EQ(system.perform_command_mode_switch({"joint1/position", "joint1/velocity"}, {}),
    hardware_interface::return_type::OK);
  MicroRosSystemTestAccess::velocity(system, 0.12);
  auto message = frame();
  EXPECT_EQ(message.mode, msg::JointCommand::MODE_TRACK);
  EXPECT_NEAR(message.velocity[0], 0.12F, 1e-6);
  EXPECT_EQ(message.velocity[1], 0.0F);  // Position-only Teleop does not inherit velocity.
  EXPECT_EQ(message.velocity[6], 0.0F);
  MicroRosSystemTestAccess::hold(system);
  message = frame(); EXPECT_EQ(message.mode, msg::JointCommand::MODE_HOLD);
  for (const auto value : message.velocity) {EXPECT_EQ(value, 0.0F);}
  MicroRosSystemTestAccess::returning(system);
  message = frame(); EXPECT_EQ(message.mode, msg::JointCommand::MODE_RETURN);
  for (const auto value : message.velocity) {EXPECT_EQ(value, 0.0F);}
  MicroRosSystemTestAccess::disable(system);
  message = frame(); EXPECT_EQ(message.mode, msg::JointCommand::MODE_DISABLE);
  for (const auto value : message.velocity) {EXPECT_EQ(value, 0.0F);}
}

TEST(TrajectoryEffort, ArmCapsFollowJointNamesAndPreserveLowerCalibrationLimits)
{
  std::vector<double> limits = {10.0, 10.0, 0.0, 55.0};
  ASSERT_TRUE(constrain_arm_effort_limits({"joint4", "joint3", "joint6", "joint1"}, limits));
  EXPECT_EQ(limits, (std::vector<double>{6.3, 10.0, 0.0, 24.3}));
  EXPECT_FALSE(constrain_arm_effort_limits({"joint1"}, limits));
  limits = {1.0};
  EXPECT_FALSE(constrain_arm_effort_limits({"gripper_finger_left_joint"}, limits));
  for (const auto bad : {-0.01, std::numeric_limits<double>::infinity(),
    std::numeric_limits<double>::quiet_NaN()})
  {
    limits = {bad};
    EXPECT_FALSE(constrain_arm_effort_limits({"joint1"}, limits));
  }
}

TEST(TrajectoryEffort, ForwardsControllerEffortWithoutAccumulationAndDisableZerosEveryField)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  auto node = MicroRosSystemTestAccess::node(system);
  std::vector<msg::JointCommand> messages;
  auto sub = node->create_subscription<msg::JointCommand>(
    "/robot_console_tests/stop_commands", rclcpp::QoS(100).best_effort(),
    [&messages](const msg::JointCommand::SharedPtr value) {messages.push_back(*value);});
  const auto discovery = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (sub->get_publisher_count() == 0 && std::chrono::steady_clock::now() < discovery) {
    rclcpp::spin_some(node); std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  auto frame = [&]() {
      MicroRosSystemTestAccess::write(system);
      const auto sequence = MicroRosSystemTestAccess::sequence(system);
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
      while ((messages.empty() || messages.back().sequence != sequence) &&
        std::chrono::steady_clock::now() < deadline)
      {
        rclcpp::spin_some(node); std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      EXPECT_FALSE(messages.empty());
      return messages.empty() ? msg::JointCommand() : messages.back();
    };
  ASSERT_EQ(system.perform_command_mode_switch({"joint1/position", "joint1/velocity"}, {}),
    hardware_interface::return_type::OK);
  for (unsigned cycle = 0; cycle < 10; ++cycle) {
    const auto message = frame();
    EXPECT_FLOAT_EQ(message.position[0], .2F);
    EXPECT_FLOAT_EQ(message.effort[0], 1.0F);
    EXPECT_FLOAT_EQ(message.effort[1], 1.0F);
  }
  MicroRosSystemTestAccess::effort(system, 30.0);
  EXPECT_FLOAT_EQ(frame().effort[0], 10.0F);
  MicroRosSystemTestAccess::effort(system, -30.0);
  EXPECT_FLOAT_EQ(frame().effort[0], -10.0F);

  // Replay through the deployed gripper profile. Stopping an effort owner
  // invalidates even a finite calibration residual before another owner starts.
  MicroRosSystemTestAccess::installed_gains(system, "arm_gripper_mit_gains.yaml");
  ASSERT_EQ(system.perform_command_mode_switch({"joint3/effort"}, {}),
    hardware_interface::return_type::OK);
  EXPECT_FLOAT_EQ(frame().effort[2], 0.0F);
  MicroRosSystemTestAccess::effort(system, -7.01);
  EXPECT_FLOAT_EQ(frame().effort[2], -7.01F);
  ASSERT_EQ(system.perform_command_mode_switch({}, {"joint3/effort"}),
    hardware_interface::return_type::OK);
  EXPECT_FLOAT_EQ(frame().effort[2], 0.0F);

  ASSERT_EQ(system.perform_command_mode_switch(
    {"joint1/effort", "joint2/effort", "joint3/effort", "joint4/effort", "joint5/effort",
      "joint6/effort", "gripper_finger_left_joint/effort"}, {}), hardware_interface::return_type::OK);
  MicroRosSystemTestAccess::feedback(system, true, 0.125);
  auto read = [&]() {return system.read(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01));};
  ASSERT_EQ(read(), hardware_interface::return_type::OK);
  MicroRosSystemTestAccess::request_hold(system);
  for (double demand : {-7.01, 7.4, -30.0, 30.0}) {
    MicroRosSystemTestAccess::effort(system, demand);
    const auto held = frame();
    ASSERT_EQ(held.mode, msg::JointCommand::MODE_HOLD);
    EXPECT_FLOAT_EQ(held.kp[2], 20.0F);
    EXPECT_FLOAT_EQ(held.kd[2], 2.0F);
    for (std::size_t i = 0; i < 7; ++i) {
      const double cap = i < 3 ? 24.3 : 6.3;
      EXPECT_FLOAT_EQ(held.position[i], 0.125F);
      EXPECT_FLOAT_EQ(held.velocity[i], 0.0F);
      EXPECT_EQ(held.effort[i], static_cast<float>(std::clamp(demand, -cap, cap)));
    }
    // New measured position and the old JTC command must not move the latch.
    MicroRosSystemTestAccess::feedback(system, true, 0.08);
    ASSERT_EQ(read(), hardware_interface::return_type::OK);
  }
  const auto missed = frame();  // No update after read.
  for (const auto tau : missed.effort) {EXPECT_EQ(tau, 0.0F);}
  const auto before = MicroRosSystemTestAccess::sequence(system);
  MicroRosSystemTestAccess::feedback(system, false);
  EXPECT_EQ(read(), hardware_interface::return_type::ERROR);
  MicroRosSystemTestAccess::effort(system, 7.0);
  MicroRosSystemTestAccess::write(system);
  MicroRosSystemTestAccess::assert_inhibited(system);
  EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), before);
  MicroRosSystemTestAccess::disable(system);
  const auto message = frame();
  EXPECT_EQ(message.mode, msg::JointCommand::MODE_DISABLE);
  EXPECT_GT(message.sequence, before);
  for (unsigned i = 0; i < 7; ++i) {
    EXPECT_FLOAT_EQ(message.position[i], 0.0F); EXPECT_FLOAT_EQ(message.velocity[i], 0.0F);
    EXPECT_FLOAT_EQ(message.kp[i], 0.0F); EXPECT_FLOAT_EQ(message.kd[i], 0.0F);
    EXPECT_FLOAT_EQ(message.effort[i], 0.0F);
  }
}


TEST(DragTeaching, RejectsArmAndGripperClaimsButKeepsGravityEffort)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::teaching(system);
  MicroRosSystemTestAccess::drive_status(system, 1);
  EXPECT_EQ(system.prepare_command_mode_switch({"joint1/position"}, {}), hardware_interface::return_type::ERROR);
  EXPECT_EQ(system.prepare_command_mode_switch({"joint2/position", "joint2/velocity"}, {}), hardware_interface::return_type::ERROR);
  EXPECT_EQ(system.perform_command_mode_switch({"gripper_finger_left_joint/position", "gripper_finger_left_joint/velocity"}, {}), hardware_interface::return_type::ERROR);
  EXPECT_EQ(system.prepare_command_mode_switch({"gripper_finger_left_joint/effort"}, {}), hardware_interface::return_type::ERROR);
  EXPECT_EQ(system.perform_command_mode_switch({"joint1/effort", "joint2/effort", "joint3/effort"}, {}), hardware_interface::return_type::OK);
  MicroRosSystemTestAccess::returning(system);
  MicroRosSystemTestAccess::write(system);
  MicroRosSystemTestAccess::assert_disabled(system);
}

TEST(DragTeaching, RejectsGravityClaimsDuringPosVelOrV2OwnershipAndCannotResumeAfterStop)
{
  for (const bool owned_mit : {false, true}) {
    MicroRosSystem system;
    MicroRosSystemTestAccess::prepare(system);
    MicroRosSystemTestAccess::teaching(system);
    MicroRosSystemTestAccess::drive_status(system, owned_mit ? 1 : 2, owned_mit ? 42 : 0);
    EXPECT_EQ(system.prepare_command_mode_switch({"joint1/effort"}, {}),
      hardware_interface::return_type::ERROR);
    MicroRosSystemTestAccess::write(system);
    MicroRosSystemTestAccess::assert_inhibited(system);
    MicroRosSystemTestAccess::drive_status(system, 1);
    MicroRosSystemTestAccess::write(system);
    MicroRosSystemTestAccess::assert_inhibited(system);
    EXPECT_EQ(MicroRosSystemTestAccess::sequence(system), 0U);
  }
}

TEST(DragTeaching, PreservesMeasuredGravityDemandAndZerosGripperOutput)
{
  MicroRosSystem system;
  MicroRosSystemTestAccess::prepare(system);
  MicroRosSystemTestAccess::teaching(system);
  MicroRosSystemTestAccess::installed_gains(system, "teaching_mit_gains.yaml");
  auto node = MicroRosSystemTestAccess::node(system);
  std::vector<msg::JointCommand> messages;
  auto sub = node->create_subscription<msg::JointCommand>(
    "/robot_console_tests/stop_commands", rclcpp::QoS(100).best_effort(),
    [&messages](const msg::JointCommand::SharedPtr value) {messages.push_back(*value);});
  const auto discovery = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (sub->get_publisher_count() == 0 && std::chrono::steady_clock::now() < discovery) {
    rclcpp::spin_some(node); std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  // Joint3 needed -7.7179 Nm at the observed sag pose. Check both signs and
  // demand above the retained caps through the actual serialized write path.
  for (const double demand : {-7.7179, 7.7179, -20.0, 20.0, -30.0, 30.0}) {
    MicroRosSystemTestAccess::drive_status(system, 1);
    MicroRosSystemTestAccess::effort(system, demand);
    MicroRosSystemTestAccess::write(system);
    const auto sequence = MicroRosSystemTestAccess::sequence(system);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while ((messages.empty() || messages.back().sequence != sequence) &&
      std::chrono::steady_clock::now() < deadline)
    {
      rclcpp::spin_some(node); std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_FALSE(messages.empty());
    ASSERT_EQ(messages.back().sequence, sequence);
    const auto & frame = messages.back();
    ASSERT_EQ(frame.mode, msg::JointCommand::MODE_TRACK);
    for (std::size_t i = 0; i < 6; ++i) {
      const double cap = i < 3 ? 24.3 : 6.3;
      EXPECT_EQ(frame.effort[i], static_cast<float>(std::clamp(demand, -cap, cap)));
      EXPECT_FLOAT_EQ(frame.kp[i], 0.0F);
      EXPECT_FLOAT_EQ(frame.kd[i], 1.0F);
    }
    EXPECT_FLOAT_EQ(frame.effort[6], 0.0F);
    EXPECT_FLOAT_EQ(frame.kp[6], 0.0F);
    EXPECT_FLOAT_EQ(frame.kd[6], 0.0F);
    EXPECT_FLOAT_EQ(frame.position[6], 0.0F);
    EXPECT_FLOAT_EQ(frame.velocity[6], 0.0F);
  }
}

}  // namespace microros_stm32h723_bridge
