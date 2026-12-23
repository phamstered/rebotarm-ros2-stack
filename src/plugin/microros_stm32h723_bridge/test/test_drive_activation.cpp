#include <gtest/gtest.h>
#include <atomic>
#include <future>
#include <limits>
#include <unistd.h>
#include "microros_stm32h723_bridge/micro_ros_system.hpp"

namespace microros_stm32h723_bridge
{
struct MicroRosSystemTestAccess
{
  static void prepare(MicroRosSystem & s, const std::string & root, bool pos_vel)
  {
    if (!rclcpp::ok()) {rclcpp::init(0, nullptr);}
    s.node_ = std::make_shared<rclcpp::Node>("activation_hardware");
    s.managed_drive_ = s.require_motor_control_status_ = true;
    s.pos_vel_drive_ = pos_vel;
    s.launch_pos_vel_ = pos_vel;
    s.configured_joint_mask_ = s.required_joint_mask_ = 0x41;
    s.configured_protocol_indices_ = {0, 6};
    s.joint_names_ = {"joint1", "gripper_finger_left_joint"};
    s.position_scales_.fill(1); s.position_scales_[6] = -.01;
    s.lower_limits_.fill(-3); s.upper_limits_.fill(3);
    s.effort_limits_.fill(5);
    s.hold_gains_.kp.fill(20); s.hold_gains_.kd.fill(1);
    s.drive_activation_timeout_ = s.activation_timeout_ = std::chrono::milliseconds(1500);
    auto qos = rclcpp::QoS(10).best_effort();
    s.command_publisher_ = s.node_->create_publisher<msg::JointCommand>(root + "/commands", qos);
    s.pos_vel_publisher_ = s.node_->create_publisher<msg::JointCommandV2>(root + "/v2", qos);
    s.masked_mit_publisher_ = s.node_->create_publisher<msg::JointCommandMasked>(root + "/masked", qos);
    s.motor_control_client_ = s.node_->create_client<srv::MotorControl>(root + "/control");
    s.motor_control_subscription_ = s.node_->create_subscription<msg::MotorControlStatus>(root + "/motor_status", qos,
      [&s](msg::MotorControlStatus::SharedPtr m) {s.motor_control_callback(m);});
    s.state_subscription_ = s.node_->create_subscription<sensor_msgs::msg::JointState>(root + "/joints", qos,
      [&s](sensor_msgs::msg::JointState::SharedPtr m) {s.joint_state_callback(m);});
    s.status_subscription_ = s.node_->create_subscription<msg::HardwareStatus>(root + "/status", qos,
      [&s](msg::HardwareStatus::SharedPtr m) {s.status_callback(m);});
    s.executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    s.executor_->add_node(s.node_);
  }
  static void calibrated_gripper(MicroRosSystem & s)
  {
    s.position_scales_[6] = -0.008612826752;
    s.position_offsets_[6] = 0.004282757541;
    s.lower_limits_[6] = 0; s.upper_limits_[6] = .05;
  }
  static void set_gripper_goal(MicroRosSystem & s, double q) {s.command_position_[6] = q;}
  static void run(MicroRosSystem & s, const std::shared_ptr<rclcpp::Node> & peer)
  {
    s.executor_->add_node(peer);
    s.executor_thread_ = std::thread([&s]() {s.executor_->spin();});
  }
  static void stop(MicroRosSystem & s) {s.stop_executor();}
  static bool active(const MicroRosSystem & s) {return s.active_.load();}
  static void switch_hold(MicroRosSystem & s)
  {
    auto result = std::make_shared<std_srvs::srv::Trigger::Response>();
    s.request_switch_hold(std::make_shared<std_srvs::srv::Trigger::Request>(), result);
    ASSERT_TRUE(result->success) << result->message;
    s.command_position_[0] = .8; s.command_position_[6] = .02;
    s.command_velocity_.fill(10);  // Old JTC references must no longer be used.
    s.velocity_claimed_mask_.store(0x41);
  }
  static void expire_mit_ack(MicroRosSystem & s)
  {
    std::lock_guard<std::mutex> lock(s.motor_control_mutex_);
    ASSERT_FALSE(s.first_hold_ack_);
    ASSERT_EQ(s.first_hold_sequence_, 41U);
    ASSERT_GT(s.first_mit_ack_deadline_, std::chrono::steady_clock::now());
    s.first_mit_ack_deadline_ = std::chrono::steady_clock::now();
  }
  static void check_late_ack(MicroRosSystem & s)
  {
    std::lock_guard<std::mutex> lock(s.motor_control_mutex_);
    EXPECT_TRUE(s.motion_inhibited_.load());
    EXPECT_FALSE(s.first_hold_ack_);
    EXPECT_FALSE(s.disable_requested_.load());
    EXPECT_EQ(s.sequence_, 41U);
  }
  static bool cancelled(MicroRosSystem & s)
  {
    auto result = std::make_shared<std_srvs::srv::Trigger::Response>();
    s.request_disable(std::make_shared<std_srvs::srv::Trigger::Request>(), result);
    return result->success;
  }
  static bool prepare_switch(MicroRosSystem & s, srv::PrepareTrajectoryDrive::Request request)
  {
    auto response = std::make_shared<srv::PrepareTrajectoryDrive::Response>();
    s.prepare_trajectory_drive(std::make_shared<srv::PrepareTrajectoryDrive::Request>(request), response);
    return response->success;
  }
  static void check_catchup(MicroRosSystem & s)
  {
    using namespace std::chrono;
    auto write = [&]() {return s.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01));};
    ASSERT_EQ(s.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
    const auto start = steady_clock::now();
    ASSERT_EQ(write(), hardware_interface::return_type::OK);
    ASSERT_EQ(s.sequence_, 41U);
    for (int i = 0; i < 12; ++i) {ASSERT_EQ(write(), hardware_interface::return_type::OK);}
    const auto elapsed = steady_clock::now() - start;
    EXPECT_LE(s.sequence_ - 41U, static_cast<unsigned>(elapsed / milliseconds(5)));
    const auto sequence = s.sequence_;
    ASSERT_TRUE(cancelled(s));
    ASSERT_EQ(write(), hardware_interface::return_type::OK);
    EXPECT_EQ(s.disable_sequence_, sequence + 1U);
  }
  static void close_session(MicroRosSystem & s)
  {
    using namespace std::chrono;
    auto write = [&]() {return s.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01));};
    ASSERT_EQ(s.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
    ASSERT_EQ(write(), hardware_interface::return_type::OK);
    {
      std::unique_lock<std::mutex> lock(s.motor_control_mutex_);
      ASSERT_TRUE(s.motor_control_cv_.wait_for(lock, seconds(1), [&]() {return s.first_hold_ack_;}));
    }
    std::this_thread::sleep_for(milliseconds(10));  // Next regular 100 Hz cycle.
    switch_hold(s);
    ASSERT_EQ(write(), hardware_interface::return_type::OK);
    {
      // A HOLD and a DISABLE use different DDS writers. Do not race the two
      // subscriptions when exercising this lifecycle in isolation.
      std::unique_lock<std::mutex> lock(s.motor_control_mutex_);
      ASSERT_TRUE(s.motor_control_cv_.wait_for(lock, seconds(1), [&]() {
          uint32_t accepted = 0;
          return s.motor_mode_gate_.command_sequence(accepted) && accepted == s.sequence_;
        }));
    }
    ASSERT_TRUE(cancelled(s));
    ASSERT_EQ(write(), hardware_interface::return_type::OK);
    const auto deadline = steady_clock::now() + seconds(1);
    while (true) {
      {
        std::scoped_lock lock(s.status_mutex_, s.motor_control_mutex_);
        if (s.status_.last_command_sequence == s.disable_sequence_ &&
          s.motor_mode_gate_.confirms_disable(s.disable_sequence_, s.sequence_,
            steady_clock::now(), seconds(1))) {break;}
      }
      ASSERT_LT(steady_clock::now(), deadline);
      std::this_thread::sleep_for(milliseconds(5));
    }
    ASSERT_EQ(s.perform_command_mode_switch({}, {"joint1/velocity", "gripper_finger_left_joint/velocity"}),
      hardware_interface::return_type::OK);
    ASSERT_EQ(s.on_deactivate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  }
  static void check_preparation(MicroRosSystem & s, const srv::PrepareTrajectoryDrive::Request & valid)
  {
    for (auto mask : {&s.velocity_claimed_mask_, &s.position_claimed_mask_, &s.effort_claimed_mask_}) {
      mask->store(1);
      EXPECT_FALSE(prepare_switch(s, valid));
      mask->store(0);
    }
    s.session_fault_.store(true);
    EXPECT_FALSE(prepare_switch(s, valid));
    s.session_fault_.store(false);
    ASSERT_TRUE(prepare_switch(s, valid));
    EXPECT_FALSE(prepare_switch(s, valid));
    EXPECT_FALSE(s.active_.load());
    EXPECT_FALSE(s.motion_inhibited_.load());
    EXPECT_FALSE(s.first_hold_ack_);
    EXPECT_EQ(s.pos_vel_drive_.load(), valid.target_drive == "POS_VEL");
    EXPECT_EQ(s.pos_vel_raw_speed_cap_, valid.velocity_limit);
  }
  static void expire_preparation(MicroRosSystem & s)
  {
    std::lock_guard<std::mutex> lock(s.motor_control_mutex_);
    s.preparation_deadline_ = MotorModeGate::Clock::now();
  }
};

namespace
{
enum class Fault {None, NotDisabled, OtherAxisPosVel, ConfigureFailure, WrongMode, Reboot,
  WrongMask, WrongLease, MissingReadback, CancelPending, DelayedJoints, MissingJoints, OutsideLimits,
  ClosedGripper, Resident, DelayedReply};

// Actual ROS service, status subscriptions and command publications, isolated
// from production topics and DDS domain. Delays model asynchronous readback.
class Peer
{
public:
  explicit Peer(bool pos_vel = true, Fault fault = Fault::None) : fault_(fault)
  {
    static std::atomic<unsigned> unique{0};
    auto root = "/jtc_activation_test_" + std::to_string(++unique);
    MicroRosSystemTestAccess::prepare(system, root, pos_vel);
    node = std::make_shared<rclcpp::Node>("activation_peer");
    auto qos = rclcpp::QoS(10).best_effort();
    status.protocol_version = 4; status.boot_id = 11; status.control_epoch = 9;
    status.last_command_sequence = 40; status.mode = 3;
    status.disabled_verified = fault != Fault::NotDisabled;
    status.control_modes.fill(1);
    if (fault == Fault::OtherAxisPosVel) {status.control_modes[2] = 2;}
    status.verified_joint_mask = status.pos_vel_supported_mask = 0x7f;
    status.position_min.fill(-3); status.position_max.fill(3); status.velocity_limit_max.fill(1);
    if (fault == Fault::ClosedGripper) {
      MicroRosSystemTestAccess::calibrated_gripper(system);
      status.position_min[6] = -7.80431795f;
      status.position_max[6] = std::nextafter(0.49725341796875f, 0.f);
    }
    status_pub = node->create_publisher<msg::MotorControlStatus>(root + "/motor_status", qos);
    hw_pub = node->create_publisher<msg::HardwareStatus>(root + "/status", qos);
    joint_pub = node->create_publisher<sensor_msgs::msg::JointState>(root + "/joints", qos);
    service = node->create_service<srv::MotorControl>(root + "/control",
      [this](std::shared_ptr<srv::MotorControl::Request> r, std::shared_ptr<srv::MotorControl::Response> out) {
        ++requests;
        if (fault_ == Fault::DelayedReply) {std::this_thread::sleep_for(std::chrono::milliseconds(60));}
        EXPECT_EQ(r->boot_id, status.boot_id);
        EXPECT_EQ(r->expected_control_epoch, status.control_epoch);
        EXPECT_EQ(r->disable_sequence, status.last_command_sequence);
        EXPECT_EQ(r->active_joint_mask, 0x41U);
        EXPECT_NE(r->source_id, 0U);
        EXPECT_EQ(r->lease_id, 0U);
        out->accepted = true; out->operation_id = r->operation_id;
        out->control_epoch = status.control_epoch;
        status.operation_id = r->operation_id; status.owner_source_id = r->source_id;
        status.selected_joint_mask = r->active_joint_mask;
        if (r->action == srv::MotorControl::Request::CONFIGURE) {
          EXPECT_EQ(r->operation_id, 1U);
          target_mode = r->control_mode;
          status.switching = true; status.operation_state = 1; ticks = 4;
        } else {
          EXPECT_EQ(r->operation_id, 2U);
          status.operation_state = 2;
          if (r->action == srv::MotorControl::Request::ACQUIRE) {
            status.lease_id = out->lease_id = 55;
            if (fault_ == Fault::WrongMask) {status.selected_joint_mask = 0x7f;}
            if (fault_ == Fault::WrongLease) {status.lease_id = 56;}
          } else {
            EXPECT_EQ(r->action, srv::MotorControl::Request::RELEASE);
            status.owner_source_id = 0; status.lease_id = 0; status.selected_joint_mask = 0;
          }
        }
      });
    v2_sub = node->create_subscription<msg::JointCommandV2>(root + "/v2", qos,
      [this](msg::JointCommandV2::SharedPtr m) {
        EXPECT_EQ(m->active_joint_mask, 0x41U); EXPECT_EQ(m->boot_id, 11U);
        EXPECT_EQ(m->control_epoch, fault_ == Fault::Resident ? status.control_epoch : 10U);
        EXPECT_EQ(m->lease_id, 55U);
        EXPECT_EQ(m->source_id, status.owner_source_id); EXPECT_EQ(m->mode, 1U);
        EXPECT_FLOAT_EQ(m->position[0], .2f);
        EXPECT_EQ(m->position[6], fault_ == Fault::ClosedGripper ? status.position_max[6] : -1.f);
        const float speed = fault_ == Fault::Resident ? .3f : .2f;
        EXPECT_FLOAT_EQ(m->velocity_limit[0], speed); EXPECT_FLOAT_EQ(m->velocity_limit[6], speed);
        for (int i = 1; i < 6; ++i) {EXPECT_EQ(m->position[i], 0); EXPECT_EQ(m->velocity_limit[i], 0);}
        if (fault_ == Fault::Resident) {accept(m->sequence, m->mode);}
        ++frames;
      });
    masked_sub = node->create_subscription<msg::JointCommandMasked>(root + "/masked", qos,
      [this](msg::JointCommandMasked::SharedPtr m) {
        EXPECT_EQ(m->active_joint_mask, 0x41U);
        EXPECT_FLOAT_EQ(m->position[0], .2f); EXPECT_FLOAT_EQ(m->position[6], -1.f);
        EXPECT_FLOAT_EQ(m->velocity[0], 0.f); EXPECT_FLOAT_EQ(m->velocity[6], 0.f);
        for (int i = 1; i < 6; ++i) {EXPECT_EQ(m->kp[i], 0); EXPECT_EQ(m->effort[i], 0);}
        if (fault_ == Fault::Resident) {accept(m->sequence, m->mode);}
        ++frames;
      });
    stop_sub = node->create_subscription<msg::JointCommand>(root + "/commands", qos,
      [this](msg::JointCommand::SharedPtr m) {
        EXPECT_EQ(m->mode, 3U); EXPECT_GT(m->sequence, 40U);
        for (int i = 0; i < 7; ++i) {EXPECT_EQ(m->kp[i], 0); EXPECT_EQ(m->effort[i], 0);}
        if (fault_ == Fault::Resident) {accept(m->sequence, m->mode);}
        ++stops;
      });
    timer = node->create_wall_timer(std::chrono::milliseconds(5), [this]() {
        if (ticks > 0 && fault_ != Fault::CancelPending && --ticks == 0) {
          status.control_epoch++; status.switching = false; status.operation_state = 2;
          status.control_modes[0] = status.control_modes[6] = target_mode;
          if (fault_ == Fault::ConfigureFailure) {status.operation_state = 3; status.error_code = 12;}
          if (fault_ == Fault::WrongMode) {status.control_modes[0] = 0;}
          if (fault_ == Fault::Reboot) {status.boot_id++;}
        }
        if (late_mit_ack.load()) {
          status.last_command_sequence = 41;
          status.enabled_joint_mask = 0x41;
          status.mode = msg::JointCommand::MODE_HOLD;
          status.disabled_verified = false;
        }
        status.header.stamp = node->now();
        if (!(fault_ == Fault::MissingReadback && requests.load() > 0)) {status_pub->publish(status);}
        msg::HardwareStatus hw;
        hw.header.stamp = status.header.stamp;
        hw.mode = status.mode; hw.active_joint_mask = 0x7f; hw.last_command_sequence = status.last_command_sequence;
        hw_pub->publish(hw);
        sensor_msgs::msg::JointState joints;
        joints.name = {"joint1", "gripper_finger_left_joint"};
        joints.position = {fault_ == Fault::OutsideLimits ? 3.02 : .2, -1}; joints.velocity = {0, 0}; joints.effort = {0, 0};
        if (fault_ == Fault::ClosedGripper) {joints.position[1] = 0.49725341796875;}
        if (fault_ != Fault::MissingJoints &&
          (fault_ != Fault::DelayedJoints || ++joint_ticks > 60)) {joint_pub->publish(joints);}
      });
    MicroRosSystemTestAccess::run(system, node);
    // DDS matching + first complete feedback sample before activation preflight.
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  ~Peer() {MicroRosSystemTestAccess::stop(system);}
  MicroRosSystem system;
  std::atomic<unsigned> requests{0}, frames{0}, stops{0};
  std::atomic<bool> late_mit_ack{false};
private:
  void accept(uint32_t sequence, uint8_t mode)
  {
    if (sequence <= status.last_command_sequence) {return;}
    status.last_command_sequence = sequence;
    status.mode = mode;
    status.disabled_verified = mode == 3;
    status.enabled_joint_mask = mode == 3 ? 0 : 0x41;
    if (mode == 3) {status.lease_id = 0;}
    if (!status.owner_source_id) {status.selected_joint_mask = status.enabled_joint_mask;}
  }
  Fault fault_;
  std::shared_ptr<rclcpp::Node> node;
  msg::MotorControlStatus status;
  int ticks{0}, joint_ticks{0}; uint8_t target_mode{0};
  rclcpp::Publisher<msg::MotorControlStatus>::SharedPtr status_pub;
  rclcpp::Publisher<msg::HardwareStatus>::SharedPtr hw_pub;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub;
  rclcpp::Service<srv::MotorControl>::SharedPtr service;
  rclcpp::Subscription<msg::JointCommandV2>::SharedPtr v2_sub;
  rclcpp::Subscription<msg::JointCommandMasked>::SharedPtr masked_sub;
  rclcpp::Subscription<msg::JointCommand>::SharedPtr stop_sub;
  rclcpp::TimerBase::SharedPtr timer;
};

srv::PrepareTrajectoryDrive::Request preparation()
{
  srv::PrepareTrajectoryDrive::Request request;
  request.manager_pid = ::getpid();
  request.boot_id = 11;
  request.control_epoch = 10;
  request.disable_sequence = 43;
  request.joint_mask = 0x41;
  request.current_drive = "MIT";
  request.target_drive = "POS_VEL";
  request.velocity_limit = .3;
  return request;
}
}

TEST(DriveActivation, ResidentSwitchRequiresExactShutdownAndFreshAdmissionForEachDirection)
{
  using Access = MicroRosSystemTestAccess;
  Peer peer(false, Fault::Resident);
  auto & s = peer.system;
  auto request = preparation();
  ASSERT_FALSE(Access::prepare_switch(s, request));
  ASSERT_NO_FATAL_FAILURE(Access::close_session(s));
  for (const auto invalid : {0., -1., 1.1, std::numeric_limits<double>::quiet_NaN()}) {
    auto bad = request;
    bad.velocity_limit = invalid;
    EXPECT_FALSE(Access::prepare_switch(s, bad));
  }
  for (auto member : {&srv::PrepareTrajectoryDrive::Request::control_epoch,
    &srv::PrepareTrajectoryDrive::Request::disable_sequence, &srv::PrepareTrajectoryDrive::Request::joint_mask})
  {
    auto bad = request;
    ++(bad.*member);
    EXPECT_FALSE(Access::prepare_switch(s, bad));
  }
  auto bad = request;
  bad.manager_pid++;
  EXPECT_FALSE(Access::prepare_switch(s, bad));
  bad = request;
  bad.boot_id++;
  EXPECT_FALSE(Access::prepare_switch(s, bad));
  bad = request;
  bad.target_drive = "MIT";
  EXPECT_FALSE(Access::prepare_switch(s, bad));
  ASSERT_NO_FATAL_FAILURE(Access::check_preparation(s, request));
  ASSERT_EQ(peer.requests.load(), 2U);
  ASSERT_EQ(peer.stops.load(), 1U);
  ASSERT_NO_FATAL_FAILURE(Access::close_session(s));
  EXPECT_FALSE(Access::prepare_switch(s, request));
  std::swap(request.current_drive, request.target_drive);
  request.control_epoch++;
  request.disable_sequence += 3;
  ASSERT_NO_FATAL_FAILURE(Access::check_preparation(s, request));
  ASSERT_NO_FATAL_FAILURE(Access::close_session(s));
  EXPECT_EQ(peer.requests.load(), 6U);
  EXPECT_EQ(peer.stops.load(), 3U);
  EXPECT_EQ(peer.frames.load(), 6U);
}

TEST(DriveActivation, CannotResumeWithoutPreparationOrAfterInactiveCancellationOrExpiry)
{
  using Access = MicroRosSystemTestAccess;
  for (int scenario : {0, 1, 2, 3, 4, 5}) {
    Peer peer(false, Fault::Resident);
    auto & s = peer.system;
    ASSERT_NO_FATAL_FAILURE(Access::close_session(s));
    if (scenario) {ASSERT_TRUE(Access::prepare_switch(s, preparation()));}
    if (scenario == 1) {EXPECT_FALSE(Access::cancelled(s));}
    if (scenario == 2) {Access::expire_preparation(s);}
    if (scenario == 3) {s.on_cleanup(rclcpp_lifecycle::State());}
    if (scenario == 4) {s.on_shutdown(rclcpp_lifecycle::State());}
    if (scenario == 5) {s.on_error(rclcpp_lifecycle::State());}
    EXPECT_EQ(s.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::ERROR);
    EXPECT_FALSE(Access::prepare_switch(s, preparation()));
    EXPECT_EQ(peer.requests.load(), 2U);
    EXPECT_EQ(peer.stops.load(), 1U);
    EXPECT_EQ(peer.frames.load(), 2U);
  }
}

TEST(DriveActivation, StartupCatchupCoalescesBothDrivesWithoutDelayingFirstFrameOrDisable)
{
  for (const bool pos_vel : {true, false}) {
    Peer peer(pos_vel);
    ASSERT_NO_FATAL_FAILURE(MicroRosSystemTestAccess::check_catchup(peer.system));
  }
}

TEST(DriveActivation, ConfiguresAcquiresAndStartsWithMeasuredTarget)
{
  Peer peer;
  ASSERT_EQ(peer.system.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(peer.requests.load(), 2U);
  ASSERT_EQ(peer.system.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01)), hardware_interface::return_type::OK);
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  EXPECT_GT(peer.frames.load(), 0U); EXPECT_EQ(peer.stops.load(), 0U);
}

TEST(DriveActivation, ClosedGripperUsesFirmwareBoundForStartupExplicitEndpointAndSwitchHold)
{
  Peer peer(true, Fault::ClosedGripper);
  ASSERT_EQ(peer.system.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  for (int frame = 0; frame < 3; ++frame) {
    if (frame == 1) {MicroRosSystemTestAccess::set_gripper_goal(peer.system, 0);}
    if (frame == 2) {MicroRosSystemTestAccess::switch_hold(peer.system);}
    ASSERT_EQ(peer.system.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01)),
      hardware_interface::return_type::OK);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
  }
  EXPECT_EQ(peer.frames.load(), 3U);
  EXPECT_EQ(peer.stops.load(), 0U);
}

TEST(DriveActivation, MitReleasesOwnershipAndPublishesOnlySelectedAxes)
{
  Peer peer(false);
  ASSERT_EQ(peer.system.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(peer.requests.load(), 2U);
  ASSERT_EQ(peer.system.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01)), hardware_interface::return_type::OK);
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  EXPECT_GT(peer.frames.load(), 0U); EXPECT_EQ(peer.stops.load(), 0U);
}

TEST(DriveActivation, WaitsForIndependentJointFeedbackBeforeConfiguration)
{
  Peer peer(true, Fault::DelayedJoints);
  auto result = std::async(std::launch::async, [&peer]() {return peer.system.on_activate(rclcpp_lifecycle::State());});
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_EQ(peer.requests.load(), 0U);
  EXPECT_EQ(peer.frames.load(), 0U);
  EXPECT_EQ(result.get(), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(peer.requests.load(), 2U);
}

TEST(DriveActivation, ControlledSwitchHoldKeepsLeaseFramesAndIgnoresOldTrajectory)
{
  for (const bool pos_vel : {true, false}) {
    Peer peer(pos_vel);
    ASSERT_EQ(peer.system.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
    MicroRosSystemTestAccess::switch_hold(peer.system);
    for (int i = 0; i < 6; ++i) {
      ASSERT_EQ(peer.system.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01)), hardware_interface::return_type::OK);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_GE(peer.frames.load(), 5U);
    EXPECT_EQ(peer.stops.load(), 0U);
  }
}

TEST(DriveActivation, RejectsUnsafeOrUnconfirmedTransitionsWithoutMotionOrAutomaticDisable)
{
  for (const auto fault : {Fault::NotDisabled, Fault::ConfigureFailure, Fault::WrongMode,
    Fault::Reboot, Fault::WrongMask, Fault::WrongLease, Fault::MissingReadback, Fault::MissingJoints}) {
    SCOPED_TRACE(static_cast<int>(fault));
    Peer peer(true, fault);
    EXPECT_EQ(peer.system.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::ERROR);
    EXPECT_FALSE(MicroRosSystemTestAccess::active(peer.system));
    EXPECT_EQ(peer.frames.load(), 0U); EXPECT_EQ(peer.stops.load(), 0U);
    if (fault == Fault::NotDisabled) {EXPECT_EQ(peer.requests.load(), 0U);}
  }
}

TEST(DriveActivation, MitDoesNotChangeUnselectedPosVelAxes)
{
  Peer peer(false, Fault::OtherAxisPosVel);
  EXPECT_EQ(peer.system.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::ERROR);
  EXPECT_EQ(peer.requests.load(), 0U);
}

TEST(DriveActivation, UnconfirmedMitStartupLatchesAndCannotResumeOnLateAck)
{
  Peer peer(false);
  ASSERT_EQ(peer.system.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::SUCCESS);
  auto write = [&peer]() {
      return peer.system.write(rclcpp::Time(0), rclcpp::Duration::from_seconds(.01));
    };
  ASSERT_EQ(write(), hardware_interface::return_type::OK);
  MicroRosSystemTestAccess::expire_mit_ack(peer.system);
  peer.late_mit_ack.store(true);
  ASSERT_EQ(write(), hardware_interface::return_type::OK);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  ASSERT_EQ(write(), hardware_interface::return_type::OK);
  MicroRosSystemTestAccess::check_late_ack(peer.system);
  EXPECT_EQ(peer.frames.load(), 1U);
  EXPECT_EQ(peer.stops.load(), 0U);
  ASSERT_TRUE(MicroRosSystemTestAccess::cancelled(peer.system));
  ASSERT_EQ(write(), hardware_interface::return_type::OK);
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  EXPECT_GT(peer.stops.load(), 0U);
}

TEST(DriveActivation, ExplicitDisableBeforeActivationCancelsOnlyThePendingStartup)
{
  for (const bool pos_vel : {true, false}) {
    Peer peer(pos_vel);
    EXPECT_FALSE(MicroRosSystemTestAccess::cancelled(peer.system));
    EXPECT_EQ(peer.system.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::ERROR);
    EXPECT_FALSE(MicroRosSystemTestAccess::active(peer.system));
    EXPECT_EQ(peer.requests.load(), 0U);
    EXPECT_EQ(peer.frames.load(), 0U);
    EXPECT_EQ(peer.stops.load(), 0U);
  }
}

TEST(DriveActivation, ExplicitDisableCancelsPendingConfiguration)
{
  for (const auto fault : {Fault::CancelPending, Fault::DelayedReply}) {
    Peer peer(true, fault);
    auto result = std::async(std::launch::async, [&peer]() {
        return peer.system.on_activate(rclcpp_lifecycle::State());
      });
    const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!peer.requests.load() && std::chrono::steady_clock::now() < until) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    ASSERT_GT(peer.requests.load(), 0U);
    EXPECT_TRUE(MicroRosSystemTestAccess::cancelled(peer.system));
    EXPECT_EQ(result.get(), hardware_interface::CallbackReturn::ERROR);
    while (!peer.stops.load() && std::chrono::steady_clock::now() < until) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_EQ(peer.requests.load(), 1U); EXPECT_GT(peer.stops.load(), 0U);
    EXPECT_EQ(peer.frames.load(), 0U); EXPECT_FALSE(MicroRosSystemTestAccess::active(peer.system));
  }
}
}  // namespace microros_stm32h723_bridge

namespace microros_stm32h723_bridge
{
TEST(DriveActivation, BothDrivesRejectOutOfRangeSeedBeforeConfiguringFirmware)
{
  for (const bool pos_vel : {false, true}) {
    Peer peer(pos_vel, Fault::OutsideLimits);
    EXPECT_EQ(peer.system.on_activate(rclcpp_lifecycle::State()), hardware_interface::CallbackReturn::ERROR);
    EXPECT_EQ(peer.requests.load(), 0U);
    EXPECT_EQ(peer.frames.load(), 0U);
    EXPECT_EQ(peer.stops.load(), 0U);
  }
}
}
