// SPDX-License-Identifier: MIT
#include "microros_stm32h723_bridge/managed_gravity.hpp"
#include "microros_stm32h723_bridge/gravity_trace.hpp"

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <utility>

#include "action_msgs/msg/goal_info.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "controller_interface/controller_interface.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "microros_stm32h723_bridge/action/gravity_identification.hpp"
#include "microros_stm32h723_bridge/gravity_compensation.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace microros_stm32h723_bridge
{
namespace managed
{
using namespace std::chrono_literals;
using namespace gravity_identification;
using Clock = std::chrono::steady_clock;
using Node = rclcpp_lifecycle::LifecycleNode;
using Action = action::GravityIdentification;
using Handle = rclcpp_action::ServerGoalHandle<Action>;
using Move = control_msgs::action::FollowJointTrajectory;
using Motion = rclcpp_action::ClientGoalHandle<Move>;
using Lease = action_msgs::msg::GoalInfo;
using Trigger = std_srvs::srv::Trigger;

const std::vector<std::string> joints{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};

// Single producer (controller update), single consumer (mutually exclusive
// executor group). Missing cycles are never silently reused as new samples.
class Readings
{
public:
  bool push(const Reading & sample)
  {
    auto index = head_.load(std::memory_order_relaxed);
    if (index - tail_.load(std::memory_order_acquire) == data_.size()) {return false;}
    data_[index % data_.size()] = sample;
    head_.store(index + 1, std::memory_order_release);
    return true;
  }
  bool pop(Reading & out)
  {
    auto index = tail_.load(std::memory_order_relaxed);
    if (index == head_.load(std::memory_order_acquire)) {return false;}
    out = data_[index % data_.size()];
    tail_.store(index + 1, std::memory_order_release);
    return true;
  }

private:
  std::array<Reading, 128> data_{};
  std::atomic<unsigned> head_{0}, tail_{0};
};

struct Settings
{
  ArmValues limits{};
  ArmRanges hard{}, wide{};
  double speed{}, drift{}, tolerance{}, span{};
  bool pos_vel{};
};

struct Session
{
  std::shared_ptr<Handle> handle;
  Clock::time_point deadline{}, arrival_deadline{}, last_feedback{}, last_lease{}, cancel_at{};
  int64_t lease_stamp{0};
  std::vector<ArmValues> poses;
  std::size_t pose{0};
  ArmRanges approach{};
  Observations data;
  Capture capture;
  ArmValues previous_reference{};
  std::array<uint8_t, 12> review{};
  std::shared_future<Motion::SharedPtr> sent;
  Motion::SharedPtr child;
  std::shared_future<Motion::WrappedResult> result;
  std::string failure;
  uint8_t phase{PHASE_ARMING};
  bool cancel_sent{false};
};

// Owns no STM32 publisher. All ROS action/lease work, model preflight and
// regression are outside update(). Futures are only polled, never waited on.
class Runner : public std::enable_shared_from_this<Runner>
{
public:
  std::atomic<bool> active{false};
  std::atomic<double> task_limit{0}, motor_speed{0};
  std::atomic<bool> overflow{false};
  Readings readings;
  Settings config;
  GravityCompensation model;
  std::unique_ptr<gravity_trace::Recorder> trace;

  void configure(const Node::SharedPtr & node)
  {
    node_ = node;
    clock_ = node->get_clock();
    jtc_ = rclcpp_action::create_client<Move>(node, "/gravity_id_arm_controller/follow_joint_trajectory");
    hold_ = node->create_client<Trigger>("/microros_stm32h723_hardware/hold_for_switch");
    const auto weak = weak_from_this();
    server_ = rclcpp_action::create_server<Action>(
      node, "~/identify",
      [weak](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> goal) {
        auto self = weak.lock();
        return self && self->active && !self->session_ && !self->latched_ &&
               !self->table_tripped_ &&
               valid_managed_goal(*goal, preview(self->config.wide),
                 self->config.pos_vel, self->config.tolerance, self->motor_speed.load()) ?
               rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE : rclcpp_action::GoalResponse::REJECT;
      },
      [](const std::shared_ptr<Handle>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [weak](const std::shared_ptr<Handle> handle) {
        if (auto self = weak.lock()) {
          auto & task = self->session_.emplace();
          task.handle = handle;
          task.deadline = Clock::now() + 3s;
          if (self->trace) {
            const auto g = handle->get_goal();
            self->trace->start({
              handle->get_goal_id(), g->mode, g->joint_mask, g->settle_time_s, g->capture_window_s,
              self->config.tolerance, self->config.speed, self->config.drift, g->max_effort_nm});
          }
        }
      });
    lease_ = node->create_subscription<Lease>(
      "~/lease", rclcpp::QoS(1), [weak](const Lease & message) {
        auto self = weak.lock();
        if (!self || !self->session_) {return;}
        auto & task = *self->session_;
        const auto stamp = static_cast<int64_t>(message.stamp.sec) * 1000000000LL +
          message.stamp.nanosec;
        if (message.goal_id.uuid == task.handle->get_goal_id() && message.stamp.nanosec < 1000000000U &&
          stamp > task.lease_stamp && fresh_stamp(stamp, self->clock_->now().nanoseconds(), .5))
        {
          const auto now = Clock::now();
          if (task.last_lease != Clock::time_point{} && now - task.last_lease > 1s) {
            self->fail("辨识控制租约已过期");
            return;
          }
          task.lease_stamp = stamp;
          task.last_lease = now;
        }
      });
    timer_ = node->create_wall_timer(10ms, [weak]() {
        if (auto self = weak.lock()) {self->tick();}
      });
  }

private:
  bool is_wide() const {return wide_profile(session_->handle->get_goal()->mode);}

  PoseError pose_error(const ArmValues & measured, std::size_t pose) const
  {
    return {measured, session_->poses.at(pose), config.tolerance,
      session_->handle->get_goal()->mode == kManagedMeasured};
  }

  ArmRanges check_path(const ArmValues & from, const ArmValues & to, std::size_t pose)
  {
    const auto limit = session_->handle->get_goal()->max_effort_nm;
    auto bounds = is_wide() ? config.wide : config.hard;
    if (pose == 0 && is_wide()) {
      if (!inside(to, config.wide)) {throw std::invalid_argument("首个目标超出大行程区间");}
      bounds = wide_start_limits(from, config.hard, config.wide);
    }
    preflight_segment(from, to, &bounds, [&](const ArmValues & q) {
        const auto g = model.compute({q.begin(), q.end()});
        for (std::size_t j = 0; j < kArmDof; ++j) {
          if (!(std::abs(g[j]) <= effort_limit(j, config.limits[j], limit))) {
            throw std::runtime_error("J" + std::to_string(j + 1) + " 模型力矩超出辨识上限");
          }
        }
      }, pose + 1);
    return bounds;
  }

  void check_start()
  {
    const auto target = confirmed_start(session_->handle->get_goal()->pose_set_id[1]);
    if (!target || largest_delta(latest_.position, *target) > kStartTolerance) {
      throw std::runtime_error("六轴起点已变化，请重新预览并确认");
    }
    if (is_wide() && !inside(latest_.position, config.wide)) {require_home_start(*target);}
    if (!stationary(latest_.position, latest_.position, latest_.velocity, config.speed, config.drift)) {
      throw std::runtime_error("机械臂尚未停稳");
    }
  }

  void preflight()
  {
    auto & task = *session_;
    check_start();
    task.poses = gravity_poses(kCenters, kAmplitudes, is_wide() ? &config.wide : nullptr);
    Observations prediction;
    auto from = latest_.position;
    for (std::size_t i = 0; i < task.poses.size(); ++i) {
      const auto & pose = task.poses[i];
      check_path(from, pose, i);
      from = pose;
      const auto g = model.compute({pose.begin(), pose.end()});
      for (std::size_t j = 0; j < kArmDof; ++j) {prediction.model[j].push_back(g[j]);}
    }
    prediction.measured = prediction.model;
    const auto fit = prediction.fit(task.handle->get_goal()->joint_mask, config.span);
    if (!fit.success) {throw std::runtime_error(fit.message);}
    task.phase = PHASE_ARMED;
    task.deadline = Clock::now() + 2s;
    // A fresh control sample after preflight must prove the requested limit
    // and the unchanged start before dispatching the first JTC goal.
    task_limit.store(task.handle->get_goal()->max_effort_nm);
    armed_stamp_ = latest_.stamp;
  }

  void move()
  {
    auto & task = *session_;
    if (!jtc_->action_server_is_ready()) {throw std::runtime_error("辨识 JTC 未就绪");}
    const auto node = node_.lock();
    const auto topic = config.pos_vel ? "/stm32/joint_commands_v2" : "/stm32/joint_commands_masked";
    if (!node || !node->count_subscribers(topic) ||
      !node->count_subscribers("/stm32/joint_commands"))
    {
      throw std::runtime_error(config.pos_vel ?
        "缺少 POS_VEL 或失能命令订阅" : "缺少 MIT 或失能命令订阅");
    }
    if (task.pose == 0) {check_start();}
    else if (!ready_for_next(pose_error(latest_.position, task.pose - 1),
      task.previous_reference, latest_.velocity, config.speed, config.drift))
    {
      throw std::runtime_error("上一采样姿态不再稳定，拒绝继续换姿");
    }
    const auto & to = task.poses.at(task.pose);
    task.approach = check_path(latest_.position, to, task.pose);
    // The ROS goal is float32. Do not let rounding lift the cubic peak above the hardware cap.
    const double requested = task.handle->get_goal()->max_velocity_rad_s;
    const auto ms = duration_ms(latest_.position, to,
      config.pos_vel ? std::min(requested, motor_speed.load()) : requested);
    Move::Goal goal;
    goal.trajectory.joint_names = joints;
    auto & points = goal.trajectory.points;
    points.resize(2);
    points[0].positions.assign(latest_.position.begin(), latest_.position.end());
    points[1].positions.assign(to.begin(), to.end());
    for (auto & p : points) {p.velocities.assign(kArmDof, 0.0);}
    points[1].time_from_start = rclcpp::Duration(std::chrono::milliseconds(ms));
    task.phase = PHASE_MOVING;
    task.deadline = Clock::now() + std::chrono::milliseconds(ms) + 5s;
    task.sent = jtc_->async_send_goal(goal);
    if (trace) {trace->event("move", task.pose, &to);}
  }

  void progress()
  {
    auto & task = *session_;
    const auto now = Clock::now();
    if (task.last_feedback + 100ms > now && last_phase_ == task.phase) {return;}
    task.last_feedback = now;
    last_phase_ = task.phase;
    auto f = std::make_shared<Action::Feedback>();
    f->phase = task.phase;
    f->pose_index = task.pose;
    f->pose_count = 12;
    f->active_joint_mask = task.handle->get_goal()->joint_mask;
    f->message = task.failure;
    if (task.phase == PHASE_CAPTURING) {
      f->message = review_note(task.pose, task.review.at(task.pose));
    }
    if (task.phase == PHASE_HOLD_SETTLE && task.capture.waiting) {
      f->message = "等待到位，最多 5 秒，暂不采样。" + task.capture.waiting->detail(task.pose);
    }
    for (std::size_t j = 0; j < kArmDof; ++j) {
      f->measured_effort_nm.push_back(latest_.measured[j]);
      f->model_effort_nm.push_back(latest_.model[j]);
      f->residual_nm.push_back(latest_.measured[j] - latest_.model[j]);
    }
    task.handle->publish_feedback(f);
  }

  void finish(const JointFitResult & fit)
  {
    auto & task = *session_;
    auto result = std::make_shared<Action::Result>();
    result->success = fit.success && !task.handle->is_canceling() && task.failure.empty();
    result->message = task.failure.empty() ? fit.message : task.failure;
    for (std::size_t i = 0; i < task.review.size(); ++i) {
      if (task.review[i]) {result->message += "\n" + review_note(i, task.review[i]);}
    }
    if (result->success) {
      result->gravity_scales.assign(fit.gravity_scales.begin(), fit.gravity_scales.end());
      result->torque_biases_nm.assign(fit.torque_biases_nm.begin(), fit.torque_biases_nm.end());
      result->rmse_per_joint.assign(fit.rmse_per_joint.begin(), fit.rmse_per_joint.end());
      result->rmse_total = fit.rmse_total;
      task.handle->succeed(result);
      if (trace) {trace->finish("success", result->message.c_str());}
    } else if (task.handle->is_canceling()) {
      task.handle->canceled(result);
      if (trace) {trace->finish("canceled", result->message.c_str());}
    } else {
      task.handle->abort(result);
      if (trace) {trace->finish("failed", result->message.c_str());}
    }
    task_limit.store(0);
    session_.reset();
  }

  void fail(const std::string & message)
  {
    auto & task = *session_;
    if (task.failure.empty()) {
      task.failure = message;
      task.phase = PHASE_ABORTING;
      task.cancel_at = Clock::now();
      if (trace) {
        const auto target = task.pose < task.poses.size() ? &task.poses[task.pose] : nullptr;
        trace->event("abort", task.pose, target, message.c_str());
      }
    }
  }

  void stop()
  {
    auto & task = *session_;
    if (!task.sent.valid() && !task.child) {finish({}); return;}
    if (task.child && !task.cancel_sent) {
      // A racing terminal callback may have retired the handle. Keep
      // checking for its result, and never let that race bypass escalation.
      try {
        jtc_->async_cancel_goal(task.child);
        task.cancel_sent = true;
      } catch (const std::exception &) {}
    }
    // No proven JTC terminal state. Inhibit further motion on the managed
    // driver; do not release this session merely because cancellation was sent.
    if (Clock::now() - task.cancel_at >= 2s && !latched_ && hold_->service_is_ready()) {
      hold_->async_send_request(std::make_shared<Trigger::Request>());
      latched_ = true;
      task.failure += "；JTC 停止未确认，已请求驱动保持，请核验并重建模式";
    }
  }

  void consume(const Reading & r)
  {
    if (!trace || !session_) {process(r); return;}
    // The boundary samples belong to the window just entered/completed, even
    // when process() advances the pose immediately after appending its last row.
    const auto & task = *session_;
    const auto pose = task.pose;
    auto phase = task.phase;
    const auto target = pose < task.poses.size() ? &task.poses[pose] : nullptr;
    try {
      process(r);
    } catch (...) {
      trace->state(r, phase, pose, target);
      throw;
    }
    if (task.phase == PHASE_CAPTURING || task.pose > pose) {phase = PHASE_CAPTURING;}
    trace->state(r, phase, pose, target);
    if (task.pose > pose) {
      trace->event("captured", pose, target, review_note(pose, task.review.at(pose)).c_str());
    }
  }

  void process(const Reading & r)
  {
    const auto delta = r.stamp - latest_.stamp;
    latest_ = r;
    if (delta != 0) {last_read_ = Clock::now();}
    if (!session_) {return;}
    auto & task = *session_;
    if (!(r.stamp > 0) || (task.phase != PHASE_ARMING && (delta < 0 || delta >= .25))) {
      fail(config.pos_vel ? "受管 POS_VEL 控制或反馈时效失效" : "受管 MIT 控制或反馈时效失效");
      return;
    }
    if (!task.failure.empty() || delta == 0) {return;}
    const auto clearance = table::minimum(r.position);
    if (!(clearance.mm >= table::kLiveMm)) {
      // Keep the independent two-second stop() fallback available.
      table_tripped_ = true;
      fail(table::violation(clearance, table::kLiveMm, std::min<std::size_t>(12, task.pose + 1)) +
        "。请核验保持状态，可靠支撑后失能并重建会话");
      return;
    }
    if (task.phase == PHASE_ARMING) {return;}
    const auto goal = task.handle->get_goal();
    if (is_wide() && task.pose == 0 && task.phase == PHASE_ARMED) {
      // Still at rest, before dispatch. Recheck HOME on the raw feedback.
      wide_start_limits(r.position, config.hard, config.wide);
    } else if (is_wide() && task.pose == 0 && task.phase == PHASE_MOVING) {
      if (!in_wide_approach(r.position, config.wide, task.approach)) {
        fail("实测位置超出首段进入路径");
        return;
      }
    } else if (!inside(r.position, is_wide() ? config.wide : config.hard)) {
      fail("实测位置超出确认行程");
      return;
    }
    for (std::size_t j = 0; j < kArmDof; ++j) {
      if (std::abs(r.model[j]) > effort_limit(j, config.limits[j], goal->max_effort_nm)) {
        fail("J" + std::to_string(j + 1) + " 实测姿态下模型重力矩超限");
        return;
      }
    }
    if (task.phase != PHASE_HOLD_SETTLE && task.phase != PHASE_CAPTURING) {return;}
    const auto error = pose_error(r.position, task.pose);
    if (!task.capture.at_pose(error, task.pose, Clock::now() >= task.arrival_deadline)) {return;}
    const bool complete = task.capture.append(
      r, config.speed, config.drift, goal->settle_time_s, goal->capture_window_s);
    if (task.capture.first) {task.review.at(task.pose) |= error.review_mask();}
    if (complete) {
      task.previous_reference = task.capture.reference;
      task.data.add_pose(task.capture);
      task.capture = {};
      if (++task.pose == task.poses.size()) {task.phase = PHASE_FITTING;}
      else {task.phase = PHASE_ARMED; armed_stamp_ = r.stamp;}
    } else if (task.capture.first) {
      task.phase = PHASE_CAPTURING;
    }
  }

  void poll_motion()
  {
    auto & task = *session_;
    if (task.sent.valid() && task.sent.wait_for(0s) == std::future_status::ready) {
      task.child = task.sent.get();
      task.sent = {};
      if (!task.child) {fail("辨识 JTC 拒绝换姿"); return;}
      task.result = jtc_->async_get_result(task.child);
    }
    if (task.result.valid() && task.result.wait_for(0s) == std::future_status::ready) {
      const auto result = task.result.get();
      task.result = {};
      task.child.reset();
      if (!task.failure.empty()) {return;}
      if (result.code != rclcpp_action::ResultCode::SUCCEEDED || !result.result ||
        result.result->error_code != Move::Result::SUCCESSFUL)
      {
        fail("辨识 JTC 换姿未成功");
        return;
      }
      task.phase = PHASE_HOLD_SETTLE;
      const auto goal = task.handle->get_goal();
      task.arrival_deadline = Clock::now() + 5s;
      if (trace) {trace->event("arrival", task.pose, &task.poses[task.pose]);}
      task.deadline = task.arrival_deadline + std::chrono::milliseconds(
        static_cast<int64_t>(1000 * (goal->settle_time_s + goal->capture_window_s)));
    }
  }

  void tick()
  {
    try {
      Reading sample;
      while (readings.pop(sample)) {consume(sample);}
      if (overflow.exchange(false) && session_) {fail("辨识采样队列溢出");}
      if (!session_) {return;}
      auto & task = *session_;
      const auto now = Clock::now();
      if (!active || task.handle->is_canceling()) {fail("辨识已中止");}
      if (now > task.deadline) {fail("辨识阶段超时");}
      const auto age_limit = std::min(.25, task.handle->get_goal()->command_timeout_ms * .001);
      if (now - last_read_ >= 250ms || !fresh_stamp(
          static_cast<int64_t>(latest_.stamp * 1e9), clock_->now().nanoseconds(), age_limit))
      {
        fail("没有新鲜的受管反馈");
      }
      if (task.last_lease != Clock::time_point{} && now - task.last_lease > 1s) {
        fail("辨识控制租约已过期");
      }
      try {poll_motion();}
      catch (const std::exception & error) {fail(error.what());}
      if (!task.failure.empty()) {
        try {progress();} catch (const std::exception &) {}
        stop();
        return;
      }
      progress();
      if (task.last_lease == Clock::time_point{}) {return;}
      if (task.phase == PHASE_ARMING) {preflight();}
      else if (task.phase == PHASE_ARMED && latest_.stamp > armed_stamp_) {move();}
      else if (task.phase == PHASE_FITTING) {
        finish(task.data.fit(task.handle->get_goal()->joint_mask, config.span));
      }
    } catch (const std::exception & error) {
      if (session_) {fail(error.what());}
    }
  }

  std::weak_ptr<Node> node_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp_action::Client<Move>::SharedPtr jtc_;
  rclcpp::Client<Trigger>::SharedPtr hold_;
  rclcpp::Subscription<Lease>::SharedPtr lease_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::optional<Session> session_;
  Reading latest_;
  Clock::time_point last_read_{};
  uint8_t last_phase_{PHASE_IDLE};
  double armed_stamp_{};
  bool latched_{false};
  bool table_tripped_{false};
};
}  // namespace managed

// The plugin class is fixed when loading the controller. JTC owns all motion
// targets. Only the MIT variant can claim and write the six effort interfaces.
class GravityIdentificationController : public controller_interface::ControllerInterface
{
  using Callback = controller_interface::CallbackReturn;
  using Configuration = controller_interface::InterfaceConfiguration;
  using Return = controller_interface::return_type;

public:
  explicit GravityIdentificationController(bool pos_vel = false) : pos_vel_(pos_vel) {}

  Configuration command_interface_configuration() const override
  {
    if (pos_vel_) {return {controller_interface::interface_configuration_type::NONE, {}};}
    Configuration out{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    for (const auto & joint : managed::joints) {out.names.push_back(joint + "/effort");}
    return out;
  }

  Configuration state_interface_configuration() const override
  {
    Configuration out{controller_interface::interface_configuration_type::INDIVIDUAL, {}};
    for (const auto & joint : managed::joints) {
      for (const auto * field : {"/position", "/velocity", "/effort"}) {
        out.names.push_back(joint + field);
      }
    }
    if (pos_vel_) {out.names.push_back("gravity_id/pos_vel_velocity_limit");}
    out.names.push_back(pos_vel_ ? "gravity_id/pos_vel_source_time" : "gravity_id/source_time");
    return out;
  }

  Callback on_init() override
  {
    try {
      auto_declare<std::string>("model_urdf_path", "");
      auto_declare<std::vector<double>>("effort_limits", {28., 28., 28., 10., 10., 10.});
      auto_declare<double>("minimum_model_span_nm", 0.15);
      auto_declare<double>("position_tolerance_rad", 0.03);
      auto_declare<double>("capture_drift_rad", 0.01);
      auto_declare<double>("velocity_settle_threshold", 0.02);
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
      return Callback::ERROR;
    }
    return Callback::SUCCESS;
  }

  Callback on_configure(const rclcpp_lifecycle::State &) override
  {
    try {
      const auto node = get_node();
      auto path = node->get_parameter("model_urdf_path").as_string();
      if (path.empty()) {
        path = ament_index_cpp::get_package_share_directory("rebotarm_gazebo") + "/urdf/rebotarm.urdf";
      }
      gravity_identification::table::verify_geometry(
        path, ament_index_cpp::get_package_share_directory("rebotarm_gazebo"));
      feedforward_.initialize(path, managed::joints);
      auto next = std::make_shared<managed::Runner>();
      next->model.initialize(path, managed::joints);
      auto & c = next->config;
      c.pos_vel = pos_vel_;
      const auto limits = node->get_parameter("effort_limits").as_double_array();
      if (limits.size() != 6) {throw std::invalid_argument("expected six effort limits");}
      for (std::size_t j = 0; j < 6; ++j) {
        const auto bounds = feedforward_.revolute_limits(j);
        c.hard[j] = {bounds.first, bounds.second};
        if (!(std::isfinite(limits[j]) && limits[j] > 0)) {
          throw std::invalid_argument("invalid gravity identification limit");
        }
        c.limits[j] = limits[j];
      }
      c.wide = gravity_identification::wide_ranges(c.hard);
      c.speed = node->get_parameter("velocity_settle_threshold").as_double();
      c.drift = node->get_parameter("capture_drift_rad").as_double();
      c.tolerance = node->get_parameter("position_tolerance_rad").as_double();
      c.span = node->get_parameter("minimum_model_span_nm").as_double();
      if (!(c.speed > 0 && c.speed <= .02 && c.drift > 0 && c.drift <= .01 &&
        c.tolerance > 0 && c.tolerance <= .03 && c.span >= .15 && std::isfinite(c.span)))
      {
        throw std::invalid_argument("invalid gravity identification thresholds");
      }
      positions_.resize(6);
      effort_.resize(6);
      next->trace = gravity_trace::Recorder::from_environment(path);
      next->configure(node);
      runner_ = std::move(next);
      return Callback::SUCCESS;
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_node()->get_logger(), "Identification configure: %s", error.what());
      return Callback::ERROR;
    }
  }

  Callback on_activate(const rclcpp_lifecycle::State &) override
  {
    const auto outputs = command_interface_configuration();
    const auto inputs = state_interface_configuration();
    if (!runner_ || command_interfaces_.size() != outputs.names.size() ||
      state_interfaces_.size() != inputs.names.size()) {return Callback::ERROR;}
    for (std::size_t i = 0; i < inputs.names.size(); ++i) {
      if (state_interfaces_[i].get_name() != inputs.names[i]) {return Callback::ERROR;}
    }
    for (std::size_t i = 0; i < outputs.names.size(); ++i) {
      if (command_interfaces_[i].get_name() != outputs.names[i]) {return Callback::ERROR;}
    }
    if (pos_vel_) {
      const auto speed = state_interfaces_.at(inputs.names.size() - 2).get_value();
      if (!std::isfinite(speed) || speed <= 0) {return Callback::ERROR;}
      runner_->motor_speed.store(speed);
    }
    runner_->active.store(true);
    return Callback::SUCCESS;
  }

  Callback on_deactivate(const rclcpp_lifecycle::State &) override
  {
    runner_->active.store(false);
    for (auto & output : command_interfaces_) {output.set_value(0.0);}
    return Callback::SUCCESS;
  }

  Callback on_cleanup(const rclcpp_lifecycle::State &) override
  {
    runner_.reset();
    return Callback::SUCCESS;
  }

  Return update(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    managed::Reading reading;
    reading.stamp = state_interfaces_.back().get_value();
    for (std::size_t j = 0; j < 6; ++j) {
      reading.position[j] = positions_[j] = state_interfaces_[3 * j].get_value();
      reading.velocity[j] = state_interfaces_[3 * j + 1].get_value();
      reading.measured[j] = state_interfaces_[3 * j + 2].get_value();
      if (!std::isfinite(positions_[j]) || !std::isfinite(reading.velocity[j]) ||
        !std::isfinite(reading.measured[j])) {return Return::ERROR;}
    }
    try {feedforward_.compute_into(positions_, effort_);}
    catch (const std::exception &) {return Return::ERROR;}
    const auto requested = runner_->task_limit.load();
    for (std::size_t j = 0; j < 6; ++j) {
      if (!std::isfinite(effort_[j])) {return Return::ERROR;}
      reading.model[j] = effort_[j];
      if (pos_vel_) {continue;}
      const auto cap = gravity_identification::effort_limit(
        j, runner_->config.limits[j], requested > 0 ? requested : 28.);
      effort_[j] = gravity_identification::bounded_effort(effort_[j], cap);
    }
    if (!pos_vel_) {
      for (std::size_t j = 0; j < 6; ++j) {command_interfaces_[j].set_value(effort_[j]);}
    }
    if (!runner_->readings.push(reading)) {runner_->overflow.store(true);}
    return Return::OK;
  }

private:
  const bool pos_vel_;
  GravityCompensation feedforward_;
  std::vector<double> positions_, effort_;
  std::shared_ptr<managed::Runner> runner_;
};

class PosVelGravityIdentificationController final : public GravityIdentificationController
{
public:
  PosVelGravityIdentificationController() : GravityIdentificationController(true) {}
};
}  // namespace microros_stm32h723_bridge

PLUGINLIB_EXPORT_CLASS(
  microros_stm32h723_bridge::PosVelGravityIdentificationController,
  controller_interface::ControllerInterface)
PLUGINLIB_EXPORT_CLASS(
  microros_stm32h723_bridge::GravityIdentificationController, controller_interface::ControllerInterface)
