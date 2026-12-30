// SPDX-License-Identifier: MIT
#include "microros_stm32h723_bridge/identification_manager.hpp"

#include <chrono>
#include <condition_variable>
#include <deque>
#include <future>
#include <mutex>
#include <set>
#include <optional>
#include <thread>
#include <utility>
#include <unistd.h>

#include "action_msgs/msg/goal_info.hpp"
#include "action_msgs/msg/goal_status_array.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "moveit_msgs/srv/get_planning_scene.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "microros_stm32h723_bridge/action/identification.hpp"
#include "microros_stm32h723_bridge/gravity_trace.hpp"
#include "microros_stm32h723_bridge/identification_task.hpp"
#include "microros_stm32h723_bridge/srv/identification_control.hpp"

namespace microros_stm32h723_bridge::identification
{
using namespace std::chrono_literals;
using Action = action::Identification;
using Handle = rclcpp_action::ServerGoalHandle<Action>;
using Move = control_msgs::action::FollowJointTrajectory;
using Child = rclcpp_action::ClientGoalHandle<Move>;
using Service = srv::IdentificationControl;
using Controllers = controller_manager_msgs::srv::ListControllers;
using Scene = moveit_msgs::srv::GetPlanningScene;
using Status = action_msgs::msg::GoalStatusArray;
using Lease = action_msgs::msg::GoalInfo;

namespace
{
constexpr auto kArm = "/arm_trajectory_controller/follow_joint_trajectory";
constexpr auto kGripper = "/gripper_trajectory_controller/follow_joint_trajectory";
int64_t ticks() noexcept
{
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    Clock::now().time_since_epoch()).count();
}

size_t index_of(const std::string & kind)
{
  if (kind == "gravity") {return 0;}
  if (kind == "friction") {return 1;}
  throw std::invalid_argument("未知的辨识服务");
}

template<class Client, class Request>
auto request(const Client & client, const std::shared_ptr<Request> & req)
{
  if (!client->service_is_ready()) {throw std::runtime_error("ROS 服务未就绪");}
  auto future = client->async_send_request(req);
  if (future.wait_for(800ms) != std::future_status::ready) {
    client->remove_pending_request(future);
    throw std::runtime_error("ROS 服务核验超时");
  }
  return future.get();
}

bool fresh(const Frame & f, double max_age_ms = 250.)
{
  return f.admitted && Clock::now() - f.received < std::chrono::duration<double, std::milli>(max_age_ms);
}
}  // namespace

bool Corridor::contains(const Seven & q) const noexcept
{
  if (!(std::abs(q[6] - gripper) <= .0001)) {return false;}
  bool previous = true;
  size_t biggest = 0;
  for (size_t j = 0; j < 6; ++j) {
    previous &= std::abs(q[j] - initial[j]) <= 1e-6;
    if (std::abs(to[j] - from[j]) > std::abs(to[biggest] - from[biggest])) {biggest = j;}
  }
  if (previous) {return true;}
  const auto span = to[biggest] - from[biggest];
  const auto fraction = span == 0. ? 0. : std::clamp((q[biggest] - from[biggest]) / span, 0., 1.);
  for (size_t j = 0; j < 6; ++j) {
    if (!(std::abs(q[j] - from[j] - fraction * (to[j] - from[j])) <= 1e-5)) {return false;}
  }
  return true;
}

void CancellationHold::observe(const ArmValues & q) noexcept
{
  previous = current;
  current = q;
  readings = std::min(readings + 1, 2u);
}

bool CancellationHold::accept(const Seven & q, double gripper) noexcept
{
  if (!(std::abs(q[6] - gripper) <= .0001)) {return false;}
  const auto matches = [&](const ArmValues & sample) {
      for (size_t i = 0; i < 6; ++i) {
        if (!(std::abs(sample[i] - q[i]) <= 1e-7)) {return false;}
      }
      return true;
    };
  if (frozen) {return matches(held);}
  if ((!readings || !matches(current)) && (readings < 2 || !matches(previous))) {return false;}
  std::copy_n(q.begin(), held.size(), held.begin());
  frozen = true;
  return true;
}

struct IdentificationManager::Impl
{
  struct Endpoint
  {
    rclcpp_action::Server<Action>::SharedPtr server;
    std::optional<Preview> preview;
    bool stopping{};
    uint64_t generation{};
    Clock::time_point retire_after{};
    Json last = Json::object();
    std::string invalidated;
  };

  // The controller manager calls read/permit. It never enters ROS action
  // code, writes files, performs planning or waits for the worker.
  Mailbox<Frame, 256> input;
  Mailbox<Corridor, 16> permits;
  Corridor corridor;
  CancellationHold hold;  // read/write thread only
  std::atomic<bool> cancelling_jtc{false};
  std::atomic<bool> owned{false}, locked{false}, shutdown{false}, cancel{false}, lost{false};
  std::atomic<int64_t> deadline{0}, heartbeat{0};
  std::atomic<bool> stopping{false};
  std::mutex guard;
  std::condition_variable arrived;
  std::array<Endpoint, 2> endpoints;
  Frame latest;
  gi::StartCheck start_check;
  std::optional<Preview> planning_seed;
  std::string planning_issue;
  std::deque<Frame> frames;
  bool previewing{};
  std::string owner, command;
  rclcpp_action::GoalUUID uuid{};
  int64_t last_stamp{};
  std::array<bool, 2> moving{};
  std::shared_ptr<Handle> goal;
  std::shared_ptr<rclcpp::Node> node;
  rclcpp::executors::MultiThreadedExecutor executor{rclcpp::ExecutorOptions(), 2};
  std::thread spin, worker;
  rclcpp::CallbackGroup::SharedPtr planning_group;
  std::vector<rclcpp::Service<Service>::SharedPtr> controls;
  rclcpp::Client<Controllers>::SharedPtr controllers;
  rclcpp::Client<Scene>::SharedPtr world;
  rclcpp_action::Client<Move>::SharedPtr jtc;
  rclcpp::Subscription<Lease>::SharedPtr lease;
  std::array<rclcpp::Subscription<Status>::SharedPtr, 2> statuses;
  std::array<rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr, 2> commands;
  std::optional<rclcpp_action::GoalUUID> active_arm, child_id;
  bool sending_child{};
  rclcpp::TimerBase::SharedPtr timer;
  std::unique_ptr<Planner> planner;
  std::string physical, model_id;

  Impl()
  {
    node = std::make_shared<rclcpp::Node>(
      "identification_manager", rclcpp::NodeOptions().use_global_arguments(false));
    controllers = node->create_client<Controllers>("/controller_manager/list_controllers");
    world = node->create_client<Scene>("/get_planning_scene");
    jtc = rclcpp_action::create_client<Move>(node, kArm);
    planning_group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    for (std::string op : {"start_server", "stop_server", "get_status", "preview"}) {
      controls.push_back(node->create_service<Service>("/identification/" + op,
        [this, op](std::shared_ptr<Service::Request> req, std::shared_ptr<Service::Response> rep) {
          control(op, *req, *rep);
        }, rmw_qos_profile_services_default, op == "preview" ? planning_group : nullptr));
    }
    lease = node->create_subscription<Lease>("/identification/lease", rclcpp::QoS(1),
      [this](const Lease & msg) {
        std::lock_guard<std::mutex> lock(guard);
        if (!owned || uuid != msg.goal_id.uuid || msg.stamp.nanosec >= 1000000000u) {return;}
        const int64_t stamp = static_cast<int64_t>(msg.stamp.sec) * 1000000000 + msg.stamp.nanosec;
        if (stamp <= last_stamp || !gi::fresh_stamp(stamp, node->now().nanoseconds(), .5)) {return;}
        if (ticks() > heartbeat) {lost = true; return;}
        last_stamp = stamp;
        heartbeat = ticks() + 1000;
      });
    for (size_t k = 0; k < statuses.size(); ++k) {
      const std::string topic = k ? kGripper : kArm;
      commands[k] = node->create_subscription<trajectory_msgs::msg::JointTrajectory>(
        k ? "/gripper_trajectory_controller/joint_trajectory" : "/arm_trajectory_controller/joint_trajectory",
        rclcpp::QoS(1).best_effort(), [this](const trajectory_msgs::msg::JointTrajectory &) {
          if (owned) {locked = true;}
        });
      statuses[k] = node->create_subscription<Status>(
        topic + "/_action/status", rclcpp::QoS(1).reliable().transient_local(),
        [this, k](const Status & s) {
          std::lock_guard<std::mutex> lock(guard);
          moving[k] = std::any_of(s.status_list.begin(), s.status_list.end(),
            [](const auto & row) {return row.status >= 1 && row.status <= 3;});
          if (!k) {
            active_arm.reset();
            for (const auto & row : s.status_list) {
              if (row.status < 1 || row.status > 3) {continue;}
              if (owned && active_arm) {locked = true;}
              active_arm = row.goal_info.goal_id.uuid;
            }
            if (owned && active_arm && !sending_child && active_arm != child_id) {locked = true;}
          } else if (owned && moving[k]) {locked = true;}
        });
    }
    timer = node->create_wall_timer(5ms, [this]() {drain();});
    executor.add_node(node);
    spin = std::thread([this]() {executor.spin();});
  }

  ~Impl()
  {
    shutdown.store(true);
    arrived.notify_all();
    executor.cancel();
    if (spin.joinable()) {spin.join();}
    if (worker.joinable()) {worker.join();}
    if (owned) {compensation_state().task.store(Task::Idle);}
  }

  // Must hold guard. A speed excursion resets readiness, whereas changes
  // to the preview anchor invalidate the token even between status polls.
  void observe_start(const Frame & f)
  {
    const auto gap = f.sample.source_ns - latest.sample.source_ns;
    const bool reset = !fresh(f) || gap < 0 ||
      f.boot != latest.boot || f.epoch != latest.epoch || f.source != latest.source ||
      f.lease != latest.lease || f.pos_vel != latest.pos_vel || f.speed_cap != latest.speed_cap ||
      (latest.cycle && f.cycle != latest.cycle + 1) || gap >= 250000000;
    if (reset) {start_check.reset();}
    if (fresh(f)) {start_check.observe(f.sample);}
    if (owned) {return;}
    const auto invalid = [&](const Preview & p) -> std::string {
        if (reset || !fresh(f, p.timeout_ms) || gap >= p.timeout_ms * 1.e6) {
          return "预览期间反馈中断或会话变化，请重新预览";
        }
        return p.anchor_issue(f);
      };
    if (planning_seed && planning_issue.empty()) {planning_issue = invalid(*planning_seed);}
    for (auto & ep : endpoints) {
      if (!ep.preview) {continue;}
      ep.invalidated = invalid(*ep.preview);
      if (!ep.invalidated.empty()) {ep.preview.reset();}
    }
  }

  Json start_status(const Endpoint & ep) const
  {
    const bool current = fresh(latest, 50.);
    return {{"ready", current && start_check.ready()}, {"revision", start_check.revision},
      {"quiet_ms", current ? start_check.quiet_ms() : 0},
      {"reason", current ? start_check.reason : "feedback"},
      {"axis", current ? start_check.axis : 0}, {"value", current ? start_check.value : 0.},
      {"invalidated", ep.invalidated}};
  }

  void drain()
  {
    std::lock_guard<std::mutex> lock(guard);
    Frame f;
    while (input.pop(f)) {
      const bool same = f.sample.source_ns == latest.sample.source_ns;
      observe_start(f);
      latest = f;
      if (!owned || (same && f.admitted)) {continue;}
      if (frames.size() >= 1024) {locked = true; break;}
      frames.push_back(f);
    }
    arrived.notify_all();
    for (auto & ep : endpoints) {
      if (ep.stopping && !locked && Clock::now() >= ep.retire_after &&
        (owner.empty() || &ep != &endpoints[index_of(owner)]))
      {
        ep.server.reset();
        ep.stopping = false;
      }
    }
  }

  void verify_controllers(bool pos_vel)
  {
    if (!jtc->action_server_is_ready() ||
      node->count_subscribers("/stm32/joint_commands") == 0 ||
      node->count_subscribers(pos_vel ? "/stm32/joint_commands_v2" : "/stm32/joint_commands_masked") == 0)
    {
      throw std::runtime_error("普通 JTC 或命令订阅未就绪");
    }
    const auto answer = request(controllers, std::make_shared<Controllers::Request>());
    std::set<std::string> names;
    size_t active = 0;
    for (const auto & item : answer->controller) {
      if (!names.insert(item.name).second) {throw std::runtime_error("重复的控制器名称");}
      if (item.state == "inactive" && item.claimed_interfaces.empty()) {continue;}
      if (item.state != "active") {throw std::runtime_error("控制器接口未稳定");}
      ++active;
    }
    if (active != (pos_vel ? 3u : 4u)) {throw std::runtime_error("七轴轨迹控制器组与驱动不符");}
    const auto require = [&](const std::string & name, const std::string & type,
        const std::vector<std::string> & joints, std::vector<std::string> commands) {
        std::vector<std::string> expected;
        for (const auto & joint : joints) {
          for (const auto & suffix : commands) {expected.push_back(joint + "/" + suffix);}
        }
        for (const auto & item : answer->controller) {
          if (item.name == name && item.type == type && item.state == "active" &&
            item.claimed_interfaces.size() == expected.size() &&
            std::is_permutation(expected.begin(), expected.end(), item.claimed_interfaces.begin()))
          {
            return;
          }
        }
        throw std::runtime_error("普通轨迹控制器状态或接口不符 " + name);
      };
    const std::string type = "joint_trajectory_controller/JointTrajectoryController";
    std::vector<std::string> joints{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
    require("joint_state_broadcaster", "joint_state_broadcaster/JointStateBroadcaster", {}, {});
    require("arm_trajectory_controller", type, joints, {"position", "velocity"});
    require("gripper_trajectory_controller", type, {"gripper_finger_left_joint"}, {"position", "velocity"});
    if (!pos_vel) {
      require("gravity_compensation_controller",
        "microros_stm32h723_bridge/GravityCompensationController", joints, {"effort"});
    }
  }

  bool refresh_world()
  {
    if (!world->service_is_ready()) {
      planner->scene(moveit_msgs::msg::PlanningScene{});
      return false;
    }
    auto req = std::make_shared<Scene::Request>();
    const auto & c = req->components;
    req->components.components = c.WORLD_OBJECT_GEOMETRY | c.ROBOT_STATE_ATTACHED_OBJECTS | c.OCTOMAP;
    planner->scene(request(world, req)->scene);
    return true;
  }

  Json prepare(const Service::Request & req)
  {
    const auto k = index_of(req.kind);
    Frame seed;
    uint64_t generation;
    {
      std::lock_guard<std::mutex> lock(guard);
      auto & ep = endpoints[k];
      if (!ep.server || ep.stopping || previewing || owned || locked || moving[0] || moving[1] ||
        !fresh(latest)) {throw std::runtime_error("服务未就绪、运动占用、保护锁定或无新鲜的轨迹反馈");}
      ep.preview.reset();
      generation = ++ep.generation;
      seed = latest;
      ep.invalidated.clear();
      planning_seed.emplace();
      planning_seed->seed = seed;
      planning_seed->kind = req.kind;
      planning_seed->revision = compensation_state().revision.load();
      planning_issue.clear();
      previewing = true;
    }
    try {
      const auto settings = Json::parse(req.settings_json);
      verify_controllers(seed.pos_vel);
      if (!planner) {
        physical = ament_index_cpp::get_package_share_directory("rebotarm_gazebo") +
          "/urdf/rebotarm.urdf";
        const auto cfg = ament_index_cpp::get_package_share_directory("rebotarm_moveit_config") +
          "/config";
        planner = std::make_unique<Planner>(physical, cfg);
        model_id = std::string(gi::kBasis) + "/" + gravity_trace::fingerprint(physical);
      }
      auto plan = plan_task(*planner, req.kind, settings, seed, refresh_world(), model_id);
      std::lock_guard<std::mutex> lock(guard);
      auto & ep = endpoints[k];
      if (!ep.server || ep.stopping || ep.generation != generation || !fresh(latest, plan.timeout_ms)) {
        throw std::runtime_error("预览期间会话已变化，请重试");
      }
      planning_seed.reset();
      if (!planning_issue.empty()) {throw std::runtime_error(planning_issue);}
      const auto issue = plan.anchor_issue(latest);
      if (!issue.empty()) {throw std::runtime_error(issue);}
      plan.summary["start_check"] = start_status(ep);
      plan.summary["session"] = {{"manager_pid", ::getpid()}, {"boot_id", std::to_string(seed.boot)},
        {"source_id", std::to_string(seed.source)}, {"control_epoch", seed.epoch}, {"lease_id", seed.lease}};
      ep.preview = std::move(plan);
      previewing = false;
      return ep.preview->summary;
    } catch (...) {
      std::lock_guard<std::mutex> lock(guard);
      planning_seed.reset();
      previewing = false;
      throw;
    }
  }

  void control(const std::string & op, const Service::Request & req, Service::Response & rep)
  {
    try {
      const auto k = index_of(req.kind);
      if (req.settings_json.size() > 1024 || (op != "preview" && !req.settings_json.empty())) {
        throw std::invalid_argument("非法的辨识服务参数");
      }
      if (op == "preview") {
        rep.state_json = prepare(req).dump();
      } else {
        std::lock_guard<std::mutex> lock(guard);
        auto & ep = endpoints[k];
        if (op == "start_server") {
          if (ep.stopping || locked) {throw std::runtime_error("正在停止或已锁定");}
          if (!ep.server) {start(k, req.kind);}
        } else if (op == "stop_server") {
          ep.preview.reset();
          ++ep.generation;
          if (ep.server) {
            ep.stopping = true;
            if (owner == req.kind) {cancel = true;}
          }
        }
        const auto state = [](const auto & e) {
            return e.stopping ? "stopping" : (e.server ? "ready" : "off");
          };
        Json s{{"gravity", state(endpoints[0])}, {"friction", state(endpoints[1])},
          {"owner", owner}, {"command_id", command}, {"locked", bool(locked)}, {"version", 2},
          {"ready", fresh(latest)}, {"manager_pid", ::getpid()}, {"boot_id", std::to_string(latest.boot)},
          {"control_epoch", latest.epoch}, {"drive", latest.pos_vel ? "POS_VEL" : "MIT"},
          {"start_check", start_status(ep)},
          {"last", ep.last}};
        rep.state_json = s.dump();
      }
      rep.success = true;
    } catch (const std::exception & e) {rep.success = false; rep.message = e.what();}
  }

  void start(size_t k, const std::string & kind)
  {
    endpoints[k].server = rclcpp_action::create_server<Action>(
      node, "/identification/" + kind + "/identify",
      [this, k, kind](const rclcpp_action::GoalUUID & id, std::shared_ptr<const Action::Goal> g) {
        std::lock_guard<std::mutex> lock(guard);
        auto & ep = endpoints[k];
        const auto reject = rclcpp_action::GoalResponse::REJECT;
        if (g->kind != kind || g->command_id.empty() || g->command_id.size() > 80 ||
          g->command_id.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-")
          != std::string::npos || !ep.preview || ep.stopping || !ep.server ||
          g->preview_id != ep.preview->token || ep.preview->expires <= Clock::now() ||
          previewing || shutdown || owned || locked || moving[0] || moving[1] ||
          !start_check.ready() || !fresh(latest, std::min(50., ep.preview->timeout_ms)))
        {
          return reject;
        }
        auto & state = compensation_state();
        std::lock_guard<std::mutex> transaction(state.transaction);
        if (state.task.load() != Task::Idle) {return reject;}
        try {ep.preview->verify(latest);} catch (...) {return reject;}
        if (!permits.push({latest.reference, latest.reference, latest.reference, latest.gripper_reference})) {
          return reject;
        }
        uuid = id;
        owner = kind;
        command = g->command_id;
        last_stamp = 0;
        cancel = lost = stopping = false;
        cancelling_jtc = false;
        sending_child = false;
        child_id.reset();
        frames.clear();
        heartbeat = ticks() + 3000;
        deadline = ticks() + 3000;
        state.limit.store(ep.preview->effort);
        state.tested_mask.store(ep.preview->mask);
        state.settled.store(false);
        state.task.store(k == 0 ? Task::Gravity : Task::Friction);
        ep.last = {{"stage", "PRECHECK"}, {"terminal", false}, {"command_id", command}};
        owned = true;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](const std::shared_ptr<Handle> handle) {
        std::lock_guard<std::mutex> lock(guard);
        if (!owned || uuid != handle->get_goal_id()) {return rclcpp_action::CancelResponse::REJECT;}
        cancel = true;
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this, k](const std::shared_ptr<Handle> handle) {
        if (worker.joinable()) {worker.join();}
        std::lock_guard<std::mutex> lock(guard);
        goal = handle;
        auto plan = std::move(*endpoints[k].preview);
        for (auto & ep : endpoints) {ep.preview.reset();}
        worker = std::thread([this, plan = std::move(plan)]() {
            run(plan);
          });
      });
  }

  // Only the worker below can issue a child action. Status, lease, ROS
  // replies and cancellation continue on the independent executor.
  struct Run
  {
    explicit Run(const Preview & p) : plan(p), frame(p.seed) {}
    const Preview & plan;
    Frame frame;
    std::unique_ptr<gravity_trace::Recorder> trace;
    std::shared_future<Child::SharedPtr> submitted;
    Child::SharedPtr child;
    std::shared_future<Child::WrappedResult> result;
    bool pending{}, trajectory_known{true};
    size_t pose{}, count{}, raw{}, selected{}, band{}, pairs{}, sequence{};
    double speed{}, quiet{}, minimum{INFINITY};
    std::string stage{"PRECHECK"}, last_feedback, message;
    Clock::time_point start{Clock::now()}, sent{};
    uint8_t phase{gi::PHASE_ARMING};
    std::vector<gi::GravityPose> observations;
    ArmValues previous_mean{};
    Json windows_used = Json::array();
    std::vector<gi::Reading> sweep;
    std::vector<Plateau> windows;
    gi::ArmRanges approach{};
    double origin{};
    std::vector<size_t> relaxed;
    std::string review_notes;
    const ArmValues & target() const {return plan.poses.at(pose);}
  };

  void feedback(Run & task, const std::string & stage, uint8_t phase, std::string text = "")
  {
    const auto now = Clock::now();
    task.stage = stage;
    task.phase = phase;
    if (stage == task.last_feedback && now - task.sent < 100ms) {return;}
    const auto & r = task.frame.sample;
    auto f = std::make_shared<Action::Feedback>();
    f->phase = phase;
    f->pose_index = task.pose;
    f->pose_count = task.plan.count;
    f->active_joint_mask = task.plan.mask;
    f->measured_effort_nm.assign(r.measured.begin(), r.measured.end());
    f->model_effort_nm.assign(r.model.begin(), r.model.end());
    for (size_t j = 0; j < 6; ++j) {f->residual_nm.push_back(r.measured[j] - r.model[j]);}
    f->message = text;
    auto s = Json{{"kind", task.plan.kind}, {"stage", stage}, {"phase", phase},
      {"sequence", ++task.sequence}, {"session", task.plan.summary.at("session")},
      {"pose_index", task.pose}, {"pose_count", task.plan.count}, {"target", task.target()},
      {"position", r.position}, {"velocity", r.velocity}, {"measured_effort_nm", r.measured},
      {"model_effort_nm", r.model}, {"residual_nm", f->residual_nm},
      {"reference", task.frame.reference}, {"joint_mask", task.plan.mask},
      {"source_ns", std::to_string(r.source_ns)}, {"valid_frames", task.count},
      {"selected_frames", task.selected}, {"rejected_frames", task.raw - task.selected},
      {"raw_frames", task.raw}, {"quiet_s", task.quiet}, {"clearance_mm", task.minimum},
      {"elapsed_s", std::chrono::duration<double>(now - task.start).count()},
      {"message", text}, {"axis", task.plan.axis + 1}, {"band", task.band},
      {"target_speed", task.speed}, {"pairs", task.pairs}, {"terminal", false},
      {"command_id", command}, {"goal_uuid", gravity_trace::trace_id(uuid)}};
    if (task.child) {s["jtc_goal"] = gravity_trace::trace_id(task.child->get_goal_id());}
    f->state_json = s.dump();
    {
      std::lock_guard<std::mutex> lock(guard);
      endpoints[index_of(owner)].last = s;
    }
    goal->publish_feedback(f);
    task.sent = now;
    task.last_feedback = stage;
  }

  void require_session(const Run & task)
  {
    if (shutdown || cancel || goal->is_canceling()) {throw std::runtime_error("已请求取消本次任务");}
    if (lost || ticks() > heartbeat) {throw std::runtime_error("辨识控制租约超时");}
    if (locked) {
      std::lock_guard<std::mutex> lock(guard);
      gi::table::require_clearance(latest.sample.position, gi::table::kLiveMm);
      throw std::runtime_error("底层安全保护已锁定，请核验停稳与控制状态");
    }
    if (!task.trace || !task.trace->intact()) {throw std::runtime_error("原始记录不完整");}
    deadline = ticks() + 2000;
  }

  // Read each distinct hardware time exactly once. The steady-clock fence
  // keeps pre-ack frames out of the settling and sampling windows.
  Frame next(Run & task, bool stopping = false, bool defer_trace = false)
  {
    if (!stopping) {require_session(task);}
    Frame f;
    {
      std::unique_lock<std::mutex> lock(guard);
      if (!arrived.wait_for(lock, std::chrono::duration<double, std::milli>(task.plan.timeout_ms),
        [this]() {return !frames.empty() || shutdown.load();}) || shutdown || frames.empty())
      {
        throw std::runtime_error("没有新鲜反馈");
      }
      f = frames.front();
      frames.pop_front();
    }
    auto & r = f.sample;
    r.model = planner->nominal(r.position);
    // On success the capture loop records the frame after evaluating the
    // window. Always retain an invalid/aborting frame for diagnosis as well.
    struct TraceOnExit {
      Run & task;
      gi::Reading & reading;
      bool deferred;
      ~TraceOnExit() {
        if (task.trace && (!deferred || std::uncaught_exceptions())) {
          task.trace->state(reading, task.phase, task.pose, &task.target());
        }
      }
    } log{task, r, defer_trace};
    ++task.raw;
    const auto & p = task.plan;
    // Diagnose contact even if the synchronous write has already latched HOLD.
    if (!stopping) {gi::table::require_clearance(r.position, gi::table::kLiveMm);}
    if (!f.admitted || f.pos_vel != p.seed.pos_vel || f.boot != p.seed.boot || f.epoch != p.seed.epoch ||
      f.source != p.seed.source || f.lease != p.seed.lease || std::abs(f.gripper - p.seed.gripper) > .003 ||
      f.speed_cap != p.seed.speed_cap || compensation_state().revision.load() != p.revision ||
      r.source_ns <= task.frame.sample.source_ns ||
      (task.raw > 1 && (r.stamp - task.frame.sample.stamp >= .25)))
    {
      throw std::runtime_error("反馈中断、时间跳变、夹爪移动或控制身份变化");
    }
    task.frame = f;
    task.minimum = std::min(task.minimum, gi::table::minimum(r.position).mm);
    if (!stopping) {
      if (p.gravity() && p.wide() && task.pose == 0) {
        if (!gi::in_wide_approach(r.position, planner->wide, task.approach)) {
          throw std::runtime_error("实测首段超出确认范围");
        }
      } else if (!gi::inside(r.position, p.gravity() && p.wide() ? planner->wide : planner->hard)) {
        throw std::runtime_error("实测姿态超出确认范围");
      }
      for (size_t j = 0; j < 6; ++j) {
        if (!(std::abs(r.model[j]) <= gi::effort_limit(j, gi::kIdentificationEffortLimits[j], p.effort))) {
          throw std::runtime_error("实测姿态模型力矩超限 J" + std::to_string(j + 1));
        }
      }
    }
    return f;
  }

  void fence(Run & t, Clock::time_point boundary)
  {
    while (next(t).received <= boundary) {}
    if (!fresh(t.frame, t.plan.timeout_ms)) {throw std::runtime_error("等待新反馈超时");}
  }

  void execute_segment(Run & task, const Segment & leg)
  {
    require_session(task);
    const auto & p = task.plan;
    const auto & knots = leg.knots;
    const auto & from = knots.front().q;
    if (!fresh(task.frame, p.timeout_ms) ||
      !gi::stationary(task.frame.sample.position, from, task.frame.sample.velocity,
        .02, gi::kStartTolerance))
    {
      throw std::runtime_error("规划后起点已变化，禁止下发");
    }
    if (!task.pose) {p.verify(task.frame);}
    {
      std::lock_guard<std::mutex> lock(guard);
      if (moving[0] || moving[1]) {throw std::runtime_error("已有在途轨迹");}
      if (!task.pose) {
        p.verify(latest);
        if (!fresh(latest, std::min(50., p.timeout_ms))) {
          throw std::runtime_error("首段发送前反馈过期，未下发轨迹");
        }
        if (!start_check.ready()) {
          const auto joint = start_check.axis ? "J" + std::to_string(start_check.axis) + " " : "";
          const std::string reason = start_check.reason;
          const auto why = reason == "oscillation" ? "反复换向" :
            reason == "observing" ? "位移后观察中" :
            reason == "history" ? "连续反馈不足 2 s" :
            reason == "gap" ? "反馈间隔过长" :
            reason == "speed" ? "近期速度超限" :
            reason == "span" ? "近期位置变化过大" : "等待静稳";
          throw std::runtime_error("首段发送前" + joint + why + "，连续静稳 " +
                  std::to_string(start_check.quiet_ms()) + "/300 ms，未下发轨迹");
        }
        if (gi::largest_delta(latest.sample.position, from) > gi::kStartTolerance) {
          throw std::runtime_error("首段接缝偏差超过 0.003 rad，未下发轨迹");
        }
      }
    }
    const Corridor gate{task.frame.reference, p.gravity() ? from : leg.low,
      p.gravity() ? knots.back().q : leg.high, p.seed.gripper_reference};
    if (!permits.push(gate)) {throw std::runtime_error("路径保护队列已满");}
    Move::Goal child;
    child.trajectory.joint_names = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
    for (const auto & knot : knots) {
      auto & point = child.trajectory.points.emplace_back();
      point.positions.assign(knot.q.begin(), knot.q.end());
      point.velocities.assign(knot.v.begin(), knot.v.end());
      point.time_from_start = rclcpp::Duration::from_seconds(knot.seconds);
    }
    // Cancellation of an unacknowledged goal is deferred to its exact handle.
    // A failed submission without a known terminal is treated as uncertain.
    task.origin = task.frame.sample.stamp;
    const auto origin_ns = task.frame.sample.source_ns;
    task.pending = true;
    task.trajectory_known = false;
    {
      std::lock_guard<std::mutex> lock(guard);
      if (moving[0] || moving[1]) {
        task.pending = false;
        task.trajectory_known = true;
        throw std::runtime_error("轨迹控制器已被占用");
      }
      sending_child = true;
    }
    task.submitted = jtc->async_send_goal(child);
    task.trace->event("move", task.pose, &task.target());
    const auto stop = Clock::now() + std::chrono::duration<double>(knots.back().seconds + 5.);
    const auto ack_limit = Clock::now() + 2s;
    while (task.submitted.wait_for(0ms) != std::future_status::ready) {
      if (Clock::now() >= ack_limit) {throw std::runtime_error("JTC 目标受理超时");}
      next(task);
    }
    task.child = task.submitted.get();
    task.submitted = {};
    {
      std::lock_guard<std::mutex> lock(guard);
      sending_child = false;
      if (task.child) {child_id = task.child->get_goal_id();}
      if (active_arm && active_arm != child_id) {locked = true;}
    }
    if (!task.child) {
      task.pending = false;
      task.trajectory_known = true;
      throw std::runtime_error("JTC 拒绝轨迹");
    }
    task.result = jtc->async_get_result(task.child);
    while (task.result.wait_for(0ms) != std::future_status::ready) {
      if (Clock::now() >= stop) {throw std::runtime_error("JTC 执行超时");}
      // Classify this exact source frame before recording a sweep. Frames
      // before JTC acceptance intentionally have no sweep metadata.
      next(task, false, !p.gravity());
      if (p.gravity()) {
        feedback(task, "MOVING", gi::PHASE_MOVING);
      } else {
        const auto & r = task.frame.sample;
        const auto elapsed = r.stamp - task.origin;
        const auto it = std::find_if(task.windows.begin(), task.windows.end(),
          [elapsed](const auto & w) {return w.begin <= elapsed && w.end >= elapsed;});
        task.speed = it == task.windows.end() ? 0. : it->speed;
        task.band = it == task.windows.end() ? 0 : it->band + 1;
        task.trace->state(r, gi::PHASE_MOVING, task.pose, &task.target(),
          {origin_ns, task.band, task.speed});
        if (task.sweep.size() >= 40000) {throw std::runtime_error("摩擦数据超出记录上限");}
        task.sweep.push_back(r);
        if (it != task.windows.end()) {
          ++task.count;
          ++task.selected;
        }
        feedback(task, it == task.windows.end() ? "TRANSITION" :
          (it->speed > 0 ? "FORWARD" : "REVERSE"), gi::PHASE_MOVING);
      }
    }
    const auto outcome = task.result.get();
    task.pending = false;
    task.trajectory_known = outcome.code != rclcpp_action::ResultCode::UNKNOWN;
    task.child.reset();
    task.result = {};
    if (outcome.code != rclcpp_action::ResultCode::SUCCEEDED || !outcome.result ||
      outcome.result->error_code != Move::Result::SUCCESSFUL)
    {
      throw std::runtime_error("普通 JTC 轨迹未成功" +
        (outcome.result ? " " + outcome.result->error_string : ""));
    }
    task.trace->event("arrival", task.pose, &task.target());
  }

  void capture(Run & task)
  {
    const auto & p = task.plan;
    gi::Capture window;
    const auto boundary = Clock::now();
    const auto arrival = boundary + 5s;
    const auto timeout = arrival + std::chrono::duration<double>(
      p.observation() + p.settle + p.window);
    uint8_t review = 0;
    task.count = 0;
    feedback(task, "WAIT_ARRIVAL", gi::PHASE_HOLD_SETTLE);
    const bool check_scene = p.sampling == gi::Sampling::MeasuredJ123 || p.plateau;
    double sample_clearance = INFINITY;
    if (check_scene && refresh_world() != p.live_scene) {
      throw std::runtime_error("实测采样前规划场景来源已变化");
    }
    // Refresh time counts against arrival. Drain older frames through next()
    // for safety and recording, without awarding them settling credit.
    const auto eligible_after = check_scene ? Clock::now() : boundary;
    while (true) {
      const auto f = next(task, false, true);
      struct WindowRecord {
        Run & task;
        const gi::Reading & reading;
        uint8_t phase = gi::PHASE_HOLD_SETTLE;
        bool recorded = false;
        void commit() {
          if (!recorded) {task.trace->state(reading, phase, task.pose, &task.target());}
          recorded = true;
        }
        ~WindowRecord() {commit();}
      } record{task, f.sample};
      if (f.received <= eligible_after) {continue;}
      const auto & r = f.sample;
      const auto now = Clock::now();
      if (now > timeout) {
        throw std::runtime_error(window.timeout_detail(task.pose, p.settle, .02, p.drift(), p.plateau));
      }
      gi::PoseError err{r.position, task.target(), .03, p.sampling};
      if (!window.at_pose(err, task.pose, now >= arrival)) {
        task.quiet = 0;
        feedback(task, "WAIT_ARRIVAL", gi::PHASE_HOLD_SETTLE, err.detail(task.pose));
        continue;
      }
      const double clearance = check_scene ?
        planner->check_sample(r.position, f.gripper, task.pose + 1) : INFINITY;
      const bool complete = window.append(
        r, .02, p.drift(), p.settle, p.window, p.plateau ? &task.target() : nullptr);
      task.quiet = window.quiet_since ? std::min(p.settle, r.stamp - window.quiet_since) : 0.;
      task.count = window.samples.size();
      if (window.first) {
        record.phase = gi::PHASE_CAPTURING;
        ++task.selected;
        sample_clearance = std::min(sample_clearance, clearance);
        review |= err.review_mask();
        feedback(task, "CAPTURING", gi::PHASE_CAPTURING, gi::review_note(task.pose, err.review_mask()));
      } else {
        const auto hint = !p.plateau ? "" : window.quiet_since ?
          "位置观察通过，等待连续低速 0.30 s" : "连续短窗要求位置稳定 2 s，再等待连续低速";
        feedback(task, "SETTLING", gi::PHASE_HOLD_SETTLE, hint);
      }
      if (!complete) {continue;}
      record.commit();
      feedback(task, "CHECK_SAMPLE", gi::PHASE_CAPTURING, gi::review_note(task.pose, review));
      auto & data = task.observations.emplace_back();
      ArmValues mean{};
      for (const auto & sample : window.samples) {
        data.add(sample.position, sample.measured, sample.model);
        for (size_t j = 0; j < 6; ++j) {mean[j] += sample.position[j] / window.samples.size();}
      }
      task.previous_mean = mean;
      const auto quality = gi::window_stability(window.samples);
      task.windows_used.push_back({{"pose", task.pose + 1}, {"count", window.samples.size()},
        {"first_ns", std::to_string(window.samples.front().source_ns)},
        {"last_ns", std::to_string(window.samples.back().source_ns)},
        {"stability", {{"position_span_rad", quality.position_span},
          {"velocity_peak_rad_s", quality.velocity_peak}, {"velocity_rms_rad_s", quality.velocity_rms},
          {"effort_std_nm", quality.effort_std}, {"effort_span_nm", quality.effort_span},
          {"effort_slope_nm_s", quality.effort_slope}, {"effort_half_delta_nm", quality.effort_half_delta}}},
        {"position", mean}, {"measured_effort_nm", data.measured},
        {"nominal_effort_nm", data.nominal}, {"review_mask", review}});
      if (check_scene) {task.windows_used.back()["min_sample_clearance_mm"] = sample_clearance;}
      if (review) {
        task.relaxed.push_back(task.pose + 1);
        task.review_notes += " " + gi::review_note(task.pose, review);
      }
      task.trace->event("captured", task.pose, &task.target(), gi::review_note(task.pose, review).c_str());
      if (!permits.push({f.reference, f.reference, f.reference, p.seed.gripper_reference})) {
        throw std::runtime_error("未能锁定末姿");
      }
      return;
    }
  }

  bool verify_stop(Run & t)
  {
    // The worker may only cancel and verify the already submitted JTC goal.
    // Keep the independent deadline live while waiting for that terminal.
    deadline = ticks() + 4500;
    stopping = true;
    const auto limit = Clock::now() + 2s;
    if (t.pending) {
      if (!t.child && t.submitted.valid()) {
        if (t.submitted.wait_until(limit) != std::future_status::ready) {return false;}
        t.child = t.submitted.get();
        if (!t.child) {t.trajectory_known = true;}
      }
      if (t.child) {
        if (!t.result.valid()) {t.result = jtc->async_get_result(t.child);}
        if (t.result.wait_for(0s) != std::future_status::ready) {
          cancelling_jtc = true;
          jtc->async_cancel_goal(t.child);
        }
        if (t.result.wait_until(limit) != std::future_status::ready) {return false;}
        t.trajectory_known = t.result.get().code != rclcpp_action::ResultCode::UNKNOWN;
        t.child.reset();
      }
      t.pending = false;
    }
    if (!t.trajectory_known) {return false;}
    const auto after = Clock::now();
    feedback(t, "VERIFY_STOP", gi::PHASE_VERIFY_STOP, t.message);
    double since = 0;
    ArmValues anchor{};
    while (Clock::now() < after + 2s && !shutdown) {
      const auto f = next(t, true);
      if (f.received <= after || !fresh(f, t.plan.timeout_ms)) {continue;}
      const auto & r = f.sample;
      if (!since) {anchor = r.position;}
      if (!gi::stationary(r.position, anchor, r.velocity, .02, .01)) {since = 0; continue;}
      if (!since) {since = r.stamp;}
      if (r.stamp - since >= .15) {
        std::lock_guard<std::mutex> lock(guard);
        if (!moving[0] && !moving[1]) {return true;}
      }
    }
    return false;
  }

  Json execute(Run & task)
  {
    const auto & p = task.plan;
    task.trace = gravity_trace::Recorder::for_task(physical);
    if (!task.trace) {throw std::runtime_error("原始数据记录器不可用");}
    const auto & seed = p.seed;
    gravity_trace::Goal header{uuid, p.trace_mode(), p.mask, p.settle, p.window, .03, .02, p.drift(),
      p.effort, uint32_t(p.count), seed.boot, seed.source, seed.epoch, seed.lease,
      !p.gravity(), p.learned_gravity};
    header.compensation_revision = p.revision;
    header.gravity_beta = p.gravity_beta;
    header.plateau = p.plateau;
    header.triple = p.profile == "triple";
    header.timeout_ms = p.timeout_ms;
    header.transition_speed = p.gravity() ? p.speed : 0.;
    std::copy(command.begin(), command.end(), header.command_id.begin());
    std::copy(p.token.begin(), p.token.end(), header.preview_id.begin());
    task.trace->start(header);
    if (p.wide() && p.gravity()) {
      task.approach = gi::wide_start_limits(seed.sample.position, planner->hard, planner->wide);
    }
    feedback(task, "PRECHECK", gi::PHASE_ARMING);
    const auto ready_by = Clock::now() + 3s;
    while (true) {
      next(task);
      if (Clock::now() > ready_by) {throw std::runtime_error("任务租约、原始记录或模型前馈未就绪");}
      std::lock_guard<std::mutex> lock(guard);
      if (last_stamp && task.trace->started() && (p.seed.pos_vel || compensation_state().settled.load())) {break;}
    }
    for (size_t i = 0; i < p.count; ++i) {
      task.pose = i;
      task.count = 0;
      task.quiet = 0.;
      feedback(task, "PLANNING", gi::PHASE_ARMED);
      verify_controllers(seed.pos_vel);
      if (refresh_world() != p.live_scene || model_id != std::string(gi::kBasis) + "/" +
        gravity_trace::fingerprint(physical))
      {
        throw std::runtime_error("规划场景来源或物理模型已变化");
      }
      fence(task, Clock::now());
      if (i == 0) {p.verify(task.frame);}
      else {
        gi::PoseError previous{task.frame.sample.position, p.poses[i - 1], .03, p.sampling};
        if (!gi::ready_for_next(previous, task.previous_mean, task.frame.sample.velocity, .02, p.drift())) {
          throw std::runtime_error("上一姿态已发生偏移或尚未停稳");
        }
      }
      const auto leg = p.segment(*planner, task.frame, i);
      if (!p.gravity()) {task.windows = plateaus(leg, p.axis);}
      fence(task, Clock::now());
      feedback(task, "MOVING", gi::PHASE_MOVING);
      execute_segment(task, leg);
      if (p.gravity()) {capture(task);}
    }
    require_session(task);
    Json report;
    if (p.gravity()) {
      feedback(task, "BUILD_REGRESSOR", gi::PHASE_FITTING);
      feedback(task, "FITTING", gi::PHASE_FITTING);
      const auto result = gi::solve_gravity(task.observations, p.mask);
      feedback(task, "VALIDATING", gi::PHASE_FITTING);
      report = gravity_report(p, result);
      task.message = result.message;
    } else {
      feedback(task, "PAIRING", gi::PHASE_FITTING);
      const auto result = fit_friction(task.sweep, task.windows, p.axis, task.origin);
      task.pairs = result.count;
      task.selected = 2 * result.count;
      feedback(task, "FITTING", gi::PHASE_FITTING);
      report = friction_report(p, result);
      task.message = result.message;
      feedback(task, "VALIDATING", gi::PHASE_FITTING, result.message);
    }
    report["preview"] = p.summary;
    report["min_live_mm"] = task.minimum;
    return report;
  }

  void run(const Preview & p) noexcept
  {
    Run t(p);
    Json report = Json::object();
    auto result = std::make_shared<Action::Result>();
    bool completed = false;
    try {
      report = execute(t);
      require_session(t);
      completed = true;
    } catch (const std::exception & e) {
      t.message = e.what();
      if (t.trace) {t.trace->event("abort", t.pose, &t.target(), e.what());}
    }
    try {
      if (!completed) {feedback(t, "ABORTING", gi::PHASE_ABORTING, t.message);}
      result->stop_verified = verify_stop(t);
    } catch (const std::exception & e) {
      t.message += std::string("。停稳核验异常 ") + e.what();
    }
    if (!result->stop_verified) {locked = true;}
    t.message += t.review_notes;
    try {
      report["command_id"] = command;
      report["kind"] = p.kind;
      report["trace_id"] = gravity_trace::trace_id(uuid);
      if (p.gravity()) {
        // Preserve accepted windows even if a later pose timed out. Failure
        // diagnostics never enter the application path.
        report["review_poses"] = t.relaxed;
        report["windows"] = t.windows_used;
      }
      report["trace_complete"] = false;
      auto canceled = cancel.load() || goal->is_canceling();
      completed &= !canceled && !lost && !locked && ticks() <= heartbeat;
      if (locked) {t.message += "。保护锁定，禁止自动恢复，请按现场流程核验停机";}
      if (t.trace) {
        t.trace->finish(completed ? "success" : (canceled ? "canceled" : "failed"), t.message.c_str());
        const auto timeout = Clock::now() + 500ms;
        while (t.trace->intact() && !t.trace->flushed() && Clock::now() < timeout) {
          std::this_thread::sleep_for(5ms);
        }
        report["trace_complete"] = t.trace->flushed() && t.trace->intact();
        if (!report.at("trace_complete").get<bool>()) {
          completed = false;
          t.message += "。原始记录未完整落盘";
        }
        t.trace.reset();
      }
      std::lock_guard<std::mutex> lock(guard);
      auto & ep = endpoints[index_of(owner)];
      canceled |= cancel.load() || goal->is_canceling();
      completed &= !canceled && !lost && !locked && ticks() <= heartbeat;
      // stop_server is a management operation. ROS can only send CANCELED
      // after an accepted CancelGoal, so carry the task outcome separately.
      report["outcome"] = completed ? "succeeded" :
        (canceled && !locked && result->stop_verified ? "canceled" : "failed");
      report["stop_verified"] = result->stop_verified;
      report["raw_frames"] = t.raw;
      report["selected_frames"] = t.selected;
      report["rejected_frames"] = t.raw - t.selected;
      if (!completed) {report["applicable"] = false;}
      result->message = t.message;
      result->success = completed;
      result->fault_code = completed ? 0 : (locked ? 2 : 1);
      result->report_json = report.dump();
      ep.last = {{"kind", owner}, {"command_id", command}, {"goal_uuid", gravity_trace::trace_id(uuid)},
        {"terminal", true}, {"success", completed}, {"stop_verified", result->stop_verified},
        {"stage", locked ? "LOCKED" : (completed ? "SUCCEEDED" : (canceled ? "CANCELED" : "FAILED"))},
        {"message", result->message}, {"report", report}, {"raw_frames", t.raw}};
      if (goal->is_canceling()) {goal->canceled(result);}
      else if (completed) {goal->succeed(result);}
      else {goal->abort(result);}
      ep.retire_after = Clock::now() + 500ms;
      goal.reset();
      if (!locked) {
        compensation_state().task.store(Task::Idle);
        owned = false;
        owner.clear();
        command.clear();
      }
    } catch (const std::exception & e) {
      locked = true;
      RCLCPP_ERROR(node->get_logger(), "Identification terminal unknown: %s", e.what());
    }
  }
};

IdentificationManager::IdentificationManager() : impl_(std::make_unique<Impl>()) {}
IdentificationManager::~IdentificationManager() = default;
bool IdentificationManager::busy() const noexcept {return impl_->owned.load();}
bool IdentificationManager::locked() const noexcept {return impl_->locked.load();}
void IdentificationManager::trip() noexcept {impl_->locked.store(true);}

void IdentificationManager::read(const Frame & f) noexcept
{
  impl_->hold.observe(f.sample.position);
  if (!impl_->input.push(f) && busy()) {trip();}
}

bool IdentificationManager::permit(const Seven & target) noexcept
{
  if (!busy()) {return !locked();}
  while (impl_->permits.pop(impl_->corridor)) {impl_->hold.frozen = false;}
  bool matches = !impl_->hold.frozen && impl_->corridor.contains(target);
  if (!matches && impl_->cancelling_jtc) {
    matches = impl_->hold.accept(target, impl_->corridor.gripper);
  }
  const auto now = ticks();
  if (now > impl_->deadline || (!impl_->stopping && now > impl_->heartbeat + 50) || !matches) {
    trip();
  }
  return !locked();
}
}  // namespace microros_stm32h723_bridge::identification
