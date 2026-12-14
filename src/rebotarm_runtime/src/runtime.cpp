#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <microros_stm32h723_bridge/msg/motor_control_status.hpp>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rebotarm_calibration/worker.hpp>
#include <rebotarm_interfaces/action/run_task.hpp>
#include <rebotarm_interfaces/authority.hpp>
#include <rebotarm_interfaces/msg/object_array.hpp>
#include <rebotarm_interfaces/srv/manage_task.hpp>
#include <rebotarm_motion/backend.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <deque>
#include <fstream>
#include <mutex>
#include "rebotarm_runtime/evidence.hpp"

namespace rebotarm_runtime {
using namespace std::chrono_literals;
namespace fs = std::filesystem;
using Task = rebotarm_interfaces::action::RunTask;
using Handle = rclcpp_action::ServerGoalHandle<Task>;
using Service = rebotarm_interfaces::srv::ManageTask;
using Msg = rebotarm_interfaces::msg::TaskState;
using Objects = rebotarm_interfaces::msg::ObjectArray;
using Motor = microros_stm32h723_bridge::msg::MotorControlStatus;
using Joints = sensor_msgs::msg::JointState;
using Authority = rebotarm_interfaces::Authority;
using Worker = rebotarm_calibration::Worker;
using Update = rebotarm_motion::Update;

template<class T> Request request(const T &goal, const std::string &session = {}) {
  return {goal.command_id, goal.kind, goal.plan, goal.confirmation, session,
          goal.generation, goal.sequence, goal.object_id};
}

class Runtime : public rclcpp::Node {
 public:
  Runtime() : Node("rebotarm_runtime"),
    domain_(get_node_base_interface()->get_context()->get_domain_id()),
    dir_(rebotarm_interfaces::state_directory(domain_)),
    instance_(open(dir_.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC)) {
    if (instance_ < 0 || flock(instance_, LOCK_EX | LOCK_NB))
      throw std::runtime_error("A Runtime already owns this domain");
    profile_ = declare_parameter<std::string>("profile", "observe");
    if (profile_ != "observe" && profile_ != "motion" && profile_ != "calibration")
      throw std::invalid_argument("profile must be observe, motion or calibration");
    plans_ = declare_parameter<std::string>("plans", (dir_ / "plans").string());
    auto config = declare_parameter<std::string>("visual_pick_config",
      ament_index_cpp::get_package_share_directory("rebotarm_native_core") + "/config/visual_pick.json");
    remote_motion_ = declare_parameter<bool>("allow_remote_motion", false);
    if (profile_ != "observe") authority_ = std::make_unique<Authority>(domain_, true);
    scheduler_ = std::make_unique<Scheduler>((dir_ / "tasks.db").string());
    const auto &recovered = scheduler_->state();
    if (authority_ && recovered.terminal() && recovered.kind != "inspect" &&
        authority_->matches(recovered.id)) authority_->clear(recovered.id);
    fs::create_directories(dir_ / "runs");
    if (profile_ == "motion") backend_ = std::make_unique<rebotarm_motion::Backend>(*this, config);

    status_ = create_publisher<Msg>("/rebotarm/runtime/state", rclcpp::QoS(1).transient_local());
    manage_ = create_service<Service>("/rebotarm/runtime/manage",
      [this](Service::Request::SharedPtr req, Service::Response::SharedPtr response) {
        try { manage(*req, *response); }
        catch (const std::exception &e) {
          response->success = false;
          response->message = e.what();
          response->state = message(scheduler_->state());
        }
      });
    action_ = rclcpp_action::create_server<Task>(this, "/rebotarm/runtime/run",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Task::Goal> goal) {
        try {
          check(request(*goal));
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        } catch (const std::exception &e) {
          RCLCPP_WARN(get_logger(), "Rejected local goal: %s", e.what());
          return rclcpp_action::GoalResponse::REJECT;
        }
      },
      [this](std::shared_ptr<Handle> h) {
        if (h != goal_ || !scheduler_->owns(h->get_goal()->command_id, ""))
          return rclcpp_action::CancelResponse::REJECT;
        stop("本机请求取消");
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<Handle> h) {
        try { start(request(*h->get_goal()), h); }
        catch (const std::exception &e) {
          auto result = std::make_shared<Task::Result>();
          result->state = message(scheduler_->state());
          result->state.message = e.what();
          h->abort(result);
        }
      });

    objects_ = create_subscription<Objects>("/rebotarm/perception/objects", rclcpp::SensorDataQoS(),
      [this](Objects::ConstSharedPtr data) { inspect(*data); });
    motor_ = create_subscription<Motor>("/stm32/motor_control_status", rclcpp::SensorDataQoS(),
      [this](Motor::ConstSharedPtr data) { sample(*data); });
    joints_ = create_subscription<Joints>("/stm32/joint_states", rclcpp::SensorDataQoS(),
      [this](Joints::ConstSharedPtr data) {
        bool stable = true;
        for (int i = 1; i <= 6; ++i) {
          auto name = "joint" + std::to_string(i);
          size_t j = std::find(data->name.begin(), data->name.end(), name) - data->name.begin();
          if (std::count(data->name.begin(), data->name.end(), name) != 1 ||
              j >= data->name.size() || j >= data->velocity.size() || j >= data->position.size() ||
              !std::isfinite(data->position[j]) || !std::isfinite(data->velocity[j]) ||
              std::abs(data->velocity[j]) > .02) stable = false;
        }
        stationary_.observe(stable, source_ns(data->header.stamp),
                            now().nanoseconds(), Clock::now());
      });
    timer_ = create_wall_timer(50ms, [this] { tick(); });
    publish();
  }

  ~Runtime() override {
    if (instance_ >= 0) close(instance_);
  }

 private:
  Msg message(const State &s) {
    Msg m;
    m.stamp = now();
    m.revision = s.revision;
    m.command_id = s.id;
    m.kind = s.kind;
    m.plan = s.plan;
    m.phase = s.phase;
    m.stage = s.stage;
    m.message = s.message;
    m.busy = s.busy();
    m.terminal = s.terminal();
    m.supervised = s.supervised;
    return m;
  }
  void publish() {
    const auto m = message(scheduler_->state());
    status_->publish(m);
    RCLCPP_INFO(get_logger(), "task=%s kind=%s phase=%s stage=%s %s", m.command_id.c_str(),
                m.kind.c_str(), m.phase.c_str(), m.stage.c_str(), m.message.c_str());
    if (!goal_ || goal_->get_goal()->command_id != m.command_id) return;
    if (!m.terminal) {
      auto f = std::make_shared<Task::Feedback>();
      f->state = m;
      goal_->publish_feedback(f);
      return;
    }
    auto result = std::make_shared<Task::Result>();
    result->state = m;
    if (goal_->is_canceling() && m.phase == "canceled") goal_->canceled(result);
    else if (m.phase == "succeeded") goal_->succeed(result);
    else goal_->abort(result);
    goal_.reset();
  }

  void check(const Request &req) {
    Scheduler::validate(req, profile_);
    if (scheduler_->state().busy() || (backend_ && backend_->busy()) ||
        (authority_ && authority_->unresolved())) throw std::runtime_error("已有任务或停止结果待核验");
    if (scheduler_->lookup(req.id)) throw std::runtime_error("操作编号已存在，请查询原任务");
    if (!req.session.empty() && req.kind != "inspect" && !remote_motion_)
      throw std::runtime_error("未启用远程运动授权");
    if (req.kind == "calibrate") Worker::validate(plans_ / req.plan);
    if (req.kind == "group") {
      const auto path = plans_ / (req.plan + ".json");
      if (!fs::is_regular_file(path) || fs::is_symlink(path) || fs::file_size(path) > 262144)
        throw std::invalid_argument("动作组未安装或超过 256 KiB");
    }
  }

  void start(const Request &req, const std::shared_ptr<Handle> &goal = {}) {
    check(req);
    std::string plan;
    if (req.kind == "group") {
      std::ifstream in(plans_ / (req.plan + ".json"));
      plan.assign(std::istreambuf_iterator<char>(in), {});
      if (plan.empty() || plan.size() > 262144) throw std::runtime_error("无法读取动作组");
    }
    scheduler_->start(req, profile_, Clock::now());
    goal_ = goal;
    owner_ = scheduler_->state().revision;
    started_ = last_ping_ = Clock::now();
    publish();
    if (req.kind == "inspect") {
      frames_ = 0;
      inspect_generation_ = last_seq_ = 0;
      after_ = now().nanoseconds();
      update(req.id, {"running","waiting_frames","等待连续 3 组新鲜感知结果"});
      return;
    }
    // The journal commits first. If a checkpoint cannot be written, no goal leaves this process.
    try { authority_->mark(req.id); }
    catch (const std::exception &e) {
      scheduler_->update(req.id, "failed", "not_sent", e.what(), true);
      publish();
      return;
    }
    if (req.kind == "calibrate") {
      try {
        worker_ = std::make_unique<Worker>();
        worker_->start(ament_index_cpp::get_package_prefix("rebotarm_calibration"),
                       plans_ / req.plan, dir_ / "runs" / req.id);
      } catch (const std::exception &e) {
        worker_.reset();
        update(req.id, {"failed","not_sent",e.what(),true});
        return;
      }
      worker_done_ = worker_dispatch_failed_ = false;
      try {
        update(req.id, {"running","sampling","本机标定，等待独立复验"});
      } catch (const std::exception &e) {
        // The child may already have reached its owner. Keep the journal,
        // pending marker and worker until exit plus independent stop evidence.
        worker_dispatch_failed_ = true;
        worker_->cancel();
        RCLCPP_ERROR(get_logger(), "标定已启动但记录失败，等待停稳核验: %s", e.what());
      }
      return;
    }
    auto notify = [this,id=req.id](Update change) {
      std::lock_guard<std::mutex> guard(mutex_);
      queue_.emplace_back(id, std::move(change));
    };
    try {
      if (req.kind == "group")
        backend_->start_group(owner_, req.id, plan, req.confirmation, notify);
      else backend_->start_pick(owner_, req.id, req.generation, req.sequence, req.object,
                                 req.confirmation, notify);
    } catch (const std::exception &e) {
      // Admission may have raced a failure after dispatch, so never synthesize success.
      stop(e.what());
    }
  }

  void update(const std::string &id, const Update &change) {
    if (!scheduler_->update(id, change.phase, change.stage, change.message, change.terminal)) return;
    if (change.terminal && authority_ && scheduler_->state().kind != "inspect") authority_->clear(id);
    publish();
  }
  void stop(const std::string &reason) {
    const auto s = scheduler_->state();
    if (!scheduler_->stop(s.id, reason)) return;
    publish();
    if (s.kind == "calibrate" && worker_) worker_->cancel();
    if ((s.kind == "group" || s.kind == "pick") && backend_) backend_->cancel(owner_, s.id);
  }
  void manage(const Service::Request &req, Service::Response &out) {
    const auto &op = req.operation;
    const auto &id = req.command_id;
    if (op == "observe") {
      const auto s = scheduler_->lookup(id);
      if (!s) throw std::runtime_error("无对应任务记录");
      out.state = message(*s);
      out.success = true;
      return;
    }
    const auto age = now().nanoseconds() - rclcpp::Time(req.sent_at).nanoseconds();
    if (op != "cancel" && (age < -50000000 || age >= 1000000000))
      throw std::runtime_error("监督请求已过期");
    if (op == "resolve") {
      const auto t = Clock::now();
      const auto ros_now = now().nanoseconds();
      if (!authority_ || (authority_->unresolved() && !authority_->matches(id)) ||
          req.confirmation != "STOP_VERIFIED" || !req.session_id.empty() ||
          !disabled_.ready(t, ros_now) || !stationary_.ready(t, ros_now) || (backend_ && backend_->busy()) ||
          count_publishers("/arm_trajectory_controller/controller_state") != 0 ||
          count_publishers("/gripper_trajectory_controller/controller_state") != 0 ||
          !scheduler_->resolve(id, true))
        throw std::runtime_error("请先核实原执行器已退出、关节停稳和全轴关闭输出");
      if (authority_->unresolved()) authority_->clear(id);
      publish();
    } else {
      if (req.session_id.empty() || !identifier(req.session_id))
        throw std::runtime_error("缺少监督会话");
      if (op == "submit") start(request(req, req.session_id));
      else if ((op == "heartbeat" || op == "cancel") && !id.empty() &&
               scheduler_->lookup(id).value_or(State{}).terminal()) {
        // A completion can race the next heartbeat. Return the same immutable
        // receipt without adopting the task or touching any newer lease.
        out.success = true;
        out.state = message(*scheduler_->lookup(id));
        return;
      }
      else if (!scheduler_->owns(id, req.session_id)) throw std::runtime_error("非任务所属会话");
      else if (op == "cancel") stop("远程取消或连接断开");
      else if (op == "heartbeat") {
        if (!scheduler_->heartbeat(id, req.session_id, Clock::now()))
          throw std::runtime_error("监督租约已过期或正在取消");
      } else if (scheduler_->state().kind == "group" && backend_ && !scheduler_->expired(Clock::now()) &&
                 scheduler_->state().phase != "stopping" && req.confirmation == "ARMED") {
        if (op == "pause" && scheduler_->state().phase == "running") backend_->pause(owner_, id);
        else if (op == "resume" && scheduler_->state().phase == "paused") backend_->resume(owner_, id);
        else throw std::runtime_error("当前阶段不允许该操作");
      } else throw std::runtime_error("不支持的任务操作");
    }
    out.success = true;
    out.state = message(scheduler_->state());
  }

  void inspect(const Objects &data) {
    auto s = scheduler_->state();
    if (s.kind != "inspect" || s.phase != "running") return;
    const auto stamp = source_ns(data.header.stamp);
    const auto age = now().nanoseconds() - stamp;
    if (data.header.frame_id != "base_link" || !data.generation || !data.sequence ||
        (data.status != "ok" && data.status != "empty" && data.status != "no_table") ||
        stamp <= after_ || age >= 500000000 || age < -50000000) {
      frames_ = 0;
      return;
    }
    if (data.generation != inspect_generation_) { frames_ = 0; last_seq_ = 0; }
    if (data.sequence <= last_seq_) return;
    inspect_generation_ = data.generation;
    last_seq_ = data.sequence;
    after_ = stamp;
    if (++frames_ >= 3) update(s.id, {"succeeded","observed",
      "感知帧已核验，最新候选数 " + std::to_string(data.boxes.size()),true});
  }

  void sample(const Motor &m) {
    auto t = Clock::now();
    if (boot_ != m.boot_id || epoch_ != m.control_epoch || motor_owner_ != m.owner_source_id ||
        lease_ != m.lease_id) {
      disabled_.reset();
      hold_.reset();
      stationary_.reset();
      boot_ = m.boot_id;
      epoch_ = m.control_epoch;
      motor_owner_ = m.owner_source_id;
      lease_ = m.lease_id;
    }
    const int64_t stamp = source_ns(m.header.stamp);
    const bool healthy = m.protocol_version >= 4 && m.boot_id && !m.fault_code && !m.switching;
    disabled_.observe(healthy && m.mode == 3 && m.disabled_verified && !m.enabled_joint_mask &&
      !m.lease_id && !m.owner_source_id, stamp, now().nanoseconds(), t);
    const auto pos_vel = std::all_of(m.control_modes.begin(), m.control_modes.begin()+6,
                                      [](auto mode) { return mode == 2; });
    hold_.observe(healthy && m.mode == 0 && m.lease_id && m.owner_source_id && pos_vel &&
      (m.verified_joint_mask & 63u) == 63u && m.selected_joint_mask == 63 &&
      m.enabled_joint_mask == 63, stamp, now().nanoseconds(), t);
  }

  void calibration(const State &s, Time t) {
    if (!worker_ || !worker_->exited()) return;
    const auto ros_now = now().nanoseconds();
    if (!worker_done_) {
      worker_done_ = true;
      hold_.reset(ros_now);
      disabled_.reset(ros_now);
      stationary_.reset(ros_now);
      update(s.id, {s.phase == "stopping" ? "stopping" : "running",
                    "verifying_stop","采集进程退出，等待新鲜停稳与 HOLD 或关闭回执"});
      return;
    }
    if (!(hold_.ready(t, ros_now) || disabled_.ready(t, ros_now)) || !stationary_.ready(t, ros_now)) return;
    bool validated = false;
    if (!worker_dispatch_failed_ && worker_->clean_exit()) {
      std::ifstream file(dir_ / "runs" / s.id / "result.json");
      if (file) {
        auto data = nlohmann::json::parse(file, nullptr, false);
        validated = data.is_object() && data.contains("validated") && data["validated"] == true;
      }
    }
    worker_.reset();
    const bool canceled = s.phase == "stopping";
    update(s.id, {canceled ? "canceled" : validated ? "succeeded" : "failed",
      "stationary", canceled ? "标定已取消，停稳已核实" :
      worker_dispatch_failed_ ? "标定启动后记录失败，采集进程已退出且停稳已核实" :
      validated ? "手眼标定通过独立复验" : "标定失败或复验未通过，未更新生产外参", true});
  }

  void tick() {
    std::deque<std::pair<std::string, Update>> pending;
    { std::lock_guard<std::mutex> guard(mutex_); pending.swap(queue_); }
    for (const auto &event : pending) update(event.first, event.second);
    const auto t = Clock::now();
    const auto s = scheduler_->state();
    if (!s.busy() || s.phase == "uncertain") return;
    if (scheduler_->expired(t)) stop("远程任务心跳已过期");
    if (s.kind == "inspect") {
      if (scheduler_->state().phase == "stopping")
        update(s.id, {"canceled","stopped","观测已取消",true});
      else if (t - started_ > 10s)
        update(s.id, {"failed","timeout","10 秒内未收到 3 组有效感知结果",true});
    } else if (s.kind == "calibrate") calibration(s,t);
    else if (backend_ && scheduler_->state().phase != "stopping" && t - last_ping_ >= 500ms) {
      last_ping_ = t;
      backend_->heartbeat(owner_, s.id);
    }
  }

  size_t domain_;
  fs::path dir_, plans_;
  int instance_;
  std::string profile_;
  bool remote_motion_{}, worker_done_{}, worker_dispatch_failed_{};
  uint64_t owner_{}, boot_{}, epoch_{}, inspect_generation_{}, last_seq_{}, motor_owner_{}, lease_{};
  unsigned frames_{};
  int64_t after_{};
  Time started_{}, last_ping_{};
  Proof hold_, disabled_, stationary_;
  std::unique_ptr<Authority> authority_;
  std::unique_ptr<Scheduler> scheduler_;
  std::unique_ptr<Worker> worker_;
  std::mutex mutex_;
  std::deque<std::pair<std::string, Update>> queue_;
  std::unique_ptr<rebotarm_motion::Backend> backend_;
  std::shared_ptr<Handle> goal_;
  rclcpp::Publisher<Msg>::SharedPtr status_;
  rclcpp::Service<Service>::SharedPtr manage_;
  rclcpp_action::Server<Task>::SharedPtr action_;
  rclcpp::Subscription<Objects>::SharedPtr objects_;
  rclcpp::Subscription<Motor>::SharedPtr motor_;
  rclcpp::Subscription<Joints>::SharedPtr joints_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace rebotarm_runtime

int main(int argc, char **argv) {
  umask(0077);
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<rebotarm_runtime::Runtime>());
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("rebotarm_runtime"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
