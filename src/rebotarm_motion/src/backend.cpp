#include "rebotarm_motion/backend.hpp"
#include "evidence.hpp"
#include "observations.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <easy_debug_bridge/controller_registry.hpp>
#include <easy_debug_bridge/motor_control.hpp>
#include <easy_debug_bridge/position_motion.hpp>
#include <easy_debug_bridge/trajectory_drive_registry.hpp>
#include <rebotarm_interfaces/srv/select_target.hpp>

namespace rebotarm_motion {
namespace {
using namespace std::chrono_literals;
using detail::Tree;
using detail::Clock;
using Select = rebotarm_interfaces::srv::SelectTarget;
namespace core = easy_debug_bridge;

struct Job {
  uint64_t owner{};
  std::string id;
  Notify notify;
  bool pick{}, executing{}, stopping{};
  Clock::time_point last_heartbeat{Clock::now()}, next_query{};
  std::optional<int64_t> selection_request;
  std::string target;
  uint64_t object{};
  Clock::time_point deadline{};
  std::optional<Update> pending;
  Update last;
};

// Raw commands and direct-trajectory publishing are deliberately unreachable.
// The shared drive registry needs MotorControl's verified firmware cache only.
uint32_t no_direct_output() {
  throw std::logic_error("Runtime 不支持原始电机命令");
}

void ignore(const std::string &) {}

void collect(const std::weak_ptr<Job> &weak, const std::string &json) {
  // Called on the executor from PositionMotion, or by synchronous Pick queries.
  // An asynchronous Pick worker has no access to this callback.
  const auto job = weak.lock();
  if (!job || (job->pending && job->pending->terminal)) return;
  try {
    auto result = detail::evidence(detail::parse(json), job->pick, job->id);
    if (result && result->stage == "rejected" && job->stopping)
      result = Update{"canceled", "withdrawn", "动作组在受理前已撤销", true};
    if (result) job->pending = std::move(result);
  } catch (const std::exception &) {
    // An unreadable result cannot be interpreted as successful termination.
  }
}
}  // namespace

struct Backend::Impl {
  rclcpp::Node &node;
  std::string config;
  detail::Observations observations;
  core::MotorControl motor;
  std::shared_ptr<core::ControllerRegistry> controllers;
  std::shared_ptr<core::TrajectoryDriveRegistry> drive;
  core::PositionMotion motion;
  rclcpp::Client<Select>::SharedPtr select;
  std::shared_ptr<Job> current;
  std::mutex dispatch;
  uint64_t permitted_pick{};
  core::VisualPick picker;
  rclcpp::TimerBase::SharedPtr timer;

  Impl(rclcpp::Node &n, const std::string &path)
      : node(n),
        config(path.empty() ? ament_index_cpp::get_package_share_directory("rebotarm_native_core") +
                                     "/config/visual_pick.json" : path),
        observations(n),
        motor(n, "/stm32/runtime_observation_only", no_direct_output, no_direct_output,
              [](uint32_t, bool) {}, [](uint32_t, bool) { return false; }),
        controllers(std::make_shared<core::ControllerRegistry>(n)),
        drive(std::make_shared<core::TrajectoryDriveRegistry>(n, controllers, motor)),
        motion(n, "/stm32/joint_states", "/stm32/status", controllers, drive, no_direct_output),
        select(n.create_client<Select>("/rebotarm/perception/select_target")),
        picker(config,
          [this](uint64_t owner, const Tree &request, auto send) {
            // Cancel and enqueue share a barrier. If cancel wins, never queue
            // the next segment. If enqueue wins, disconnected revokes it.
            std::lock_guard<std::mutex> lock(dispatch);
            if (request.get<std::string>("op") == "position_move" && owner != permitted_pick) {
              send(R"({"op":"position_move_ack","accepted":false,"message":"抓取已撤销"})");
              return;
            }
            motion.request(owner, request, std::move(send));
          },
          [this](uint64_t owner, const std::string &token, uint64_t object) {
            return observations.read(owner, token, object);
          },
          [this](const std::string &link) { return observations.tcp(link); },
          [this](uint64_t owner, const auto &id, const auto &phase, const auto &message) {
            motion.diagnostic(owner, id, phase, message);
          }) {
    timer = n.create_wall_timer(25ms, [this] { tick(); });
  }

  bool busy() const { return current || picker.busy() || motion.busy(); }

  std::shared_ptr<Job> begin(uint64_t owner, const std::string &id, bool pick,
                             const std::string &confirmation, Notify notify) {
    try {
      detail::authorize(owner, id, confirmation, pick);
      if (busy()) throw std::runtime_error("已有运动任务，等待终态");
    } catch (const std::exception &e) {
      notify({"failed", "rejected", e.what(), true});
      return {};
    }
    current = std::make_shared<Job>();
    current->id = id;
    current->owner = owner;
    current->pick = pick;
    current->notify = std::move(notify);
    return current;
  }

  bool matches(uint64_t owner, const std::string &id) const {
    return current && current->owner == owner && current->id == id;
  }

  void release_target(const std::string &target) {
    if (target.empty()) return;
    try {
      auto request = std::make_shared<Select::Request>();
      request->release_target_id = target;
      auto pending = select->async_send_request(request);
      // UUID-scoped cleanup is best effort and never authorizes new motion.
      select->remove_pending_request(pending.request_id);
    } catch (const std::exception &e) {
      RCLCPP_WARN(node.get_logger(), "释放感知目标失败: %s", e.what());
    }
  }

  void publish(const std::shared_ptr<Job> &job, Update update) {
    if (current != job) return;
    if (update.terminal) {
      if (motion.busy() || picker.busy()) {
        job->pending = std::move(update);
        return;
      }
      if (job->selection_request) select->remove_pending_request(*job->selection_request);
      if (job->pick) {
        std::lock_guard<std::mutex> lock(dispatch);
        permitted_pick = 0;
        picker.cancel(job->owner);
        observations.clear();
        release_target(job->target);
      }
      current.reset();
    } else {
      if (job->stopping && update.phase != "stopping") return;
      if (job->last.phase == update.phase && job->last.stage == update.stage &&
          job->last.message == update.message) return;
      job->last = update;
    }
    job->notify(std::move(update));
  }

  void cancel(const std::shared_ptr<Job> &job) {
    if (job->stopping) return;
    job->stopping = true;
    {
      std::lock_guard<std::mutex> lock(dispatch);
      permitted_pick = 0;
      picker.cancel(job->owner);
      motion.disconnected(job->owner);
    }
    publish(job, {"stopping", "canceling", "已撤销后续执行，等待终态"});
  }

  void select_target(const std::shared_ptr<Job> &job, uint64_t generation, uint64_t sequence,
                     uint64_t object) {
    if (!generation || !sequence || !object) throw std::runtime_error("视觉选择缺少帧身份");
    const auto profile = core::load_pick_config(config);
    if (!profile.calibrated || !profile.scene_verified)
      throw std::runtime_error("相机、TCP、桌面标定或场景核验未完成");
    if (!select->service_is_ready()) throw std::runtime_error("本机感知选择服务未就绪");
    job->object = object;
    job->deadline = Clock::now() + 2s;
    auto request = std::make_shared<Select::Request>();
    request->generation = generation;
    request->sequence = sequence;
    request->object_id = object;
    job->selection_request = select->async_send_request(request,
        [this, job, generation](rclcpp::Client<Select>::SharedFuture future) {
          job->selection_request.reset();
          try {
            const auto result = future.get();
            if (!result->success) throw std::runtime_error(result->message);
            const auto &target = result->target;
            job->target = target.target_id;
            if (current != job) {
              release_target(job->target);
              return;
            }
            if (job->stopping) return;
            if (target.target_id.empty() || target.target_id.size() > 128 ||
                target.generation != generation || target.object.id != job->object ||
                !target.sequence || target.mode == "uncertain" || target.mode == "released")
              throw std::runtime_error("感知返回目标与所选观测不符");
            observations.bind(job->owner, target);
          } catch (const std::exception &e) {
            if (current == job && !job->stopping)
              publish(job, {"failed", "selection", e.what(), true});
          }
        }).request_id;
    publish(job, {"running", "selection", "正在核验感知目标"});
  }

  void start_verified_pick(const std::shared_ptr<Job> &job) {
    if (job->target.empty()) return;
    auto view = observations.read(job->owner, job->target, job->object);
    if (!view.identity_valid || !view.metric_ready) return;
    Tree preview;
    preview.put("op", "visual_pick_preview");
    preview.put("object_id", job->object);
    preview.put("subscription_id", job->target);
    Tree candidate;
    // VisualPick preview is synchronous; the worker starts only on the
    // separately checked visual_pick_start request below.
    picker.request(job->owner, preview, [&](const std::string &s) { candidate = detail::parse(s); });
    if (!candidate.get<bool>("execution_ready") ||
        candidate.get<uint64_t>("object_id") != job->object ||
        candidate.get<std::string>("subscription_id") != job->target)
      throw std::runtime_error(candidate.get<std::string>("message", "抓取预览核验失败"));
    preview.put("op", "visual_pick_start");
    preview.put("target_id", job->target);
    preview.put("command_id", job->id);
    preview.put("preview_frame_seq", candidate.get<uint64_t>("frame_seq"));
    preview.put("confirmation", "ARMED");
    {
      std::lock_guard<std::mutex> lock(dispatch);
      permitted_pick = job->owner;
    }
    picker.request(job->owner, preview, ignore);
    job->executing = true;
  }

  void tick() {
    const auto job = current;
    if (!job) return;
    if (job->pending) {
      auto update = std::move(*job->pending);
      job->pending.reset();
      publish(job, std::move(update));
      if (job != current || job->pending) return;
    }
    const auto now = Clock::now();
    const auto ttl = job->pick ? 3s : 5s;
    if (now - job->last_heartbeat >= ttl) cancel(job);
    if (job->pick && !job->executing) {
      if (job->stopping) {
        if (!job->selection_request || now >= job->deadline)
          publish(job, {"canceled", "selection", "已取消，尚未请求运动", true});
        return;
      }
      try {
        if (now >= job->deadline) throw std::runtime_error("等待目标身份及几何确认超时");
        start_verified_pick(job);
      } catch (const std::exception &e) {
        publish(job, {"failed", "preview", e.what(), true});
      }
      return;
    }
    // Status queries are read-only and never renew a task. Missing replies,
    // generic idle, cancel acceptance and failed stop checks retain ownership.
    if (now < job->next_query) return;
    job->next_query = now + 200ms;
    auto handler = [weak = std::weak_ptr<Job>(job)](const std::string &s) { collect(weak, s); };
    if (job->pick)
      picker.request(job->owner, detail::command("visual_pick_observe", job->id), handler);
    else
      motion.request(job->owner, detail::command("position_task_status", job->id), handler);
  }

  void group_control(uint64_t owner, const std::string &id, const char *op) {
    if (!matches(owner, id) || current->stopping || current->pick) return;
    motion.request(owner, detail::command(op, id), [weak = std::weak_ptr<Job>(current)](const std::string &s) {
      if (const auto job = weak.lock()) {
        try {
          auto reply = detail::parse(s);
          if (!reply.get<bool>("accepted", false) && !(job->pending && job->pending->terminal))
            job->pending = Update{job->last.phase.empty() ? "running" : job->last.phase,
                                  "rejected", reply.get<std::string>("message", "暂停或继续未受理")};
        } catch (...) {}
      }
    });
  }
};

Backend::Backend(rclcpp::Node &node, const std::string &config)
    : impl_(std::make_unique<Impl>(node, config)) {}
Backend::~Backend() = default;

void Backend::start_group(uint64_t owner, const std::string &id, const std::string &plan,
                          const std::string &confirmation, Notify notify) {
  auto job = impl_->begin(owner, id, false, confirmation, std::move(notify));
  if (!job) return;
  try {
    auto request = detail::group_request(plan, id);
    impl_->motion.request(owner, request, [weak = std::weak_ptr<Job>(job)](const std::string &s) {
      collect(weak, s);
    });
    job->executing = true;
  } catch (const std::exception &e) {
    impl_->publish(job, {"failed", "rejected", e.what(), true});
  }
}

void Backend::start_pick(uint64_t owner, const std::string &id, uint64_t generation,
                         uint64_t sequence, uint64_t object, const std::string &confirmation,
                         Notify notify) {
  auto job = impl_->begin(owner, id, true, confirmation, std::move(notify));
  if (!job) return;
  try {
    impl_->select_target(job, generation, sequence, object);
  } catch (const std::exception &e) {
    impl_->publish(job, {"failed", "rejected", e.what(), true});
  }
}

bool Backend::busy() const { return impl_->busy(); }

void Backend::heartbeat(uint64_t owner, const std::string &id) {
  if (!impl_->matches(owner, id)) return;
  auto job = impl_->current;
  if (job->stopping) return;
  const auto now = Clock::now();
  if (now - job->last_heartbeat >= (job->pick ? 3s : 5s)) {
    impl_->cancel(job);
    return;
  }
  job->last_heartbeat = now;
  if (!job->executing) return;
  if (job->pick)
    impl_->picker.request(owner, detail::command("visual_pick_status", id), ignore);
  else
    impl_->motion.request(owner, detail::command("position_motion_heartbeat", id), ignore);
}

void Backend::cancel(uint64_t owner, const std::string &id) {
  if (impl_->matches(owner, id)) impl_->cancel(impl_->current);
}
void Backend::pause(uint64_t owner, const std::string &id) {
  impl_->group_control(owner, id, "position_group_pause");
}
void Backend::resume(uint64_t owner, const std::string &id) {
  impl_->group_control(owner, id, "position_group_resume");
}
}  // namespace rebotarm_motion
