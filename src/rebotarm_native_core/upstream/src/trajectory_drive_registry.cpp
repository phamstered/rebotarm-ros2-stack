#include "easy_debug_bridge/trajectory_drive_registry.hpp"
#include "easy_debug_bridge/controller_registry.hpp"
#include "easy_debug_bridge/motor_control.hpp"
#include <boost/property_tree/json_parser.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <mutex>

namespace easy_debug_bridge {
namespace {
TrajectoryDriveRuntime parse_runtime(const std::string &json) {
  if (json.size() > 2048) throw std::runtime_error("驱动状态响应过大");
  boost::property_tree::ptree tree;
  std::istringstream input(json); boost::property_tree::read_json(input, tree);
  if (tree.get<int>("schema_version") != 1) throw std::runtime_error("未知驱动状态版本");
  std::set<std::string> keys;
  for (const auto &item : tree)
    if (!item.second.empty() || !keys.insert(item.first).second) throw std::runtime_error("驱动状态字段无效");
  const auto integer = [&](const char *key, uint64_t max) {
    const auto text = tree.get<std::string>(key);
    if (text.empty() || text.size() > 20 || text.find_first_not_of("0123456789") != std::string::npos)
      throw std::runtime_error("驱动状态整数无效");
    const auto value = std::stoull(text);
    if (value > max) throw std::runtime_error("驱动状态整数溢出");
    return value;
  };
  const auto boolean = [&](const char *key) {
    const auto text = tree.get<std::string>(key);
    if (text != "true" && text != "false") throw std::runtime_error("驱动状态布尔值无效");
    return text == "true";
  };
  TrajectoryDriveRuntime r;
  const auto mode = tree.get<std::string>("drive_mode");
  if (mode != "MIT" && mode != "POS_VEL") throw std::runtime_error("未知轨迹驱动模式");
  r.mode = mode == "MIT" ? motor_v2::mit : motor_v2::pos_vel;
  r.managed = boolean("managed"); r.active = boolean("active"); r.ready = boolean("ready");
  r.inhibited = boolean("motion_inhibited"); r.switch_hold = boolean("hold_for_switch");
  r.mask = integer("joint_mask", 127); r.epoch = integer("control_epoch", UINT32_MAX);
  r.lease = integer("lease_id", UINT32_MAX); r.boot = integer("boot_id", UINT64_MAX);
  r.source = integer("source_id", UINT64_MAX); r.speed = tree.get<double>("motor_speed_limit");
  return r;
}
}

struct TrajectoryDriveRegistry::Impl {
  using Service = std_srvs::srv::Trigger;
  using Clock = motor_v2::Clock;
  std::shared_ptr<ControllerRegistry> controllers;
  MotorControl &motor;
  mutable std::mutex mutex;
  TrajectoryDriveCore core;
  bool pending{};
  uint64_t generation{};
  int64_t request_id{};
  Clock::time_point sent{};
  rclcpp::CallbackGroup::SharedPtr group;
  rclcpp::Client<Service>::SharedPtr client;
  rclcpp::Client<Service>::SharedPtr hold_client;
  bool hold_requested{}, hold_pending{};
  std::string hold_identity;
  int64_t hold_request_id{};
  Clock::time_point hold_sent{}, hold_started{};
  rclcpp::TimerBase::SharedPtr timer;
  Impl(rclcpp::Node &node, std::shared_ptr<ControllerRegistry> c, MotorControl &m)
      : controllers(std::move(c)), motor(m) {
    group = node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    client = node.create_client<Service>("/microros_stm32h723_hardware/trajectory_drive_status", rmw_qos_profile_services_default, group);
    hold_client = node.create_client<Service>("/microros_stm32h723_hardware/hold", rmw_qos_profile_services_default, group);
    timer = node.create_wall_timer(std::chrono::milliseconds(200), [this] { tick(); }, group);
  }
  void tick() {
    std::lock_guard<std::mutex> lock(mutex);
    const auto now = Clock::now();
    Snapshot current; current.drive = core;
    if (hold_requested && (!core.fresh(now) || current.identity() != hold_identity)) hold_requested = false;
    if (hold_pending && now - hold_sent >= std::chrono::milliseconds(500)) {
      hold_client->remove_pending_request(hold_request_id); hold_pending = false;
    }
    if (hold_requested && !hold_pending && hold_client->service_is_ready()) {
      try {
        hold_request_id = hold_client->async_send_request(std::make_shared<Service::Request>()).request_id;
        hold_pending = true; hold_sent = now; hold_requested = false;
      } catch (...) { /* Keep the request pending; never substitute DISABLE. */ }
    }
    if (pending) {
      if (now - sent < std::chrono::milliseconds(500) && client->service_is_ready()) return;
      client->remove_pending_request(request_id); pending = false; ++generation; core.invalidate();
    }
    if (!client->service_is_ready()) { if (core.discovered) core.invalidate(); return; }
    // Discovery is sticky even if the very first response is lost or invalid.
    core.discovered = true; sent = now; pending = true;
    const auto request_generation = ++generation;
    try {
      request_id = client->async_send_request(std::make_shared<Service::Request>(),
          [this, request_generation](rclcpp::Client<Service>::SharedFuture future) {
        std::lock_guard<std::mutex> callback_lock(mutex);
        if (!pending || generation != request_generation) return;
        pending = false;
        try {
          const auto response = future.get();
          if (!response->success || Clock::now() - sent >= std::chrono::milliseconds(500))
            throw std::runtime_error("驱动状态查询失败或超时");
          // The request start bounds observation age; delayed replies cannot
          // make an old plugin identity fresh for another 500 ms.
          core.observe(parse_runtime(response->message), sent);
        } catch (...) { core.invalidate(); }
      }).request_id;
    } catch (...) { pending = false; core.invalidate(); }
  }
};
TrajectoryDriveRegistry::TrajectoryDriveRegistry(rclcpp::Node &node, std::shared_ptr<ControllerRegistry> c, MotorControl &m)
    : impl_(std::make_unique<Impl>(node, std::move(c), m)) {}
TrajectoryDriveRegistry::~TrajectoryDriveRegistry() = default;
void TrajectoryDriveRegistry::request_hold(const std::string &expected_identity) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  Snapshot current; current.drive = impl_->core;
  if (!impl_->core.have || !impl_->core.runtime.managed || current.identity() != expected_identity) return;
  if (impl_->hold_identity != expected_identity || impl_->hold_started == Impl::Clock::time_point{})
    impl_->hold_started = Impl::Clock::now();
  impl_->hold_identity = expected_identity; impl_->hold_requested = true;
}
TrajectoryDriveRegistry::Snapshot TrajectoryDriveRegistry::snapshot() const {
  Snapshot value;
  { std::lock_guard<std::mutex> lock(impl_->mutex); value.drive = impl_->core;
    if (value.identity() == impl_->hold_identity) value.hold_started = impl_->hold_started;
  }
  value.firmware = impl_->motor.snapshot();
  const auto controllers = impl_->controllers->snapshot();
  value.controllers_fresh = controllers.fresh;
  for (const auto &row : controllers.controllers) if (row.state == "active")
    for (const auto &claim : row.claimed_interfaces)
      if (claim.size() >= 7 && claim.compare(claim.size() - 7, 7, "/effort") == 0) value.effort_active = true;
  value.at = motor_v2::Clock::now();
  return value;
}
std::string TrajectoryDriveRegistry::Snapshot::identity() const {
  if (!drive.discovered) return "legacy";
  if (!drive.have) return "unavailable";
  const auto &r = drive.runtime;
  std::ostringstream out;
  out << std::setprecision(17) << r.managed << ':' << unsigned(r.mode) << ':' << r.mask << ':'
      << r.boot << ':' << r.epoch << ':' << r.source << ':' << r.lease << ':' << r.speed;
  return out.str();
}
std::string TrajectoryDriveRegistry::Snapshot::json() const {
  const auto &r = drive.runtime;
  const auto reason = error(drive.have ? r.mask : 127);
  std::ostringstream out;
  out << std::boolalpha << std::setprecision(17)
      << "{\"discovered\":" << drive.discovered << ",\"fresh\":" << drive.fresh(at)
      << ",\"managed\":" << (drive.have && r.managed) << ",\"ready\":" << reason.empty()
      << ",\"message\":" << position_json_quote(reason)
      << ",\"drive_mode\":" << position_json_quote(drive.have ? (r.mode == motor_v2::mit ? "MIT" : "POS_VEL") : "unknown")
      << ",\"active\":" << (drive.have && r.active) << ",\"motion_inhibited\":" << (drive.have && r.inhibited)
      << ",\"hold_for_switch\":" << (drive.have && r.switch_hold);
  if (drive.have) out << ",\"joint_mask\":" << r.mask << ",\"motor_speed_limit\":" << r.speed
      << ",\"boot_id\":\"" << r.boot << "\",\"control_epoch\":" << r.epoch
      << ",\"source_id\":\"" << r.source << "\",\"lease_id\":" << r.lease
      << ",\"age_ms\":" << std::max(0., std::chrono::duration<double, std::milli>(at - drive.received).count());
  out << '}'; return out.str();
}
}
