#include "rebotarm_gateway/client.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rebotarm_interfaces/srv/manage_task.hpp>
#include <nlohmann/json.hpp>
#include <charconv>
#include <map>
#include <mutex>
#include <random>
#include <set>

namespace rebotarm_gateway {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Manage = rebotarm_interfaces::srv::ManageTask;
using Json = nlohmann::json;
namespace {
std::string error(const std::string &id, const std::string &reason) {
  return Json{{"op","error"},{"request_id",id},{"message",reason}}.dump();
}
uint64_t id64(const Json &value) {
  const auto &text = value.get_ref<const std::string &>();
  uint64_t id = 0;
  const auto end = text.data()+text.size();
  const auto r = std::from_chars(text.data(), end, id);
  if (r.ec != std::errc{} || r.ptr != end || !id)
    throw std::invalid_argument("Invalid 64-bit observation key");
  return id;
}
struct Input {
  std::string request_id;
  Manage::Request::SharedPtr req = std::make_shared<Manage::Request>();
};
Input parse(const std::string &payload) {
  if (payload.size() > 2048) throw std::invalid_argument("Runtime 请求过大");
  std::set<std::string> keys;
  const auto data = Json::parse(payload, [&](int depth, Json::parse_event_t event, Json &part) {
    if (depth > 1 || event == Json::parse_event_t::array_start ||
        (event == Json::parse_event_t::object_start && depth != 0) ||
        (event == Json::parse_event_t::key && !keys.insert(part.get<std::string>()).second))
      throw std::invalid_argument("Runtime 字段嵌套或重复");
    return true;
  });
  Input in;
  if (data.at("op") != "runtime_task") throw std::invalid_argument("未知 Runtime 操作");
  in.request_id = data.at("request_id").get<std::string>();
  if (in.request_id.empty() || in.request_id.size() > 128) throw std::invalid_argument("请求编号无效");
  auto &r = *in.req;
  const auto op = data.at("operation").get<std::string>();
  std::set<std::string> allowed{"op","request_id","operation","command_id"};
  if (op == "submit") {
    allowed.insert("kind");
    r.kind = data.at("kind").get<std::string>();
    if (r.kind == "group") {
      allowed.insert("plan");
      r.plan = data.at("plan").get<std::string>();
    } else if (r.kind == "pick") {
      allowed.insert({"generation","sequence","object_id"});
      r.generation = id64(data.at("generation"));
      r.sequence = id64(data.at("sequence"));
      r.object_id = id64(data.at("object_id"));
    } else if (r.kind != "inspect") throw std::invalid_argument("未知或仅限本机的任务类型");
  } else if (op != "observe" && op != "heartbeat" && op != "cancel" && op != "pause" && op != "resume")
    throw std::invalid_argument("未知或仅限本机的操作");
  r.operation = op;
  if ((op == "submit" && r.kind != "inspect") || op == "pause" || op == "resume") {
    allowed.insert("confirmation");
    if (data.at("confirmation") != "ARMED") throw std::invalid_argument("缺少现场确认");
    r.confirmation = "ARMED";
  }
  for (const auto &key : keys)
    if (!allowed.count(key)) throw std::invalid_argument("存在未知或受限字段");
  r.command_id = data.value("command_id", std::string{});
  if ((op != "observe" && r.command_id.empty()) || (r.kind == "group" && r.plan.empty()) ||
      r.command_id.size() > 60 || r.plan.size() > 64 ||
      r.command_id.find_first_not_of("0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ-") != std::string::npos ||
      r.plan.find_first_not_of("0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ-") != std::string::npos)
    throw std::invalid_argument("无效的任务编号或配置名");
  return in;
}
}  // namespace

struct Client::Impl : std::enable_shared_from_this<Client::Impl> {
  struct Pending {
    Input in;
    Reply send;
    uint64_t connection;
    Clock::time_point at;
  };
  std::mutex mutex;
  std::map<int64_t, Pending> pending;
  std::map<uint64_t, std::string> active;
  rclcpp::Client<Manage>::SharedPtr client;
  rclcpp::Clock::SharedPtr clock;
  rclcpp::TimerBase::SharedPtr timer;
  std::string prefix;
  explicit Impl(rclcpp::Node &node)
  : client(node.create_client<Manage>("/rebotarm/runtime/manage")), clock(node.get_clock()) {
    std::random_device rd;
    for (int i = 0; i < 4; ++i) prefix += std::to_string(rd());
    prefix += "-";
  }
  void finish(int64_t key, const Manage::Response::SharedPtr &result) {
    std::unique_lock<std::mutex> lock(mutex);
    const auto it = pending.find(key);
    if (it == pending.end()) return;
    auto p = std::move(it->second);
    pending.erase(it);
    const auto &s = result->state;
    if (s.terminal || (!result->success && p.in.req->operation == "submit")) {
      auto owner = active.find(p.connection);
      const auto &finished = result->success ? s.command_id : p.in.req->command_id;
      if (owner != active.end() && owner->second == finished) active.erase(owner);
    }
    lock.unlock();
    if (!p.send) return;
    if (!result->success) {
      if (p.in.req->operation == "submit" && s.command_id != p.in.req->command_id)
        return p.send(Json{{"op","runtime_rejected"},{"request_id",p.in.request_id},
          {"command_id",p.in.req->command_id},{"message",result->message}}.dump());
      return p.send(error(p.in.request_id, result->message));
    }
    p.send(Json{{"op","runtime_state"},{"request_id",p.in.request_id},{"runtime",{
        {"command_id",s.command_id},{"revision",std::to_string(s.revision)},
        {"kind",s.kind},{"plan",s.plan},{"phase",s.phase},{"stage",s.stage},
        {"message",s.message},{"busy",s.busy},{"terminal",s.terminal},
        {"supervised",s.supervised}}}}.dump(-1,' ',false,Json::error_handler_t::replace));
  }
  void call(uint64_t connection, Input in, Reply send) {
    auto &req = *in.req;
    req.session_id = prefix + std::to_string(connection);
    req.sent_at = clock->now();
    auto weak = weak_from_this();
    auto key = std::make_shared<int64_t>(0);
    std::unique_lock<std::mutex> lock(mutex);
    if (req.operation == "submit" && active.count(connection))
      throw std::runtime_error("上一任务仍在执行或待核验，请先按编号查询");
    // Limit observations first. Keep capacity for cancellation on disconnect.
    const bool ready = client->service_is_ready();
    if (!ready || pending.size() >= (req.operation == "cancel" ? 68u : 64u)) {
      // Only a known pre-dispatch refusal releases the UI. A missing reply
      // after async_send_request must remain unresolved, even on disconnect.
      const char *reason = ready ? "Runtime 请求队列已满" : "Robot Runtime 服务未就绪";
      if (req.operation != "submit" || !send) throw std::runtime_error(reason);
      lock.unlock();
      return send(Json{{"op","runtime_rejected"},{"request_id",in.request_id},
        {"command_id",req.command_id},{"message",reason}}.dump());
    }
    auto future = client->async_send_request(in.req,
      [weak,key](rclcpp::Client<Manage>::SharedFuture result) {
        if (auto self = weak.lock()) {
          int64_t id;
          { std::lock_guard<std::mutex> guard(self->mutex); id = *key; }
          self->finish(id, result.get());
        }
      });
    *key = future.request_id;
    if (req.operation == "submit") active[connection] = req.command_id;
    pending.emplace(*key, Pending{std::move(in),std::move(send),connection,Clock::now()});
  }
  void disconnect(uint64_t connection) {
    Input in;
    {
      std::lock_guard<std::mutex> guard(mutex);
      auto it = active.find(connection);
      if (it == active.end()) return;
      in.req->command_id = it->second;
      active.erase(it);
    }
    in.req->operation = "cancel";
    try { call(connection, std::move(in), {}); }
    catch (...) { /* The independent Runtime lease still expires. */ }
  }
  void expire() {
    std::vector<std::pair<int64_t, Pending>> expired;
    {
      std::lock_guard<std::mutex> lock(mutex);
      for (auto it = pending.begin(); it != pending.end();) {
        if (Clock::now() - it->second.at < 2s) { ++it; continue; }
        expired.emplace_back(it->first, std::move(it->second));
        it = pending.erase(it);
      }
    }
    for (auto &[key,p] : expired) {
      client->remove_pending_request(key);
      if (p.send) p.send(error(p.in.request_id, "Runtime 响应超时，按任务编号核验，禁止重发"));
    }
  }
};
Client::Client(rclcpp::Node &node) : impl_(std::make_shared<Impl>(node)) {
  std::weak_ptr<Impl> weak(impl_);
  impl_->timer = node.create_wall_timer(100ms, [weak] {
    if (auto self = weak.lock()) self->expire();
  });
}
Client::~Client() = default;
void Client::request(uint64_t connection, const std::string &payload, Reply send) {
  impl_->call(connection, parse(payload), std::move(send));
}
void Client::disconnected(uint64_t connection) { impl_->disconnect(connection); }
}  // namespace rebotarm_gateway
