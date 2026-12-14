#pragma once
#include "rebotarm_motion/backend.hpp"
#include <boost/property_tree/json_parser.hpp>
#include <optional>
#include <set>
#include <stdexcept>

namespace rebotarm_motion::detail {
using Tree = boost::property_tree::ptree;

inline Tree parse(const std::string &json) {
  std::istringstream input(json);
  Tree tree;
  boost::property_tree::read_json(input, tree);
  return tree;
}

inline void authorize(uint64_t owner, const std::string &id, const std::string &confirmation, bool pick) {
  if (!owner || confirmation != "ARMED" || id.empty() || id.size() > (pick ? 60 : 64) ||
      id.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-") != std::string::npos)
    throw std::runtime_error("缺少工作区安全确认或任务身份无效");
}

inline Tree command(const char *op, const std::string &id) {
  Tree r;
  r.put("op", op);
  r.put("command_id", id);
  return r;
}

// Local plan files contain data only. The enclosing operation and authorization
// are always derived from this admission, never from the file.
inline Tree group_request(const std::string &json, const std::string &id) {
  if (json.size() > 256 * 1024) throw std::runtime_error("动作组请求超过 256 KiB");
  // Bound nesting before the recursive parser sees any untrusted plan.
  unsigned depth = 0;
  bool quoted = false, escaped = false;
  for (char c : json) {
    if (escaped) { escaped = false; continue; }
    if (quoted && c == '\\') escaped = true;
    else if (c == '"') quoted = !quoted;
    else if (!quoted && (c == '[' || c == '{')) {
      if (++depth > 8) throw std::runtime_error("动作组嵌套过深");
    } else if (!quoted && (c == ']' || c == '}') && depth) --depth;
  }
  auto r = parse(json);
  std::set<std::string> required{"group_id", "label", "preparation_duration_s", "steps"};
  for (const auto &item : r)
    if (!required.erase(item.first)) throw std::runtime_error("动作组配置包含未知或重复字段");
  if (!required.empty() || r.get_child("steps").empty())
    throw std::runtime_error("动作组缺少必要字段或步骤");
  r.put("op", "position_group_start");
  r.put("command_id", id);
  r.put("confirmation", "ARMED");
  // PositionMotion validates all steps against live controller / robot limits.
  return r;
}

inline std::optional<Update> evidence(const Tree &reply, bool pick, const std::string &id) {
  const auto op = reply.get<std::string>("op", "");
  if (reply.get<std::string>("command_id", "") != id) return std::nullopt;
  if (pick) {
    if (op != "visual_pick_state") return std::nullopt;
    const auto stage = reply.get<std::string>("pick_phase", "");
    const auto message = reply.get<std::string>("message", "");
    if (stage.empty() || stage == "idle") return std::nullopt;
    if (!reply.get<bool>("busy", true) &&
        (stage == "holding" || stage == "failed" || stage == "canceled"))
      return Update{stage == "holding" ? "succeeded" : stage, stage, message, true};
    const bool stopping = stage == "canceling" || stage == "stop_failed";
    return Update{stopping ? "stopping" : "running", stage, message};
  }
  if (op == "position_group_start_ack" && !reply.get<bool>("accepted", true))
    return Update{"failed", "rejected", reply.get<std::string>("message", "动作组未受理"), true};
  if (op != "position_task_status" || !reply.get<bool>("known", false)) return std::nullopt;
  const auto state = reply.get_child_optional("motion_state");
  const auto stage = reply.get<std::string>("motion_phase", "");
  if (!state || stage.empty() || state->get<std::string>("op", "") != "position_motion" ||
      state->get<std::string>("command_id", "") != id ||
      state->get<std::string>("motion_phase", "") != stage ||
      state->get<std::string>("group_id", "").empty()) return std::nullopt;
  const auto message = state->get<std::string>("message", "");
  if (stage == "failed" || stage == "succeeded" || stage == "canceled") {
    if (reply.get<bool>("terminal", false)) return Update{stage, stage, message, true};
    return std::nullopt;
  }
  const bool stopping = stage == "canceling" || stage == "stopping" || stage == "stop_failed";
  return Update{stopping ? "stopping" : (stage == "paused" ? "paused" : "running"), stage, message};
}
}  // namespace rebotarm_motion::detail
