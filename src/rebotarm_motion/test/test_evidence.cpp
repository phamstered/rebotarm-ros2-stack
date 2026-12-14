#include "evidence.hpp"
#include <iostream>

using namespace rebotarm_motion::detail;

namespace {
void check(bool ok) {
  if (!ok) throw std::runtime_error("unexpected motion evidence");
}
template<class F> void rejects(F f) {
  try { f(); } catch (const std::exception &) { return; }
  throw std::runtime_error("accepted invalid request");
}
}

int main() {
  authorize(9, "cmd-1", "ARMED", false);
  rejects([] { authorize(0, "cmd-1", "ARMED", false); });
  rejects([] { authorize(9, "cmd-1", "", true); });
  rejects([] { authorize(9, "cmd-1/2", "ARMED", true); });
  rejects([] { authorize(9, std::string(61, 'a'), "ARMED", true); });

  const std::string plan = R"({"label":"[] \" {","group_id":"a","preparation_duration_s":1,"steps":[{}]})";
  check(group_request(plan, "id").get<std::string>("op") == "position_group_start");
  for (const auto field : {"op","command_id","confirmation","label"})
    rejects([&] { group_request(std::string("{\"") + field + "\":true," + plan.substr(1), "id"); });
  rejects([] { group_request(std::string(256 * 1024 + 1, 'x'), "id"); });
  rejects([] { group_request(std::string(5000, '['), "id"); });

  auto s = parse(R"({"op":"position_task_status","command_id":"id","known":true,"terminal":true,"motion_phase":"succeeded","motion_state":{"op":"position_motion","group_id":"g","command_id":"id","motion_phase":"succeeded"}})");
  check(evidence(s, false, "id")->terminal);
  check(!evidence(s, false, "stale"));
  s.put("motion_state.command_id", "other");
  check(!evidence(s, false, "id"));
  s.put("motion_state.command_id", "id");
  s.put("terminal", false);
  check(!evidence(s, false, "id"));
  s.put("motion_state.motion_phase", "stop_failed");
  check(!evidence(s, false, "id"));
  s.put("motion_phase", "stop_failed");
  check(evidence(s, false, "id")->phase == "stopping" && !evidence(s, false, "id")->terminal);
  s.put("known", false);
  check(!evidence(s, false, "id"));

  auto p = parse(R"({"op":"visual_pick_state","command_id":"abc","pick_phase":"holding","busy":true})");
  check(!evidence(p, true, "abc")->terminal);
  p.put("busy", false);
  check(evidence(p, true, "abc")->terminal && evidence(p, true, "abc")->phase == "succeeded");
  check(!evidence(p, true, "xyz"));
  for (auto phase : {"stop_failed", "canceling", "idle", "unknown"}) {
    p.put("pick_phase", phase);
    auto event = evidence(p, true, "abc");
    check(!event || !event->terminal);
  }
  std::cout << "Motion evidence checks passed\n";
}
