// Process launched only from mock_robot.py in an isolated ROS domain.
#include <rclcpp/rclcpp.hpp>
#include "rebotarm_motion/backend.hpp"
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <thread>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using rebotarm_motion::Backend;
using rebotarm_motion::Update;

namespace {
void require(bool ok, const std::string &reason) {
  if (!ok) throw std::runtime_error(reason);
}
std::string plan(const std::string &last) {
  return R"({"group_id":"g","label":"demo","preparation_duration_s":2.0,"steps":[
  {"id":"a","label":"start","positions":[0.05,-0.2,-0.3,0,0,0],"motion_duration_s":0,"hold_duration_s":2.0},
  {"id":"b","label":"finish","positions":[)" + last + R"(,-0.2,-0.3,0,0,0],"motion_duration_s":2.0,"hold_duration_s":0}]})";
}

void run(const char *configuration) {
  auto node = std::make_shared<rclcpp::Node>("runtime_motion_test");
  rclcpp::executors::SingleThreadedExecutor exec;
  Backend motion(*node, configuration);
  exec.add_node(node);

  Update state;
  auto receive = [&](Update e) {
    std::cerr << e.phase << " " << e.stage << " " << e.message << std::endl;
    state = std::move(e);
  };
  uint64_t owner = 0;
  std::string id;
  auto next = [&] {
    require(!motion.busy(), "unexpected active task");
    id = "test-" + std::to_string(++owner);
    state = {};
  };
  auto spin = [&](std::chrono::milliseconds limit, auto predicate) {
    const auto until = Clock::now() + limit;
    auto renew = Clock::now();
    while (Clock::now() < until) {
      exec.spin_some();
      if (predicate()) return;
      require(!state.terminal, "unexpected terminal: " + state.message);
      if (Clock::now() >= renew) {
        motion.heartbeat(owner, id);
        renew = Clock::now() + 350ms;
      }
      std::this_thread::sleep_for(10ms);
    }
    require(predicate(), "missing update, last stage: " + state.stage);
  };
  auto delay = [&](auto d) {
    const auto end = Clock::now() + d;
    spin(d + 500ms, [&] { return Clock::now() >= end; });
  };
  auto terminal = [&](const std::string &phase) {
    spin(12s, [&] { return state.terminal; });
    require(state.phase == phase && !motion.busy(), "wrong terminal " + state.phase);
  };

  delay(4500ms);  // Discovery, model fetch and clock convergence.
  next();
  motion.start_group(owner, id, plan("0.10"), "", receive);
  terminal("failed");
  next();
  motion.start_group(owner, id, plan("4.5"), "ARMED", receive);
  terminal("failed");  // Invalid last step must prevent the first goal.
  next();
  motion.start_group(owner, id, plan("0.10"), "ARMED", receive);
  motion.cancel(owner, id);
  terminal("canceled");
  require(state.stage == "withdrawn", "queued cancellation raced the first goal");

  next();
  motion.start_pick(owner, id, 21, 7, 1, "ARMED", receive);
  terminal("failed");
  require(state.stage == "selection", "wrong generation accepted");
  next();
  motion.start_pick(owner, id, 22, 7, 1, "ARMED", receive);
  motion.cancel(owner, id);
  terminal("canceled");  // Pending selection may not restart after cancellation.
  next();
  delay(250ms);
  motion.start_pick(owner, id, 23, 7, 1, "ARMED", receive);
  terminal("failed");
  require(state.stage == "preview", "stale capture accepted");
  next();
  motion.start_pick(owner, id, 24, 7, 1, "ARMED", receive);
  terminal("failed");
  require(state.stage == "failed", "expected VisualPick missing gripper guard");
  next();
  motion.start_pick(owner, id, 25, 7, 1, "ARMED", receive);
  terminal("failed");
  require(state.stage == "preview" && state.message.find("身份") != std::string::npos,
          "uncertain selection was not latched");

  next();
  motion.start_group(owner, id, plan("0.10"), "ARMED", receive);
  spin(6s, [&] { return state.stage == "waiting"; });
  motion.pause(owner, id);
  spin(3s, [&] { return state.phase == "paused"; });
  motion.resume(owner + 1, id);
  motion.cancel(owner, "wrong");
  bool rejected{};
  motion.start_group(owner + 1, "other", plan("0.3"), "ARMED", [&](auto u) {
    rejected = u.terminal && u.phase == "failed";
  });
  require(rejected && motion.busy(), "concurrent task admitted");
  delay(650ms);
  require(state.phase == "paused", "ownership mismatch advanced group");
  motion.resume(owner, id);
  terminal("succeeded");

  next();
  motion.start_group(owner, id, plan("0.20"), "ARMED", receive);
  spin(7s, [&] { return state.stage == "waiting"; });
  spin(6s, [&] { return state.stage == "executing"; });
  motion.cancel(owner, id);
  spin(8s, [&] { return state.stage == "stop_failed"; });
  require(state.phase == "stopping" && motion.busy(), "unconfirmed stop released");
  terminal("canceled");
  exec.remove_node(node);
}
}  // namespace

int main(int argc, char **argv) {
  if (argc != 2 || !std::getenv("ROS_DOMAIN_ID") || std::string(std::getenv("ROS_DOMAIN_ID")) != "186" ||
      !std::getenv("ROS_LOCALHOST_ONLY") || std::string(std::getenv("ROS_LOCALHOST_ONLY")) != "1") return 2;
  rclcpp::init(0, nullptr);
  try {
    run(argv[1]);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
}
