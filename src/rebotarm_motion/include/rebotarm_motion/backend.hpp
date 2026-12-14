#pragma once
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace rclcpp { class Node; }

namespace rebotarm_motion {

struct Update {
  std::string phase;
  std::string stage;
  std::string message;
  bool terminal{};
};
using Notify = std::function<void(Update)>;

// Calls, including destruction, must be serialized with the node's
// SingleThreadedExecutor. Notify runs there too and should only enqueue events.
// Owner identifies one Runtime admission, not the identity of a browser tab.
class Backend {
 public:
  explicit Backend(rclcpp::Node &node, const std::string &visual_pick_config = "");
  ~Backend();
  Backend(const Backend &) = delete;
  Backend &operator=(const Backend &) = delete;
  using Notify = rebotarm_motion::Notify;

  void start_group(uint64_t owner, const std::string &command_id, const std::string &plan_json,
                   const std::string &confirmation, Notify notify);
  void start_pick(uint64_t owner, const std::string &command_id, uint64_t generation,
                  uint64_t sequence, uint64_t object_id, const std::string &confirmation, Notify notify);
  void heartbeat(uint64_t owner, const std::string &command_id);
  void cancel(uint64_t owner, const std::string &command_id);
  void pause(uint64_t owner, const std::string &command_id);
  void resume(uint64_t owner, const std::string &command_id);
  bool busy() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace rebotarm_motion
