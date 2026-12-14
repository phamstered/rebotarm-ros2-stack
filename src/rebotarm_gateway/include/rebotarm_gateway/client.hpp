#pragma once
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
namespace rclcpp { class Node; }

namespace rebotarm_gateway {
// The caller authenticates the WebSocket over the loopback SSH tunnel and
// supplies its server-assigned, non-reusable connection ID.
class Client {
 public:
  using Reply = std::function<void(const std::string &)>;
  explicit Client(rclcpp::Node &node);
  ~Client();
  void request(uint64_t connection, const std::string &json, Reply send);
  void disconnected(uint64_t connection);

 private:
  struct Impl;
  std::shared_ptr<Impl> impl_;
};
}  // namespace rebotarm_gateway
