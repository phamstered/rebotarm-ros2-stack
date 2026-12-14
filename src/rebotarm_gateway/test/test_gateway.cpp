#include <rebotarm_gateway/client.hpp>
#include <rebotarm_interfaces/srv/manage_task.hpp>
#include <rclcpp/rclcpp.hpp>
#include <nlohmann/json.hpp>
#include <cassert>
#include <thread>
#include <vector>

using namespace std::chrono_literals;
using Rpc = rebotarm_interfaces::srv::ManageTask;
using Json = nlohmann::json;

int main(int argc, char **argv) {
  rclcpp::init(argc,argv);
  auto node = std::make_shared<rclcpp::Node>("gateway_probe");
  rebotarm_gateway::Client gateway(*node);
  Json rejected;
  gateway.request(1,R"({"op":"runtime_task","operation":"submit","command_id":"early","kind":"inspect","request_id":"s"})",
    [&](const std::string &reply){ rejected = Json::parse(reply); });
  assert(rejected["op"] == "runtime_rejected" && rejected["command_id"] == "early" &&
         rejected["request_id"] == "s");
  std::vector<Rpc::Request> calls;
  auto server = node->create_service<Rpc>("/rebotarm/runtime/manage",
    [&](Rpc::Request::SharedPtr r, Rpc::Response::SharedPtr out) {
      calls.push_back(*r);
      out->success = true;
      out->state.command_id = r->command_id;
      out->state.phase = "running";
      out->state.busy = true;
    });
  std::vector<Json> replies;
  auto send = [&](const std::string &result){ replies.push_back(Json::parse(result)); };
  auto reject = [&](std::string invalid) {
    bool refused = false;
    try { gateway.request(1,invalid,send); } catch(const std::exception &) {refused=true;}
    assert(refused);
  };
  auto wait = [&](auto done) {
    auto until = std::chrono::steady_clock::now() + 5s;
    while (!done() && std::chrono::steady_clock::now()<until) {
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(10ms);
    }
    assert(done());
  };
  auto probe = node->create_client<Rpc>("/rebotarm/runtime/manage");
  assert(probe->wait_for_service(5s));
  const auto start = R"({"op":"runtime_task","operation":"submit","command_id":"xyz","kind":"group","plan":"demo","confirmation":"ARMED","request_id":"a"})";
  Json invalid = Json::parse(start);
  invalid.erase("confirmation");
  reject(invalid.dump());
  for (const auto &p : {"../bad","a/b","x.json", ""}) {
    auto j = Json::parse(start);
    j["plan"] = p;
    reject(j.dump());
  }
  reject(R"({"op":"runtime_task","operation":"observe","operation":"cancel","request_id":"x"})");
  reject(R"({"op":"runtime_task","operation":"resolve","request_id":"x"})");
  reject(R"({"op":"runtime_task","operation":"observe","session_id":"injected","request_id":"x"})");
  reject(R"({"op":"runtime_task","operation":"submit","kind":"calibrate","request_id":"x"})");
  assert(calls.empty());
  gateway.request(1,start,send);
  wait([&]{return replies.size()==1;});
  assert(replies.front()["runtime"]["command_id"]=="xyz");
  assert(replies.front().dump().find("session_id")==std::string::npos);
  assert(calls.front().plan=="demo" && calls.front().confirmation=="ARMED");
  assert(!calls.front().session_id.empty() && calls.front().sent_at.sec>0);
  reject(start);
  gateway.request(2,R"({"op":"runtime_task","operation":"observe","request_id":"x"})",send);
  wait([&]{return replies.size()==2;});
  assert(calls.back().session_id!=calls.front().session_id);
  gateway.disconnected(1);
  wait([&]{return calls.size()==3;});
  assert(calls.back().session_id==calls.front().session_id && calls.back().operation=="cancel");
  assert(calls.back().command_id=="xyz");
  rclcpp::shutdown();
}
