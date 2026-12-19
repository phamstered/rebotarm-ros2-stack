#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32_multi_array.hpp>

namespace py = pybind11;

namespace
{
using JointState = sensor_msgs::msg::JointState;
using Diagnostic = std_msgs::msg::UInt32MultiArray;
using Status = std_msgs::msg::String;
using namespace std::chrono_literals;

int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

class FeedbackRelay final : public rclcpp::Node
{
public:
  explicit FeedbackRelay(const py::object & clock)
  : Node("stm32_state_republisher"),
    admit_(clock.attr("admit")), firmware_(clock.attr("firmware")), status_(clock.attr("status"))
  {
    const auto input = declare_parameter<std::string>("input_topic", "/stm32/joint_states");
    const auto output = declare_parameter<std::string>("output_topic", "/joint_states");
    gripper_ = declare_parameter("include_gripper", false);
    scale_ = declare_parameter("gripper_position_scale", 1.0);
    offset_ = declare_parameter("gripper_position_offset", 0.0);
    ordered_.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
    if (gripper_) {
      ordered_.name.emplace_back("gripper_finger_left_joint");
    }
    const auto sensor_qos = rclcpp::QoS(1).best_effort().durability_volatile();
    publisher_ = create_publisher<JointState>(output, rclcpp::QoS(10).reliable().transient_local());
    if (declare_parameter("publish_tf_feedback", false)) {
      tf_ = create_publisher<JointState>("/robot_feedback/tf_joint_states", sensor_qos);
    }
    health_ = create_publisher<Status>("~/time_sync_status", 1);
    states_ = create_subscription<JointState>(
      input, sensor_qos, [this](const JointState & msg) {on_state(msg);});
    diagnostics_ = create_subscription<Diagnostic>(
      "/stm32/microros_diagnostics", sensor_qos, [this](const Diagnostic & msg) {
        py::gil_scoped_acquire gil;
        firmware_(msg.data, steady_ns());
      });
    timer_ = rclcpp::create_timer(this, get_clock(), 1s, [this]() {
        Status msg;
        {
          py::gil_scoped_acquire gil;
          msg.data = status_(steady_ns()).cast<std::string>();
        }
        health_->publish(msg);
      });
    RCLCPP_INFO(get_logger(), "Read-only state relay: %s -> %s", input.c_str(), output.c_str());
  }

private:
  bool map_joints(const std::vector<std::string> & names)
  {
    if (names == source_names_ && !indices_.empty()) {
      return true;
    }
    indices_.clear();
    for (const auto & name : ordered_.name) {
      // Like the original name -> index dictionary, use the last occurrence.
      const auto it = std::find(names.rbegin(), names.rend(), name);
      if (it == names.rend()) {
        if (!missing_logged_) {
          RCLCPP_ERROR(get_logger(), "Ignoring STM32 state missing joint: %s", name.c_str());
          missing_logged_ = true;
        }
        indices_.clear();
        return false;
      }
      indices_.push_back(static_cast<size_t>(it.base() - names.begin() - 1));
    }
    source_names_ = names;
    return true;
  }

  void reorder(const std::vector<double> & source, std::vector<double> & target)
  {
    target.clear();
    if (source.size() == source_names_.size()) {
      for (const auto index : indices_) {
        target.push_back(source[index]);
      }
    }
  }

  void on_state(const JointState & msg)
  {
    const auto steady = steady_ns();
    const auto & stamp = msg.header.stamp;
    {
      // Only scalar timing data crosses the Python boundary on each frame.
      py::gil_scoped_acquire gil;
      if (!admit_(stamp.sec, stamp.nanosec, now().nanoseconds(), steady).cast<bool>()) {
        return;
      }
    }
    if (!map_joints(msg.name)) {
      return;
    }
    if (msg.position.size() != msg.name.size()) {
      RCLCPP_ERROR(get_logger(), "Ignoring STM32 state with invalid positions");
      return;
    }

    // Single-threaded executor and publish(const T &) permit reusing this buffer.
    ordered_.header = msg.header;
    reorder(msg.position, ordered_.position);
    reorder(msg.velocity, ordered_.velocity);
    reorder(msg.effort, ordered_.effort);
    if (gripper_) {
      ordered_.position.back() = ordered_.position.back() * scale_ + offset_;
      if (!ordered_.velocity.empty()) {
        ordered_.velocity.back() *= scale_;
      }
    }
    publisher_->publish(ordered_);
    if (tf_ && (!sent_tf_ || steady - last_tf_ns_ >= 50000000)) {
      tf_->publish(ordered_);
      last_tf_ns_ = steady;
      sent_tf_ = true;
    }
    missing_logged_ = false;
    RCLCPP_INFO_ONCE(get_logger(), "Publishing ordered feedback: %zu joints", indices_.size());
  }

  py::object admit_, firmware_, status_;
  rclcpp::Subscription<JointState>::SharedPtr states_;
  rclcpp::Subscription<Diagnostic>::SharedPtr diagnostics_;
  rclcpp::Publisher<JointState>::SharedPtr publisher_, tf_;
  rclcpp::Publisher<Status>::SharedPtr health_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::vector<std::string> source_names_;
  std::vector<size_t> indices_;
  JointState ordered_;
  int64_t last_tf_ns_{0};
  bool missing_logged_{false}, sent_tf_{false}, gripper_{false};
  double scale_{1.0}, offset_{0.0};
};
}  // namespace

PYBIND11_MODULE(_stm32_feedback, module)
{
  module.def("run", [](const std::vector<std::string> & args, const py::object & clock) {
      std::vector<const char *> argv;
      for (const auto & arg : args) {
        argv.push_back(arg.c_str());
      }
      rclcpp::init(static_cast<int>(argv.size()), argv.data());
      try {
        auto relay = std::make_shared<FeedbackRelay>(clock);
        py::gil_scoped_release release;
        rclcpp::spin(relay);
      } catch (...) {
        rclcpp::shutdown();
        throw;
      }
      rclcpp::shutdown();
    });
}
