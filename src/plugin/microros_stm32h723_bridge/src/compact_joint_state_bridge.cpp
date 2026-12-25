#include <chrono>
#include <memory>
#include <string>

#include "microros_stm32h723_bridge/compact_feedback.hpp"
#include "rclcpp/rclcpp.hpp"

namespace microros_stm32h723_bridge
{

class CompactJointStateBridge : public rclcpp::Node
{
  using Clock = std::chrono::steady_clock;
  using JointState = sensor_msgs::msg::JointState;

public:
  CompactJointStateBridge()
  : Node("compact_joint_state_bridge")
  {
    const auto qos = rclcpp::QoS(1).best_effort();
    output_name_ = get_node_topics_interface()->resolve_topic_name(kOutput);
    status_ = create_subscription<msg::MotorControlStatus>(
      "/stm32/motor_control_status", qos, [this](msg::MotorControlStatus::ConstSharedPtr m) {
        if (ready_) {feedback_.observe(*m, Clock::now());}
      });
    input_ = create_subscription<msg::CompactJointState>(
      "/stm32/joint_states_compact", qos, [this](msg::CompactJointState::ConstSharedPtr m) {
        if (!ready_) {return;}
        if (const auto * decoded = feedback_.decode(*m, Clock::now())) {
          output_->publish(*decoded);
        } else {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000, "Waiting for fresh matching v4 status and valid compact feedback");
        }
      });
    // Graph calls and publisher creation stay off the 250 Hz conversion path.
    check_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {check_graph();});
  }

private:
  void check_graph()
  {
    const auto outputs = count_publishers(output_name_);
    if (outputs > (output_ ? 1U : 0U)) {
      if (output_) {
        // Do not repeatedly compete with another translator or stock firmware.
        output_.reset();
        conflict_ = true;
        RCLCPP_ERROR(get_logger(), "Duplicate JointState publisher. Resolve the conflict and restart this node.");
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "JointState output already in use");
      }
    }
    const bool sources = input_->get_publisher_count() == 1U && status_->get_publisher_count() == 1U;
    ready_ = sources && output_ && outputs == 1U && !conflict_;
    if (!ready_) {feedback_.invalidate();}
    if (sources && !output_ && !outputs && !conflict_) {
      output_ = create_publisher<JointState>(kOutput, rclcpp::QoS(1).best_effort());
    }
  }

  static constexpr const char * kOutput = "/stm32/joint_states";
  std::string output_name_;
  bool ready_{false}, conflict_{false};
  CompactFeedback feedback_;
  rclcpp::Publisher<JointState>::SharedPtr output_;
  rclcpp::Subscription<msg::CompactJointState>::SharedPtr input_;
  rclcpp::Subscription<msg::MotorControlStatus>::SharedPtr status_;
  rclcpp::TimerBase::SharedPtr check_;
};

}  // namespace microros_stm32h723_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<microros_stm32h723_bridge::CompactJointStateBridge>());
  rclcpp::shutdown();
  return 0;
}
