#include "observations.hpp"
#include <algorithm>
#include <cmath>

namespace rebotarm_motion::detail {
namespace {
int64_t stamp(const builtin_interfaces::msg::Time &t) {
  if (t.sec <= 0 || t.nanosec >= 1000000000u)
    throw std::runtime_error("无效的观测时间");
  return int64_t(t.sec) * 1000000000LL + t.nanosec;
}

void fresh(int64_t now, int64_t value) {
  if (now < 0 || now - value < -50000000LL || now - value >= 500000000LL)
    throw std::runtime_error("观测或 TF 已过期");
}

core::TcpPose pose(const geometry_msgs::msg::Transform &t) {
  return core::validate_tcp_pose({{t.translation.x, t.translation.y, t.translation.z},
                                 {t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w}});
}
}  // namespace

Observations::Observations(rclcpp::Node &node)
    : node_(node), buffer_(node.get_clock()), listener_(buffer_, &node, false) {
  targets_ = node.create_subscription<Target>(
      "/rebotarm/perception/target", rclcpp::QoS(1).reliable().durability_volatile(),
      [this](Target::ConstSharedPtr target) { update(*target); });
  const auto qos = rclcpp::QoS(10).best_effort().durability_volatile();
  using Joint = sensor_msgs::msg::JointState;
  joints_ = node.create_subscription<Joint>(
      "/stm32/joint_states", qos, [this](Joint::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto &t = msg->header.stamp;
        clock_.observe(t.sec, t.nanosec, node_.now().nanoseconds(), Clock::now());
      });
  using Diag = std_msgs::msg::UInt32MultiArray;
  diagnostics_ = node.create_subscription<Diag>(
      "/stm32/microros_diagnostics", qos, [this](Diag::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (firmware_.observe(msg->data, Clock::now())) clock_.new_epoch();
      });
}

core::ClockSyncSnapshot Observations::synchronized() const {
  const auto now = Clock::now();
  auto result = clock_.snapshot(node_.now().nanoseconds(), now);
  firmware_.apply(result, now);
  if (!result.healthy()) throw std::runtime_error(result.message);
  return result;
}

void Observations::bind(uint64_t owner, const Target &target) {
  std::lock_guard<std::mutex> lock(mutex_);
  epoch_ = synchronized().generation;
  owner_ = owner;
  latest_ = target;
  received_ = Clock::now();
  received_ros_ns_ = node_.now().nanoseconds();
  invalid_.clear();
}

void Observations::clear() {
  std::lock_guard<std::mutex> lock(mutex_);
  latest_.reset();
  owner_ = 0;
}

void Observations::update(const Target &next) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!latest_ || !invalid_.empty()) return;
  if (next.target_id != latest_->target_id || next.generation != latest_->generation ||
      next.object.id != latest_->object.id || next.source_frame != latest_->source_frame ||
      next.mode == "uncertain" || next.mode == "released") {
    invalid_ = "感知目标已失效或身份改变";
    return;
  }
  if (next.sequence == latest_->sequence) {
    // A duplicate must never refresh a capture or change its eligibility.
    if (next != *latest_) invalid_ = "同一目标帧出现矛盾的观测";
    return;
  }
  if (next.sequence < latest_->sequence ||
      next.rgb_stamp.sec < latest_->rgb_stamp.sec ||
      (next.rgb_stamp.sec == latest_->rgb_stamp.sec &&
       next.rgb_stamp.nanosec <= latest_->rgb_stamp.nanosec)) {
    invalid_ = "目标时间或序号回退";
    return;
  }
  latest_ = next;
  received_ = Clock::now();
  received_ros_ns_ = node_.now().nanoseconds();
}

core::PickObservation Observations::read(uint64_t owner, const std::string &token, uint64_t object) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!invalid_.empty()) throw std::runtime_error(invalid_);
  if (!latest_ || owner != owner_ || token.empty() || token != latest_->target_id ||
      latest_->object.id != object || !latest_->generation || !latest_->sequence ||
      latest_->header.frame_id != "base_link" || latest_->source_frame.empty() ||
      latest_->source_frame == "base_link" || !std::isfinite(latest_->locked_yaw) ||
      epoch_ != synchronized().generation)
    throw std::runtime_error("目标与会话、坐标系或时钟代次不一致");
  const auto &t = *latest_;
  if (t.mode != "rgbd" && t.mode != "rgb" && t.mode != "confirming")
    throw std::runtime_error("感知未能持续确认目标");
  const auto now = node_.now().nanoseconds();
  const auto rgb = stamp(t.rgb_stamp);
  const auto depth = t.mode == "rgb" && !t.depth_stamp.sec && !t.depth_stamp.nanosec
                         ? int64_t(0) : stamp(t.depth_stamp);
  fresh(now, rgb);
  if (depth) fresh(now, depth);
  const auto oldest = depth ? std::min(rgb, depth) : rgb;
  const auto queued = std::chrono::duration_cast<std::chrono::nanoseconds>(
      Clock::now() - received_).count();
  const auto age = std::max<int64_t>(now - oldest,
      std::max<int64_t>(0, received_ros_ns_ - oldest) + queued);
  if (stamp(t.header.stamp) != rgb || (depth && std::abs(depth - rgb) > 50000000LL) ||
      age >= 500000000LL)
    throw std::runtime_error("视觉观测过期或 RGBD 时间不匹配");
  core::PickObservation o;
  const auto &b = t.object;
  o.box = {b.id, {b.center.x, b.center.y, b.center.z}, {b.size.x, b.size.y, b.size.z}, b.point_count};
  for (size_t i = 0; i < 3; ++i) {
    if (!std::isfinite(o.box.center[i]) || !std::isfinite(o.box.size[i]) ||
        o.box.size[i] < .001 || o.box.size[i] > .5)
      throw std::runtime_error("目标几何无效");
  }
  o.subscription = token;
  o.sequence = t.sequence;
  o.generation = t.generation;
  o.source_frame = t.source_frame;
  o.target_frame = t.header.frame_id;
  o.rgb_stamp_ns = o.tf_stamp_ns = rgb;
  o.depth_stamp_ns = depth;
  o.source_to_target = pose(t.source_to_target);
  o.age_ms = age / 1.e6;
  o.target_id = t.target_id;
  o.tracking_mode = t.mode;
  o.tracking_message = t.message;
  o.identity_valid = t.identity_valid && t.mode != "confirming";
  o.metric_ready = t.metric_ready && t.mode != "confirming";
  o.locked_yaw = t.locked_yaw;
  return o;
}

core::TcpPose Observations::tcp(const std::string &link) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!latest_ || epoch_ != synchronized().generation) throw std::runtime_error("TCP 时钟代次改变");
  const auto tf = buffer_.lookupTransform("base_link", link, tf2::TimePointZero);
  fresh(node_.now().nanoseconds(), stamp(tf.header.stamp));
  return pose(tf.transform);
}
}  // namespace rebotarm_motion::detail
