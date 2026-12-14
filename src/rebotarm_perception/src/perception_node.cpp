#include "capture.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <rebotarm_interfaces/msg/object_array.hpp>
#include <rebotarm_interfaces/msg/tracked_target.hpp>
#include <rebotarm_interfaces/srv/select_target.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/u_int32_multi_array.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include <mutex>
#include <random>

namespace rebotarm_perception {

using namespace std::chrono_literals;
using Objects = rebotarm_interfaces::msg::ObjectArray;
using Target = rebotarm_interfaces::msg::TrackedTarget;
using Select = rebotarm_interfaces::srv::SelectTarget;
using Joint = sensor_msgs::msg::JointState;
using Diagnostics = std_msgs::msg::UInt32MultiArray;

namespace {

uint64_t initial_generation() {
  // Also fits exactly in a desktop JSON number.
  std::random_device entropy;
  return ((uint64_t(entropy()) & 0xfffff) << 32 | entropy()) + 1;
}

rebotarm_interfaces::msg::ObjectBox box_message(const core::ObjectBox &object) {
  rebotarm_interfaces::msg::ObjectBox box;
  box.id = object.id;
  box.center.x = object.center[0];
  box.center.y = object.center[1];
  box.center.z = object.center[2];
  box.size.x = object.size[0];
  box.size.y = object.size[1];
  box.size.z = object.size[2];
  box.point_count = object.point_count;
  return box;
}

template<class Message>
void set_metadata(Message &msg, const core::RgbTargetFrame &frame, uint64_t sequence) {
  msg.source_frame = frame.source_frame;
  msg.rgb_stamp = rclcpp::Time(frame.stamp_ns);
  msg.depth_stamp = rclcpp::Time(frame.depth_stamp_ns);
  msg.header.stamp = msg.rgb_stamp;
  msg.header.frame_id = frame.target_frame;
  msg.generation = frame.generation;
  msg.sequence = sequence;
  const auto &pose = frame.camera_to_base;
  auto &tf = msg.source_to_target;
  tf.translation.x = pose.position[0];
  tf.translation.y = pose.position[1];
  tf.translation.z = pose.position[2];
  tf.rotation.x = pose.orientation[0];
  tf.rotation.y = pose.orientation[1];
  tf.rotation.z = pose.orientation[2];
  tf.rotation.w = pose.orientation[3];
}

Target target_message(const core::RgbTargetState &state) {
  Target target;
  set_metadata(target, state.frame, state.sequence);
  target.object = box_message(state.box);
  target.target_id = state.target_id;
  target.mode = state.mode;
  target.metric_ready = state.metric_ready;
  target.identity_valid = state.identity_valid;
  target.locked_yaw = state.locked_yaw;
  target.confidence = state.confidence;
  target.message = state.message;
  return target;
}

struct Seed {
  core::RgbTargetFrame frame;
  std::vector<core::ObjectBox> boxes;
  uint64_t sequence;
  Clock::time_point captured;

  bool fresh(int64_t now_ns) const {
    return Clock::now() - captured < 500ms &&
           core::usable_rgbd_stamp(frame.stamp_ns, now_ns, 0) &&
           core::usable_rgbd_stamp(frame.depth_stamp_ns, now_ns, 0);
  }
};

}  // namespace

// Timer, select and release share a mutually exclusive callback group. Input
// groups only update bounded queues or the source clock while PCL is busy.
class PerceptionNode : public rclcpp::Node {
 public:
  explicit PerceptionNode(const rclcpp::NodeOptions &options)
      : Node("rebotarm_perception", options) {
    const auto config = ament_index_cpp::get_package_share_directory("rebotarm_native_core") + "/config/";
    const auto objects = declare_parameter("object_detection_config", config + "object_detection.json");
    const auto pick = declare_parameter("visual_pick_config", config + "visual_pick.json");
    check_config(objects, pick);
    object_config_ = core::load_object_config(objects);
    tracking_config_ = core::load_rgb_target_config(pick);
    const auto w = declare_parameter<int64_t>("max_width", 320);
    const auto h = declare_parameter<int64_t>("max_height", 240);
    const double rate = declare_parameter<double>("detection_fps", 10.);
    if (w < 64 || w > 1280 || h < 48 || h > 720 || !std::isfinite(rate) || rate < 4 || rate > 30)
      throw std::invalid_argument("Invalid perception size or detection rate");
    width_ = w;
    height_ = h;
    period_ = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1. / rate));

    objects_ = create_publisher<Objects>("/rebotarm/perception/objects", 1);
    target_ = create_publisher<Target>("/rebotarm/perception/target", 1);
    select_ = create_service<Select>("/rebotarm/perception/select_target",
        [this](Select::Request::SharedPtr request, Select::Response::SharedPtr response) {
          try {
            select(*request, *response);
          } catch (const std::exception &e) {
            response->success = false;
            response->message = e.what();
          }
        });

    clocks_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions sub;
    sub.callback_group = clocks_;
    const auto qos = rclcpp::QoS(10).best_effort().durability_volatile();
    joint_ = create_subscription<Joint>("/stm32/joint_states", qos,
        [this](Joint::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(sync_mutex_);
          const auto &time = msg->header.stamp;
          sync_.observe(time.sec, time.nanosec, now().nanoseconds(), Clock::now());
        }, sub);
    diagnostics_ = create_subscription<Diagnostics>("/stm32/microros_diagnostics", qos,
        [this](Diagnostics::ConstSharedPtr msg) {
          std::lock_guard<std::mutex> lock(sync_mutex_);
          if (firmware_.observe(msg->data, Clock::now())) sync_.new_epoch();
        }, sub);

    images_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    sub.callback_group = images_;
    const auto sensor_qos = rclcpp::SensorDataQoS().keep_last(3);
    const std::string wrist = "/cameras/left_arm/wrist/";
    auto subscribe = [&](const std::string &topic, bool color) {
      return create_subscription<Image>(wrist + topic, sensor_qos,
          [this, color](Image::ConstSharedPtr image) {
            if (!core::usable_rgbd_stamp(stamp(image->header.stamp), now().nanoseconds(), 0)) return;
            std::lock_guard<std::mutex> lock(queue_mutex_);
            queue_.add(std::move(image), color);
          }, sub);
    };
    rgb_ = subscribe("color/image_raw", true);
    depth_ = subscribe("aligned_depth_to_color/image_raw", false);
    info_ = create_subscription<Info>(wrist + "color/camera_info", sensor_qos,
        [this](Info::ConstSharedPtr info) {
          if (!core::usable_rgbd_stamp(stamp(info->header.stamp), now().nanoseconds(), 0)) return;
          std::lock_guard<std::mutex> lock(queue_mutex_);
          queue_.add(std::move(info));
        }, sub);
    timer_ = create_wall_timer(5ms, [this] {
      try {
        process();
      } catch (const std::exception &e) {
        reject_frame(e.what());
      }
    });
  }

 private:
  core::ClockSyncSnapshot clock_state() {
    std::lock_guard<std::mutex> lock(sync_mutex_);
    auto steady = Clock::now();
    auto state = sync_.snapshot(now().nanoseconds(), steady);
    firmware_.apply(state, steady);
    return state;
  }

  void verify_epoch() {
    const auto state = clock_state();
    if (!state.healthy() || !tf_ || state.generation != sync_generation_)
      throw std::runtime_error("Perception clock invalid or changed");
  }

  void clear_selection(const std::string &reason) {
    auto state = tracker_.snapshot();
    if (state.target_id.empty()) return;
    tracker_.invalidate(reason);
    target_->publish(target_message(tracker_.snapshot()));
    tracker_.release();
  }

  void reset_epoch() {
    ++generation_;
    clear_selection("Clock changed; select a fresh target");
    seeds_.clear();
    boxes_.clear();
    pending_.reset();
    listener_.reset();
    tf_.reset();
    std::lock_guard<std::mutex> lock(queue_mutex_);
    queue_ = {};
  }

  void report(const std::string &status, const std::string &message) {
    if (last_status_ == status && Clock::now() - last_report_ < 500ms) return;
    last_status_ = status;
    last_report_ = Clock::now();
    Objects result;
    result.header.frame_id = "base_link";
    result.generation = generation_;
    result.sequence = ++sequence_;
    result.status = status;
    result.message = message;
    objects_->publish(result);
  }

  void reject_frame(const std::string &reason) {
    pending_.reset();
    seeds_.clear();
    boxes_.clear();
    clear_selection(reason);
    report("error", reason);
  }

  void select(const Select::Request &request, Select::Response &response) {
    auto state = tracker_.snapshot();
    if (!request.release_target_id.empty()) {
      if (state.target_id != request.release_target_id)
        throw std::runtime_error("Release rejected: target UUID mismatch");
      auto released = target_message(state);
      released.mode = "released";
      ++released.sequence;
      released.identity_valid = released.metric_ready = false;
      released.message = "Target released";
      tracker_.release();
      target_->publish(released);
      response.success = true;
      response.target = released;
      response.message = released.message;
      return;
    }
    if (!state.target_id.empty())
      throw std::runtime_error("Release the current target first");
    verify_epoch();
    if (!request.object_id || request.generation != generation_)
      throw std::runtime_error("Unknown object or expired perception generation");
    const auto seed = std::find_if(seeds_.begin(), seeds_.end(), [&](const Seed &s) {
      return s.sequence == request.sequence;
    });
    auto now_ns = now().nanoseconds();
    if (seed == seeds_.end() || !seed->fresh(now_ns))
      throw std::runtime_error("Unknown or stale detection sequence");

    // Never bind an earlier ID to a new observation, or skip a disappearance
    // between the selected capture and the already processed newer captures.
    for (auto it = seed; it != seeds_.end(); ++it) {
      auto found = std::find_if(it->boxes.begin(), it->boxes.end(), [&](const core::ObjectBox &box) {
        return box.id == request.object_id;
      });
      if (found == it->boxes.end()) {
        tracker_.release();
        throw std::runtime_error("Target not continuously visible");
      }
      auto frame = it->frame;
      frame.source_age_ms = std::max(0., (now_ns - std::min(frame.stamp_ns, frame.depth_stamp_ns)) / 1.e6);
      if (it == seed) state = tracker_.select(frame, *found, tracking_config_);
      else tracker_.update(frame, false, state.target_id);
    }
    state = tracker_.snapshot();
    try {
      verify_epoch();
      if (!seed->fresh(now().nanoseconds()) || state.target_id.empty() || state.mode == "uncertain")
        throw std::runtime_error(state.mode == "uncertain" ? state.message : "Expired target seed");
    } catch (...) {
      tracker_.release();
      throw;
    }
    response.target = target_message(state);
    response.success = true;
    response.message = state.message;
    target_->publish(response.target);
  }

  void process() {
    const auto sync = clock_state();
    if (!sync.healthy()) {
      if (tf_) reset_epoch();
      report("clock_invalid", sync.message);
      return;
    }
    if (!tf_ || sync_generation_ != sync.generation) {
      // Recreate both to discard any old future transforms and reacquire static TF.
      reset_epoch();
      sync_generation_ = sync.generation;
      tf_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_, this, true);
      last_rgb_ = last_depth_ = Clock::now();
    }

    auto steady = Clock::now();
    auto state = tracker_.snapshot();
    if (steady - last_rgb_ >= 500ms || state.mode == "waiting") {
      clear_selection("RGB capture expired");
      state = {};
    }
    if (steady - last_depth_ >= 500ms || (!seeds_.empty() && !seeds_.back().fresh(now().nanoseconds()))) {
      seeds_.clear();
      boxes_.clear();
      report("stale", "Waiting for synchronized RGBD and CameraInfo");
    }

    bool tracking = !state.target_id.empty() && state.mode != "uncertain";
    if (!pending_) {
      if (steady - last_claim_ < (tracking ? std::min(period_, Clock::duration(33ms)) : period_)) return;
      std::lock_guard<std::mutex> lock(queue_mutex_);
      pending_ = queue_.take(now().nanoseconds(), steady, tracking);
      if (!pending_) return;
      last_claim_ = steady;
    }

    auto &frame = *pending_;
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_->lookupTransform("base_link", frame.rgb->header.frame_id,
          frame.rgb->header.stamp, tf2::durationFromSec(0));
    } catch (const tf2::TransformException &) {
      if (Clock::now() - frame.claimed < 150ms) return;
      throw;
    }
    const auto oldest = frame.oldest_ns();
    auto observation = frame.prepare(transform.transform, now().nanoseconds(),
                                     generation_, width_, height_);
    pending_.reset();
    std::optional<core::ObjectResult> detection;
    if (observation.depth && steady - last_detection_ >= period_) {
      const auto &pose = observation.camera_to_base;
      auto points = core::object_points(*observation.depth, observation.k, pose.position,
                                       pose.orientation, object_config_);
      detection = core::detect_objects(points, object_config_);
      boxes_.assign(detection->items, oldest);
      if (detection->status == "ok" && detection->items.empty()) {
        detection->status = "empty";
        detection->message = "Waiting for three consecutive detections";
      }
      last_detection_ = steady;
    }
    observation.source_age_ms = std::max(0., (now().nanoseconds() - oldest) / 1.e6);
    if (tracking) tracker_.update(observation, false, state.target_id);
    verify_epoch();
    if (!core::usable_rgbd_stamp(oldest, now().nanoseconds(), 0) || Clock::now() - steady >= 500ms)
      throw std::runtime_error("Expired RGBD result");
    last_rgb_ = steady;
    if (tracking) target_->publish(target_message(tracker_.snapshot()));
    if (!detection) return;
    last_depth_ = last_report_ = steady;
    last_status_ = detection->status;
    Objects msg;
    set_metadata(msg, observation, ++sequence_);
    msg.status = detection->status;
    msg.message = detection->message;
    for (const auto &b : detection->items) msg.boxes.push_back(box_message(b));
    seeds_.push_back({std::move(observation), std::move(detection->items), sequence_, steady});
    if (seeds_.size() > 4) seeds_.pop_front();
    objects_->publish(msg);
  }

  int width_, height_;
  Clock::duration period_;
  Clock::time_point last_claim_{}, last_rgb_{}, last_depth_{}, last_detection_{}, last_report_{};
  uint64_t sequence_ = 0, generation_ = initial_generation(), sync_generation_ = 0;
  std::string last_status_;
  std::mutex sync_mutex_, queue_mutex_;
  core::ClockSyncMonitor sync_;
  core::FirmwareClockMonitor firmware_;
  CaptureQueue queue_;
  core::ObjectConfig object_config_;
  core::RgbTargetConfig tracking_config_;
  core::ObjectTracker boxes_;
  core::RgbTargetTracker tracker_;
  std::optional<Capture> pending_;
  std::deque<Seed> seeds_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::CallbackGroup::SharedPtr clocks_, images_;
  rclcpp::Subscription<Joint>::SharedPtr joint_;
  rclcpp::Subscription<Diagnostics>::SharedPtr diagnostics_;
  rclcpp::Subscription<Image>::SharedPtr rgb_, depth_;
  rclcpp::Subscription<Info>::SharedPtr info_;
  rclcpp::Publisher<Objects>::SharedPtr objects_;
  rclcpp::Publisher<Target>::SharedPtr target_;
  rclcpp::Service<Select>::SharedPtr select_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace rebotarm_perception

RCLCPP_COMPONENTS_REGISTER_NODE(rebotarm_perception::PerceptionNode)
