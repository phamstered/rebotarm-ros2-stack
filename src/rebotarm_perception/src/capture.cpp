#include "capture.hpp"

#include <algorithm>
#include <fstream>
#include <stdexcept>
#include <nlohmann/json.hpp>

namespace rebotarm_perception {
namespace {
using Json = nlohmann::json;

Json read_object(const std::string &path) {
  std::ifstream stream(path);
  if (!stream) throw std::runtime_error("Cannot open " + path);
  auto root = Json::parse(stream);
  if (!root.is_object()) throw std::invalid_argument("Expected a JSON object in " + path);
  return root;
}

template <class Ptr>
void append(std::deque<Ptr> &q, Ptr item) {
  const auto time = stamp(item->header.stamp);
  if (!time) return;
  auto at = std::lower_bound(q.begin(), q.end(), time,
    [](const Ptr &value, int64_t when) { return stamp(value->header.stamp) < when; });
  if (at != q.end() && stamp((*at)->header.stamp) == time) return;
  q.insert(at, std::move(item));
  if (q.size() > 3) q.pop_front();
}

std::shared_ptr<const core::DownsampledImage> resize(
    const Image &im, const core::PreviewSize &size) {
  auto result = core::downsample_image_nn(im.data.data(), im.data.size(), im.width,
      im.height, im.step, im.encoding, im.is_bigendian, size.width, size.height);
  if (!result) throw std::invalid_argument("Malformed image buffer");
  return std::make_shared<core::DownsampledImage>(std::move(*result));
}
}  // namespace

// The shared PropertyTree reader applies range checks but treats a malformed
// optional scalar as absent. Reject type errors before accepting defaults.
void check_config(const std::string &objects, const std::string &pick) {
  const auto profile = read_object(objects);
  for (auto it = profile.begin(); it != profile.end(); ++it) {
    const auto &v = it.value();
    if (it.key() == "roi_min" || it.key() == "roi_max") {
      if (v.is_array() && v.size() == 3 &&
          std::all_of(v.begin(), v.end(), [](const Json &n) { return n.is_number(); })) continue;
    } else if (it.key() == "min_cluster_points") {
      if (v.is_number_unsigned() && v.get<uint64_t>() <= 1000) continue;
    } else if (v.is_number()) {
      continue;
    }
    throw std::invalid_argument("Invalid configuration field " + it.key());
  }
  auto options = read_object(pick);
  const auto &tracking = options.at("rgb_tracking");
  if (!tracking.is_object()) throw std::invalid_argument("Expected rgb_tracking settings");
  for (auto it = tracking.begin(); it != tracking.end(); ++it) {
    const auto &v = it.value();
    if (it.key() == "enabled" || it.key() == "plane_verified") {
      if (v.is_boolean()) continue;
    } else if (it.key() == "confirmation_frames") {
      if (v.is_number_unsigned() && v.get<uint64_t>() <= 10) continue;
    } else if (v.is_number()) {
      continue;
    }
    throw std::invalid_argument("Invalid tracking field " + it.key());
  }
}

int64_t stamp(const Time &time) {
  if (time.sec <= 0 || time.nanosec >= 1000000000u) return 0;
  return int64_t(time.sec) * 1000000000LL + time.nanosec;
}

void CaptureQueue::add(Image::ConstSharedPtr image, bool color) {
  if (stamp(image->header.stamp) > (color ? consumed_rgb_ : consumed_depth_))
    append(color ? rgb_ : depth_, std::move(image));
}

void CaptureQueue::add(Info::ConstSharedPtr info) { append(info_, std::move(info)); }

std::optional<Capture> CaptureQueue::take(int64_t now_ns, Clock::time_point steady, bool tracking) {
  if (rgb_.empty() || info_.empty()) return {};
  std::vector<int64_t> rgb, depth;
  for (const auto &i : rgb_) rgb.push_back(stamp(i->header.stamp));
  for (const auto &i : depth_) depth.push_back(stamp(i->header.stamp));
  const auto pair = core::latest_rgbd_pair(rgb, depth, now_ns, consumed_rgb_, consumed_depth_);
  if (!pair) {
    // Only an existing target can use a color-only frame, never a new detection.
    // Give depth 150 ms to arrive before declaring loss.
    if (!tracking || (consumed_depth_ && now_ns - consumed_depth_ < 150000000LL) ||
        !core::usable_rgbd_stamp(rgb.back(), now_ns, consumed_rgb_)) return {};
  }

  const auto index = pair ? pair->first : rgb.size() - 1;
  auto source = rgb[index];
  Info::ConstSharedPtr info;
  int64_t best = 50000000LL;
  for (const auto &item : info_) {
    auto t = stamp(item->header.stamp);
    auto diff = std::abs(source - t);
    if (diff <= best && core::usable_rgbd_stamp(t, now_ns, 0)) {
      info = item;
      best = diff;
    }
  }
  if (!info) return {};
  Capture result{rgb_[index], pair ? depth_[pair->second] : nullptr, info, steady};
  consumed_rgb_ = source;
  rgb_.erase(rgb_.begin(), rgb_.begin() + index + 1);
  if (pair) {
    consumed_depth_ = depth[pair->second];
    depth_.erase(depth_.begin(), depth_.begin() + pair->second + 1);
  }
  return result;
}

int64_t Capture::oldest_ns() const {
  const auto color = stamp(rgb->header.stamp);
  return depth ? std::min(color, stamp(depth->header.stamp)) : color;
}

core::RgbTargetFrame Capture::prepare(const geometry_msgs::msg::Transform &tf, int64_t now_ns,
                                     uint64_t generation, int width, int height) const {
  if (!core::usable_rgbd_stamp(stamp(rgb->header.stamp), now_ns, 0) ||
      !core::usable_rgbd_stamp(stamp(info->header.stamp), now_ns, 0) ||
      (depth && !core::usable_rgbd_stamp(stamp(depth->header.stamp), now_ns, 0)))
    throw std::invalid_argument("Expired RGBD capture");
  const auto &source = rgb->header.frame_id;
  if (source.empty() || source == "base_link" || source != info->header.frame_id ||
      !rgb->width || !rgb->height || rgb->width > 4096 || rgb->height > 4096 ||
      info->width != rgb->width || info->height != rgb->height ||
      (rgb->encoding != "rgb8" && rgb->encoding != "bgr8"))
    throw std::invalid_argument("Invalid RGB image or CameraInfo");
  if (depth && (depth->header.frame_id != source || rgb->width != depth->width ||
                rgb->height != depth->height ||
                (depth->encoding != "16UC1" && depth->encoding != "32FC1" && depth->encoding != "mono16")))
    throw std::invalid_argument("Depth must be registered to the color optical frame");

  const auto &k = info->k;
  if (!std::all_of(k.begin(), k.end(), [](double n){ return std::isfinite(n); }) ||
      k[0] <= 0 || k[4] <= 0 || k[2] < 0 || k[5] < 0 || k[2] >= rgb->width || k[5] >= rgb->height ||
      k[1] || k[3] || k[6] || k[7] || k[8] != 1 ||
      info->d.size() > 14 ||
      !std::all_of(info->d.begin(), info->d.end(), [](double n){ return std::isfinite(n) && std::abs(n) <= 100.; }))
    throw std::invalid_argument("Invalid camera intrinsics");
  core::RgbTargetFrame f;
  const auto size = core::choose_preview_size(rgb->width, rgb->height, width, height);
  f.rgb = resize(*rgb, size);
  if (depth) f.depth = resize(*depth, size);
  f.k = core::scale_intrinsics(k.data(), rgb->width, rgb->height, size.width, size.height);
  f.distortion = info->d;
  f.distortion_model = info->distortion_model;
  f.source_frame = source;
  f.generation = generation;
  f.stamp_ns = stamp(rgb->header.stamp);
  f.depth_stamp_ns = depth ? stamp(depth->header.stamp) : 0;
  f.source_age_ms = std::max(0., (now_ns - oldest_ns()) / 1.e6);
  const auto &t = tf.translation;
  const auto &q = tf.rotation;
  f.camera_to_base = core::validate_tcp_pose({{t.x,t.y,t.z},{q.x,q.y,q.z,q.w}});
  return f;
}

}  // namespace rebotarm_perception
