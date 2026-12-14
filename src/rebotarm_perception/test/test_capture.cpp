#include "capture.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>
#include <limits>

namespace rebotarm_perception {
namespace {
using namespace std::chrono_literals;
constexpr int64_t start = 10'000'000'000;

std::shared_ptr<Image> image(int64_t ns, bool color) {
  auto msg = std::make_shared<Image>();
  msg->header.stamp.sec = ns / 1000000000;
  msg->header.stamp.nanosec = ns % 1000000000;
  msg->header.frame_id = "wrist_color_optical";
  msg->encoding = color ? "rgb8" : "16UC1";
  msg->width = 160;
  msg->height = 120;
  msg->step = msg->width * (color ? 3 : 2);
  msg->data.resize(size_t(msg->height) * msg->step);
  return msg;
}

std::shared_ptr<Info> camera(int64_t ns) {
  auto msg = std::make_shared<Info>();
  auto source = image(ns, true);
  msg->header = source->header;
  msg->width = source->width;
  msg->height = source->height;
  msg->k = {140., 0., 80., 0., 140., 60., 0., 0., 1.};
  return msg;
}

TEST(CaptureQueue, NewestPairNotArrivalOrder) {
  CaptureQueue q;
  auto received = Clock::now();
  auto t = start + 30'000'000;
  q.add(image(t, true), true);
  q.add(image(start, true), true);
  q.add(image(start, false), false);
  q.add(image(t - 100000, false), false);
  EXPECT_FALSE(q.take(t, received, false));
  q.add(camera(start));
  q.add(camera(t));
  auto result = q.take(t, received, false);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->oldest_ns(), t - 100000);
  EXPECT_EQ(stamp(result->rgb->header.stamp), t);
  EXPECT_EQ(stamp(result->info->header.stamp), t);
  q.add(image(t, true), true);
  q.add(image(t, false), false);
  EXPECT_FALSE(q.take(t, received, false));
}

TEST(CaptureQueue, RejectsExpiredAndIncoherentInput) {
  CaptureQueue q;
  auto now = Clock::now();
  q.add(image(start + 50000001, false), false);
  q.add(image(start, true), true);
  q.add(camera(start));
  EXPECT_FALSE(q.take(start + 51000000, now, false));
  q.add(image(start, false), false);
  EXPECT_FALSE(q.take(start + 500000000, now, false));
  EXPECT_FALSE(q.take(start - 50000001, now, false));
  q = {};
  q.add(image(start, true), true);
  q.add(image(start, false), false);
  q.add(camera(start - 50000001));
  EXPECT_FALSE(q.take(start, now, false));
  auto bad_stamp = camera(start)->header.stamp;
  bad_stamp.nanosec = 1000000000;
  EXPECT_EQ(stamp(bad_stamp), 0);
}

TEST(CaptureQueue, DepthLossOnlyForExistingTracks) {
  CaptureQueue q;
  const auto steady = Clock::now();
  q.add(image(start, false), false);
  q.add(image(start, true), true);
  q.add(camera(start));
  ASSERT_TRUE(q.take(start, steady, false));
  auto t = start + 100000000;
  q.add(image(t, true), true);
  q.add(camera(t));
  EXPECT_FALSE(q.take(t, steady, true));
  EXPECT_FALSE(q.take(t + 50000000, steady, false));
  auto result = q.take(t + 50000000, steady, true);
  ASSERT_TRUE(result);
  EXPECT_FALSE(result->depth);
  EXPECT_EQ(result->oldest_ns(), t);
}

TEST(Capture, SameFrameMetadataAndMalformedInput) {
  auto color = image(start, true);
  auto depth = image(start - 1000000, false);
  auto info = camera(start);
  Capture sample{color, depth, info, Clock::now()};
  geometry_msgs::msg::Transform pose;
  pose.rotation.x = 1.;
  pose.rotation.w = 0.;
  pose.translation.z = .7;
  auto observe = [&] { return sample.prepare(pose, start, 14, 80, 80); };
  auto f = observe();
  ASSERT_TRUE(f.rgb && f.depth);
  EXPECT_EQ(f.generation, 14u);
  EXPECT_EQ(f.depth_stamp_ns, start - 1000000);
  EXPECT_EQ(f.stamp_ns, start);
  EXPECT_DOUBLE_EQ(f.source_age_ms, 1.);
  EXPECT_DOUBLE_EQ(f.camera_to_base.position[2], .7);
  EXPECT_EQ(f.rgb->width, 80u);
  EXPECT_EQ(f.depth->height, 60u);
  EXPECT_DOUBLE_EQ(f.k[0], 70.);
  EXPECT_DOUBLE_EQ(f.k[5], 30.);
  EXPECT_THROW(sample.prepare(pose, start + 499000000, 14, 80, 80), std::invalid_argument);
  info->k[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(observe(), std::invalid_argument);
  info->k[0] = 140.;
  depth->header.frame_id = "unregistered";
  EXPECT_THROW(observe(), std::invalid_argument);
  depth->header.frame_id = color->header.frame_id;
  pose.rotation.x = 0.;
  EXPECT_THROW(observe(), std::runtime_error);
  pose.rotation.x = 1.;
  color->data.pop_back();
  EXPECT_THROW(observe(), std::invalid_argument);
}

TEST(Capture, RejectsMalformedOptionalSettings) {
  const auto dir = ament_index_cpp::get_package_share_directory("rebotarm_native_core") + "/config/";
  const auto objects = dir + "object_detection.json";
  const auto pick = dir + "visual_pick.json";
  EXPECT_NO_THROW(check_config(objects, pick));
  const auto bad = std::filesystem::temp_directory_path() /
      ("rebotarm-config-" + std::to_string(Clock::now().time_since_epoch().count()) + ".json");
  { std::ofstream output(bad); output << R"({"max_extent_m":"invalid"})"; }
  EXPECT_THROW(check_config(bad, pick), std::invalid_argument);
  { std::ofstream output(bad); output << R"({"rgb_tracking":{"plane_verified":"true"}})"; }
  EXPECT_THROW(check_config(objects, bad), std::invalid_argument);
  std::filesystem::remove(bad);
}
}  // namespace
}  // namespace rebotarm_perception
