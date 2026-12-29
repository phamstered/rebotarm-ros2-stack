// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <unistd.h>
#include "microros_stm32h723_bridge/managed_gravity.hpp"

namespace gi = microros_stm32h723_bridge::gravity_identification;
namespace table = gi::table;
namespace
{
constexpr gi::ArmValues kOldThird{.45, -1.1, -.35, .30, -.25, .35};
constexpr gi::ArmValues kFieldStart{.050546, -.00248, -.028801, .024986, .016975, .021553};
constexpr gi::ArmRanges kHard{{
    {-2.8, 2.8}, {-3.14, 0}, {-3.14, 0}, {-1.87, 1.57}, {-1.57, 1.57}, {-3.14, 3.14}}};

TEST(GravityTable, ChecksMovingMeshesIncludingFullFingerTravelAndRejectsBadInput)
{
  const auto h = table::minimum(kOldThird);
  EXPECT_STREQ(h.link, "gripper_finger_right");
  EXPECT_NEAR(h.mm, -25.40322843, 1e-6);
  EXPECT_THROW(table::require_clearance(kOldThird, table::kLiveMm), std::runtime_error);
  EXPECT_NEAR(table::minimum(gi::kManagedHome).mm, 84.65, 1e-8);
  for (std::size_t j = 0; j < 6; ++j) {
    auto q = kFieldStart;
    q[j] = NAN;
    EXPECT_THROW(table::require_clearance(q, table::kLiveMm), std::runtime_error);
  }
}

TEST(GravityTable, StandardPresetCannotSilentlyChangeThePreviewedTargets)
{
  auto centers = gi::kCenters;
  auto amplitudes = gi::kAmplitudes;
  EXPECT_TRUE(gi::matches_table_preset(centers, amplitudes, false));
  centers[2] += .001;
  EXPECT_FALSE(gi::matches_table_preset(centers, amplitudes, false));
  amplitudes[1] -= .1;
  EXPECT_FALSE(gi::matches_table_preset(gi::kCenters, amplitudes, false));
  EXPECT_TRUE(gi::matches_table_preset(centers, amplitudes, true));
}

TEST(GravityTable, ChecksInteriorEvenWhenBothEndpointsClear)
{
  const gi::ArmValues a{0, -1.3, -.6, 1.2, 1.5, .4}, b{0, -.9, -.7, -.1, -1.5, 1.6};
  EXPECT_GE(table::minimum(a).mm, table::kPlanMm);
  EXPECT_GE(table::minimum(b).mm, table::kPlanMm);
  int visited = 0;
  EXPECT_THROW(gi::preflight_segment(a, b, &kHard, [&](const auto &) {++visited;}, 4),
    std::runtime_error);
  EXPECT_GT(visited, 0);
  const auto first = gi::gravity_poses(gi::kCenters, gi::kAmplitudes, nullptr)[0];
  const gi::ArmValues start{0, -1.6, -.6, 1.4, -1.5, -2.2};
  EXPECT_GE(table::minimum(start).mm, table::kPlanMm);
  EXPECT_THROW(gi::preflight_segment(start, first, &kHard, [](auto) {}), std::runtime_error);
  // Independent FK over the same outward-rounded boxes, also used as a
  // desktop cross-check. The lowest point is inside the segment.
  double lowest = INFINITY;
  for (int i = 0; i <= 511; ++i) {
    gi::ArmValues at;
    for (std::size_t j = 0; j < at.size(); ++j) {
      at[j] = start[j] + (first[j] - start[j]) * i / 511.;
    }
    lowest = std::min(lowest, table::minimum(at).mm);
  }
  EXPECT_NEAR(lowest, 35.44091054, 1e-6);
}

TEST(GravityTable, BothRevisedProfilesClearFromHomeAndRecordedStart)
{
  const auto ranges = gi::wide_ranges(kHard);
  for (bool wide : {false, true}) {
    const auto path = gi::gravity_poses(gi::kCenters, gi::kAmplitudes, wide ? &ranges : nullptr);
    ASSERT_EQ(path.size(), 12u);
    EXPECT_NEAR(path[0][2], wide ? -.9785 : -.35, 1e-6);
    EXPECT_NEAR(path[2][1], wide ? -.8785 : -1.1, 1e-6);
    EXPECT_NEAR(path[2][2], wide ? -1.8 : -.8, 1e-6);
    EXPECT_NEAR(path[2][3], wide ? -1 : .3, 1e-6);
    EXPECT_NEAR(path[3][2], wide ? -.9785 : -.8, 1e-6);
    for (auto from : {kFieldStart, gi::kManagedHome}) {
      for (const auto & to : path) {
        std::size_t count = 0;
        gi::preflight_segment(from, to, &kHard, [&](const auto & q) {
            EXPECT_GE(table::minimum(q).mm, 84.6);
            ++count;
          });
        EXPECT_GT(count, 1u);
        from = to;
      }
    }
  }
}

TEST(GravityTable, RequireKnownGeometryWithoutFreezingInertialCalibration)
{
  namespace fs = std::filesystem;
  const fs::path share(GAZEBO_SHARE);
  const auto path = share / "urdf/rebotarm.urdf";
  ASSERT_NO_THROW(table::verify_geometry(path, share));
  EXPECT_THROW(table::verify_geometry(path, share / "absent"), std::runtime_error);
  std::ifstream in(path);
  const std::string original((std::istreambuf_iterator<char>(in)), {});
  const auto tmp = fs::temp_directory_path() / ("gravity-geometry-" + std::to_string(getpid()));
  ASSERT_TRUE(fs::create_directory(tmp));
  const auto copy = tmp / "model.urdf";
  auto change = [&](const std::string & key, const std::string & value) {
      std::string xml = original;
      xml.replace(xml.find(key), key.size(), value);
      std::ofstream(copy) << xml;
    };
  change("0.0715\"", "0.0815\"");
  EXPECT_THROW(table::verify_geometry(copy, share), std::invalid_argument);
  change("0.15971\"", "0.25\"");
  EXPECT_THROW(table::verify_geometry(copy, share), std::invalid_argument);
  std::string altered = original;
  const std::string name = "meshes/gripper_left.STL";
  altered.replace(altered.rfind(name), name.size(), "meshes/gripper_right.STL");
  std::ofstream(copy) << altered;
  EXPECT_THROW(table::verify_geometry(copy, share), std::invalid_argument);
  const auto mass = original.find("value=\"", original.find("<mass")) + 7;
  std::ofstream(copy) << original.substr(0, mass) << "1.2345" << original.substr(original.find('"', mass));
  EXPECT_NO_THROW(table::verify_geometry(copy, share));
  fs::remove_all(tmp);
}

TEST(GravityTable, StandaloneVersionCannotFallBackToIgnoredPoseNames)
{
  EXPECT_EQ(gi::standalone_mode(9, {table::kTag, "0"}, "", 10), 0);
  EXPECT_EQ(gi::standalone_mode(9, {table::kTag, "2", "URDF_90", "x"}, "x", 10), 2);
  EXPECT_EQ(gi::standalone_mode(9, {table::kTag, "3"}, "", 20), 3);
  EXPECT_EQ(gi::standalone_mode(9, {table::kTag, "0"}, "", 10.001F), -1);
  EXPECT_EQ(gi::standalone_mode(0, {}, "", 10), -1);
  EXPECT_EQ(gi::standalone_mode(2, {"URDF_90", "x"}, "x", 10), -1);
  EXPECT_EQ(gi::standalone_mode(9, {"TABLE_Z0_V1", "0"}, "", 10), -1);
  EXPECT_EQ(gi::standalone_mode(9, {table::kTag, "0", "custom"}, "", 10), -1);
  EXPECT_EQ(gi::standalone_mode(9, {table::kTag, "2", "URDF_90", "x"}, "y", 10), -1);
  EXPECT_EQ(gi::standalone_mode(9, {table::kTag, "3"}, "", 10), -1);
}
}  // namespace
