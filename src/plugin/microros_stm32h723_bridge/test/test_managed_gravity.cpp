#include <gtest/gtest.h>

#include "microros_stm32h723_bridge/action/gravity_identification.hpp"
#include "microros_stm32h723_bridge/managed_gravity.hpp"

namespace gi = microros_stm32h723_bridge::gravity_identification;
using Goal = microros_stm32h723_bridge::action::GravityIdentification::Goal;

constexpr gi::ArmRanges kHard{{
    {-2.8, 2.8}, {-3.14, 0}, {-3.14, 0}, {-1.87, 1.57}, {-1.57, 1.57}, {-3.14, 3.14}}};
constexpr gi::ArmValues kMeasuredHome{-.0700, -.0105, -.0280, .0181, .0143, -.0158};

TEST(ManagedGravity, OnlyCompleteHomeOrAnOrdinaryInRangePostureCanStartWide)
{
  const auto wide = gi::wide_ranges(kHard);
  EXPECT_EQ(gi::kManagedHome, (gi::ArmValues{0, -.01, -.01, 0, 0, 0}));
  for (std::size_t j = 0; j < gi::kArmDof; ++j) {
    for (const double sign : {-1., 1.}) {
      auto q = gi::kManagedHome;
      q[j] += sign * .1;
      EXPECT_NO_THROW(gi::require_home_start(q));
      if (gi::inside(q, kHard)) {
        EXPECT_TRUE(gi::inside(q, gi::wide_start_limits(q, kHard, wide)));
      } else {
        EXPECT_THROW(gi::wide_start_limits(q, kHard, wide), std::invalid_argument);
      }
      q[j] += sign * .000001;
      EXPECT_THROW(gi::wide_start_limits(q, kHard, wide), std::invalid_argument);
    }
  }
  for (auto q : {gi::ArmValues{0, -.01, -.8, 0, 0, 0}, gi::ArmValues{0, -.14, -.14, 0, 0, 0},
    gi::ArmValues{0, .000001, -.01, 0, 0, 0}, gi::ArmValues{0, -.01, -.01, 0, NAN, 0}})
  {
    EXPECT_THROW(gi::wide_start_limits(q, kHard, wide), std::invalid_argument);
  }
  const auto ordinary = gi::wide_start_limits(gi::kCenters, kHard, wide);
  EXPECT_EQ(gi::preview(ordinary), gi::preview(wide));
  auto custom = kHard;
  custom[1].upper = -.02;
  auto q = kMeasuredHome;
  q[1] = -.03;
  EXPECT_THROW(gi::wide_start_limits(q, custom, gi::wide_ranges(custom)), std::invalid_argument);
}

TEST(ManagedGravity, HomeEntryStartsAtFeedbackAndClosesPerAxisBeforeSampling)
{
  const auto wide = gi::wide_ranges(kHard);
  auto limits = gi::wide_start_limits(kMeasuredHome, kHard, wide);
  EXPECT_FALSE(gi::inside(kMeasuredHome, wide));
  EXPECT_DOUBLE_EQ(limits[0].upper, wide[0].upper);
  EXPECT_DOUBLE_EQ(limits[1].lower, wide[1].lower);
  auto q = kMeasuredHome;
  q[1] += .0004;
  EXPECT_TRUE(gi::in_wide_approach(q, wide, limits));
  q[1] = kMeasuredHome[1] + .003001;
  EXPECT_FALSE(gi::in_wide_approach(q, wide, limits));
  q[1] = -.0001;
  EXPECT_DOUBLE_EQ(gi::wide_start_limits(q, kHard, wide)[1].upper, 0.);
  const auto poses = gi::gravity_poses(gi::kCenters, gi::kAmplitudes, &wide);
  ASSERT_EQ(poses.size(), 12u);
  for (const auto & pose : poses) {EXPECT_TRUE(gi::inside(pose, wide));}
  auto feedback = limits;
  std::vector<gi::ArmValues> path;
  gi::preflight_segment(kMeasuredHome, poses.front(), &limits, [&](const auto & sample) {
      EXPECT_TRUE(gi::inside(sample, kHard));
      EXPECT_TRUE(gi::in_wide_approach(sample, wide, feedback));
      path.push_back(sample);
    });
  ASSERT_GT(path.size(), 2u);
  EXPECT_EQ(path.front(), kMeasuredHome);
  EXPECT_EQ(path.back(), poses.front());
  EXPECT_EQ(gi::preview(feedback), gi::preview(wide));
  EXPECT_FALSE(gi::in_wide_approach(kMeasuredHome, wide, feedback));
  q = kMeasuredHome;
  q[1] = wide[1].upper;
  EXPECT_TRUE(gi::in_wide_approach(q, wide, limits));
  q[1] += .000001;
  EXPECT_FALSE(gi::in_wide_approach(q, wide, limits));
  EXPECT_THROW(gi::preflight_segment(kMeasuredHome, poses[0], &wide, [](auto) {}),
    std::invalid_argument);
}

TEST(ManagedGravity, RequiresBoundManagedRouteAndConfirmedStart)
{
  Goal goal;
  goal.mode = gi::kManaged;
  goal.joint_mask = 30;
  goal.pose_set_id = {"STANDARD_12_V2", "1,-2,3,-4,5,0", "TABLE_Z0_V2"};
  goal.lock_gripper = true;
  goal.settle_time_s = .5;
  goal.capture_window_s = .5;
  goal.max_effort_nm = 10;
  goal.max_velocity_rad_s = .15;
  goal.command_timeout_ms = 100;
  EXPECT_TRUE(gi::valid_managed_goal(goal, "wide"));
  auto old = goal;
  old.pose_set_id.pop_back();
  EXPECT_FALSE(gi::valid_managed_goal(old, "wide"));
  old.pose_set_id.push_back("TABLE_Z0_V1");
  EXPECT_FALSE(gi::valid_managed_goal(old, "wide"));
  const auto start = gi::confirmed_start(goal.pose_set_id[1]);
  ASSERT_TRUE(start);
  EXPECT_DOUBLE_EQ((*start)[1], -.000002);
  for (const auto bad : {"", "0,0,0,0,0", "0,0,0,0,0,0,1", "1,0,0,0,0,3.1",
    "-0,0,0,0,0,0", "0,0,0,0,0,0x", "0,0,0,0,0,+2", "99999999999,0,0,0,0,0"})
  {
    EXPECT_FALSE(gi::confirmed_start(bad)) << bad;
  }
  for (int mode : {0, 1, 2, 3, 5, 6}) {
    goal.mode = mode;
    EXPECT_FALSE(gi::valid_managed_goal(goal, "wide"));
  }
  goal.mode = gi::kManagedWide;
  goal.pose_set_id[0] = "wide";
  EXPECT_TRUE(gi::valid_managed_goal(goal, "wide"));
  EXPECT_FALSE(gi::valid_managed_goal(goal, "other"));
  for (int fault = 0; fault < 11; ++fault) {
    auto invalid = goal;
    switch (fault) {
      case 0: invalid.hot_reload = true; break;
      case 1: invalid.write_yaml = true; break;
      case 2: invalid.lock_gripper = false; break;
      case 3: invalid.capture_window_s = .09; break;
      case 4: invalid.joint_mask = 0; break;
      case 5: invalid.joint_mask = 65; break;
      case 6: invalid.max_velocity_rad_s = .16; break;
      case 7: invalid.max_effort_nm = 29; break;
      case 8: invalid.max_velocity_rad_s = NAN; break;
      case 9: invalid.command_timeout_ms = INFINITY; break;
      case 10: invalid.settle_time_s = 61; break;
    }
    EXPECT_FALSE(gi::valid_managed_goal(invalid, "wide")) << fault;
  }
}

TEST(ManagedGravity, CubicVelocityBoundAndEndpoints)
{
  gi::ArmValues q{};
  const auto poses = gi::gravity_poses(gi::kCenters, gi::kAmplitudes, nullptr);
  ASSERT_EQ(12u, poses.size());
  for (const auto & target : poses) {
    for (const double limit : {.001, .07, .15}) {
      const auto duration = gi::duration_ms(q, target, limit) / 1000.0;
      EXPECT_GE(duration, 1.0);
      EXPECT_LE(1.5 * gi::largest_delta(q, target) / duration, limit + 1e-10);
    }
    q = target;
  }
  EXPECT_THROW(gi::duration_ms(q, q, 0), std::invalid_argument);
}

TEST(ManagedGravity, RejectsMissingMotionAndReusedOrDiscontinuousFrames)
{
  gi::Capture capture;
  gi::Reading r;
  const auto add = [&](double t) {r.stamp = t; return capture.append(r, .02, .01, .1, .1);};
  EXPECT_FALSE(add(1));
  r.velocity[1] = .03;
  EXPECT_FALSE(add(1.1));
  r.velocity[1] = 0;
  EXPECT_FALSE(add(1.2));
  EXPECT_TRUE(capture.samples.empty());
  EXPECT_FALSE(add(1.31));
  for (int i = 0; i < 10; ++i) {EXPECT_FALSE(add(1.31));}
  ASSERT_EQ(1u, capture.samples.size());
  r.position[2] += .011;
  EXPECT_THROW(add(1.32), std::runtime_error);
  EXPECT_THROW(add(1.30), std::runtime_error);
  EXPECT_THROW(add(1.8), std::runtime_error);
  capture = {};
  EXPECT_FALSE(add(2.));
  EXPECT_FALSE(add(2.11));
  EXPECT_THROW(add(2.22), std::runtime_error);
}

TEST(ManagedGravity, WaitingForPositionNeverEarnsSettlingOrResetsAnActiveCapture)
{
  gi::ArmValues target{};
  gi::Reading r;
  r.stamp = 1;
  gi::Capture capture;
  const auto check = [&](double q, bool expired = false) {
      r.position[3] = q;
      return capture.at_pose({r.position, target, .03}, 0, expired);
    };
  EXPECT_TRUE(check(.03));
  EXPECT_FALSE(capture.append(r, .02, .01, .25, .2));
  for (const auto q : {.030001, -.05, .1}) {
    EXPECT_FALSE(check(q));
    EXPECT_TRUE(capture.samples.empty());
    EXPECT_EQ(capture.quiet_since, 0.);
  }
  EXPECT_THROW(check(.100001), std::runtime_error);
  EXPECT_THROW(check(.05, true), std::runtime_error);
  EXPECT_THROW(check(0., true), std::runtime_error);
  capture = {};
  EXPECT_TRUE(check(-.03));
  r.stamp = 1.8;
  EXPECT_FALSE(capture.append(r, .02, .01, .25, .2));
  r.stamp = 2.0;
  EXPECT_FALSE(capture.append(r, .02, .01, .25, .2));
  EXPECT_TRUE(capture.samples.empty());
  r.stamp = 2.06;
  EXPECT_FALSE(capture.append(r, .02, .01, .25, .2));
  ASSERT_EQ(1u, capture.samples.size());
  EXPECT_THROW(check(-.030001), std::runtime_error);
  EXPECT_EQ(1u, capture.samples.size());
}

TEST(ManagedGravity, ArrivalReportsEveryOutOfBandJointAndOneBasedPose)
{
  const auto poses = gi::gravity_poses(gi::kCenters, gi::kAmplitudes, nullptr);
  auto measured = poses.front();
  measured[0] += .042;
  measured[5] -= .05;
  gi::PoseError error{measured, poses.front(), .03};
  EXPECT_NEAR(error.maximum(), .05, 1e-9);
  EXPECT_EQ(error.detail(0),
    "第 1 姿，采样容差 0.030000 rad\n"
    "J1 目标 0.450000，实测 0.492000，偏差 0.042000 rad\n"
    "J6 目标 0.350000，实测 0.300000，偏差 0.050000 rad");
  error.measured[2] = NAN;
  EXPECT_THROW(error.maximum(), std::runtime_error);
}

TEST(ManagedGravity, RegressesOnlyIndependentPoseMedians)
{
  gi::Observations obs;
  for (int n = 0; n < 12; ++n) {
    gi::Capture capture;
    gi::Reading r;
    r.model.fill(n * .2);
    r.measured.fill(n * .24 - .3);
    for (int i = 0; i <= 12; ++i) {
      r.stamp = 10 + i * .02;
      if (i == 12) {r.measured[1] = 20;}
      const bool done = capture.append(r, .02, .01, .11, .11);
      EXPECT_EQ(i == 12, done);
    }
    obs.add_pose(capture);
  }
  const auto fit = obs.fit(30, .15);
  ASSERT_TRUE(fit.success);
  EXPECT_NEAR(1.2, fit.gravity_scales[1], 1e-8);
  EXPECT_NEAR(-.3, fit.torque_biases_nm[1], 1e-8);
  EXPECT_EQ(1., fit.gravity_scales[0]);
  EXPECT_EQ(0., fit.torque_biases_nm[5]);
}

TEST(ManagedGravity, DriveAndMeasuredPoliciesRequireExplicitRouting)
{
  Goal goal;
  goal.joint_mask = 30;
  goal.pose_set_id = {"STANDARD_12_J13_V2", "0,0,0,0,0,0", "TABLE_Z0_V2"};
  goal.lock_gripper = true;
  goal.settle_time_s = 1.5;
  goal.capture_window_s = 1;
  goal.max_effort_nm = 10;
  goal.max_velocity_rad_s = .15;
  goal.command_timeout_ms = 100;
  for (int mode = 0; mode <= 255; ++mode) {
    goal.mode = mode;
    goal.pose_set_id[0] = "STANDARD_12_J13_V2";
    EXPECT_EQ(gi::valid_managed_goal(goal, "wide"), mode == 6);
    EXPECT_FALSE(gi::valid_managed_goal(goal, "wide", true));
    EXPECT_FALSE(gi::valid_managed_goal(goal, "wide", false, .02));
    goal.pose_set_id[0] = "STANDARD_12_V2";
    EXPECT_EQ(gi::valid_managed_goal(goal, "wide"), mode == 4);
    EXPECT_FALSE(gi::valid_managed_goal(goal, "wide", true));
    EXPECT_FALSE(gi::valid_managed_goal(goal, "wide", true, .03, .149));
    EXPECT_FALSE(gi::valid_managed_goal(goal, "wide", true, .03, NAN));
    EXPECT_EQ(gi::valid_managed_goal(goal, "wide", true, .03, .15), mode == 7);
    goal.pose_set_id[0] = "wide";
    EXPECT_EQ(gi::valid_managed_goal(goal, "wide"), mode == 5);
    EXPECT_FALSE(gi::valid_managed_goal(goal, "wide", true, .03, .1));
    EXPECT_EQ(gi::valid_managed_goal(goal, "wide", true, .03, .2), mode == 8);
    EXPECT_FALSE(gi::valid_managed_goal(goal, "different", true, .03, .2));
  }
}

TEST(ManagedGravity, MeasuredAppliesOnlyToJ1J3AndReviewPersistsAcrossSamples)
{
  gi::PoseError e{{}, {}, .03, true};
  for (size_t i = 0; i < 6; ++i) {
    const bool selected = i == 0 || i == 2;
    e.measured.fill(0);
    e.measured[i] = -.03;
    EXPECT_EQ(e.review_mask(), 0);
    EXPECT_TRUE(e.within());
    e.measured[i] = .030001;
    EXPECT_EQ(e.within(), selected);
    EXPECT_EQ(e.review_mask(), selected ? (1u << i) : 0);
    e.measured[i] = -.055;
    EXPECT_EQ(e.within(), selected);
    e.measured[i] = .055001;
    EXPECT_FALSE(e.within());
    e.measured[i] = NAN;
    EXPECT_FALSE(e.within());
  }
  const auto target = gi::gravity_poses(gi::kCenters, gi::kAmplitudes, nullptr).front();
  for (const auto q : {std::pair{.408751, -.301175}, std::pair{.414474, -.299649}}) {
    auto measured = target;
    measured[0] = q.first;
    measured[2] = q.second;
    gi::PoseError strict{measured, target, .03};
    gi::PoseError relaxed{measured, target, .03, true};
    gi::Capture capture;
    EXPECT_FALSE(capture.at_pose(strict, 0, false));
    EXPECT_TRUE(capture.at_pose(relaxed, 0, false));
    EXPECT_EQ(relaxed.review_mask(), 5);
    EXPECT_EQ(gi::review_note(0, 5), "第 1 姿 J1、J3 超过 0.030 rad，待复核");
    EXPECT_TRUE(gi::ready_for_next(relaxed, measured, {}, .02, .01));
    EXPECT_FALSE(gi::ready_for_next(strict, measured, {}, .02, .01));
    auto velocity = gi::ArmValues{};
    velocity[4] = .020001;
    EXPECT_FALSE(gi::ready_for_next(relaxed, measured, velocity, .02, .01));
    relaxed.measured[0] += .011;  // Closer to target but no longer at the captured position.
    EXPECT_TRUE(relaxed.within());
    EXPECT_FALSE(gi::ready_for_next(relaxed, measured, {}, .02, .01));
    capture.first = 1;
    relaxed.measured[2] = target[2] + .055001;
    EXPECT_THROW(capture.at_pose(relaxed, 0, false), std::runtime_error);
    capture = {};
    relaxed.measured[2] = target[2] + .100001;
    EXPECT_THROW(capture.at_pose(relaxed, 0, false), std::runtime_error);
  }
}
