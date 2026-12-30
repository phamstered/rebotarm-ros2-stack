#include <gtest/gtest.h>

#include "microros_stm32h723_bridge/identification_stability.hpp"
#include "microros_stm32h723_bridge/managed_gravity.hpp"

namespace gi = microros_stm32h723_bridge::gravity_identification;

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

TEST(ManagedGravity, CubicVelocityBoundAndEndpoints)
{
  gi::ArmValues q{};
  const auto poses = gi::gravity_poses(gi::kCenters, gi::kAmplitudes, nullptr);
  ASSERT_EQ(12u, poses.size());
  for (const auto & target : poses) {
    for (const double limit : {.001, .07, .15, .151, .5, 1., 2.}) {
      const auto duration = gi::duration_ms(q, target, limit) / 1000.0;
      EXPECT_GE(duration, 1.0);
      EXPECT_LE(6. * gi::largest_delta(q, target) / (duration * duration), 2. + 1e-10);
      EXPECT_LE(1.5 * gi::largest_delta(q, target) / duration, limit + 1e-10);
    }
    q = target;
  }
  q.fill(1.);
  EXPECT_EQ(gi::duration_ms({}, q, .5), 3000);
  EXPECT_EQ(gi::duration_ms({}, q, 2.), 1733);
  EXPECT_THROW(gi::duration_ms(q, q, 2.0001), std::invalid_argument);
  EXPECT_THROW(gi::duration_ms(q, q, NAN), std::invalid_argument);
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

TEST(ManagedGravity, MeasuredAppliesOnlyToJ1J3AndReviewPersistsAcrossSamples)
{
  gi::PoseError e{{}, {}, .03, gi::Sampling::RelaxJ13};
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
  for (const auto & q : {std::pair{.408751, -.301175}, std::pair{.414474, -.299649}}) {
    auto measured = target;
    measured[0] = q.first;
    measured[2] = q.second;
    gi::PoseError strict{measured, target, .03};
    gi::PoseError relaxed{measured, target, .03, gi::Sampling::RelaxJ13};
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

TEST(ManagedGravity, MeasuredJ123BoundsBothSignsWithoutChangingTheOtherAxes)
{
  gi::PoseError e{{}, {}, .03, gi::Sampling::MeasuredJ123};
  const gi::ArmValues limits{.055, .040, .065, .030, .030, .030};
  EXPECT_EQ(e.limits(), limits);
  for (size_t j = 0; j < 6; ++j) {
    for (const double sign : {-1., 1.}) {
      e.measured = {};
      e.measured[j] = sign * limits[j];
      EXPECT_TRUE(e.within());
      EXPECT_EQ(e.review_mask(), j < 3 ? 1u << j : 0);
      e.measured[j] += sign * 1e-6;
      EXPECT_FALSE(e.within());
      gi::Capture waiting;
      EXPECT_FALSE(waiting.at_pose(e, 2, false));
      EXPECT_THROW(waiting.at_pose(e, 2, true), std::runtime_error);
      waiting.first = 1;
      EXPECT_THROW(waiting.at_pose(e, 2, false), std::runtime_error);
      e.measured[j] = NAN;
      EXPECT_THROW(e.maximum(), std::runtime_error);
    }
  }
  EXPECT_EQ(gi::review_note(4, 2), "第 5 姿 J2 超过 0.030 rad，待复核");
  EXPECT_EQ(gi::review_note(4, 7), "第 5 姿 J1、J2、J3 超过 0.030 rad，待复核");
}

TEST(ManagedGravity, RecordedThirdAndFifthHoldsStillRequireFreshStillSamples)
{
  const auto poses = gi::gravity_poses(gi::kCenters, gi::kAmplitudes, nullptr);
  for (const size_t index : {2u, 4u}) {
    gi::Reading r{};
    r.position = index == 2 ?
      gi::ArmValues{.40875149, -1.07862186, -.74444962, .27981186, -.24700546, .34008503} :
      gi::ArmValues{.40875149, -.33207417, -1.2155714, .27981186, .23594284, -.34161091};
    gi::PoseError err{r.position, poses[index], .03, gi::Sampling::RelaxJ13};
    gi::Capture cap;
    EXPECT_FALSE(cap.at_pose(err, index, false));
    EXPECT_THROW(cap.at_pose(err, index, true), std::runtime_error);
    err.sampling = gi::Sampling::MeasuredJ123;
    ASSERT_TRUE(cap.at_pose(err, index, false));
    EXPECT_EQ(err.review_mask(), index == 2 ? 5 : 7);
    EXPECT_TRUE(gi::ready_for_next(err, r.position, {}, .02, .01));
    auto shifted = r.position;
    shifted[1] += .011;
    EXPECT_FALSE(gi::ready_for_next(err, shifted, {}, .02, .01));
    for (int i = 0; i <= 260; ++i) {
      r.stamp = 1 + i * .01;
      r.velocity[2] = i < 10 ? .020001 : .007326;
      EXPECT_EQ(cap.append(r, .02, .01, 1.5, 1.), i == 260);
    }
    ASSERT_EQ(cap.samples.size(), 101u);
    EXPECT_EQ(cap.samples.front().position, r.position);
    r.stamp += .01;
    r.velocity[2] = .020001;
    EXPECT_THROW(cap.append(r, .02, .01, 1.5, 1.), std::runtime_error);
  }
}

TEST(ManagedGravity, QuietDiagnosticAndOptInPosVelPlateauDoNotAverageAcrossMotion)
{
  gi::Capture strict, short_window;
  gi::Reading r;
  const gi::ArmValues q{};
  bool complete = false;
  // J5 breaks every long quiet period while oscillating in a small region.
  for (int i = 0; i <= 750; ++i) {
    r.stamp = 10. + i * .01;
    r.velocity[4] = i % 75 < 6 ? .081 : .007;
    r.position[4] = i % 150 < 75 ? -.0019 : .0019;
    ASSERT_FALSE(strict.append(r, .02, .01, 1.5, 1.));
    if (!complete) {complete = short_window.append(r, .02, .002, .3, .2, &q);}
  }
  EXPECT_NEAR(strict.longest, .68, 1e-8);
  EXPECT_TRUE(strict.samples.empty());
  const auto why = strict.timeout_detail(2, 1.5, .02, .01, false);
  EXPECT_NE(why.find("第 3 姿"), std::string::npos);
  EXPECT_NE(why.find("J5 超速 61 帧"), std::string::npos);
  ASSERT_TRUE(complete);
  EXPECT_GE(short_window.first - 10., 2.3);
  EXPECT_GE(short_window.samples.size(), 20u);
  EXPECT_GE(short_window.last - short_window.first, .2);
  for (const auto & a : short_window.samples) {EXPECT_LE(std::abs(a.velocity[4]), .02);}
}

TEST(ManagedGravity, PlateauRequiresContinuityAndAnUnbrokenLowSpeedWindow)
{
  const gi::ArmValues q{};
  gi::Capture c;
  gi::Reading r;
  r.stamp = 5.;
  auto tick = [&]() {r.stamp += .01; return c.append(r, .02, .002, .30, .20, &q);};
  for (int i = 0; i < 200; ++i) {
    r.position[0] = i % 2 ? .003 : -.003;
    ASSERT_FALSE(tick());
  }
  EXPECT_FALSE(c.quiet_since);
  r.position[0] = .0051;
  ASSERT_FALSE(tick());
  r.position[0] = 0.;
  for (int i = 0; i < 195; ++i) {ASSERT_FALSE(tick());}
  r.stamp += .06;
  ASSERT_FALSE(tick());
  EXPECT_EQ(c.observation.gaps, 1u);
  for (int i = 0; i < 195; ++i) {ASSERT_FALSE(tick());}
  EXPECT_FALSE(c.quiet_since);
  r.velocity[3] = .101;
  ASSERT_FALSE(tick());
  r.velocity[3] = .01;
  for (int i = 0; i < 220; ++i) {ASSERT_FALSE(tick());}
  ASSERT_TRUE(c.quiet_since);
  EXPECT_FALSE(c.first);
  r.position[3] = .0021;
  ASSERT_FALSE(tick());
  EXPECT_FALSE(c.quiet_since);
  for (int i = 0; i < 36; ++i) {ASSERT_FALSE(tick());}
  ASSERT_TRUE(c.first);
  const auto count = c.samples.size();
  EXPECT_FALSE(c.append(r, .02, .002, .3, .2, &q));
  EXPECT_EQ(c.samples.size(), count);
  auto gap = c;
  r.velocity[4] = .02001;
  EXPECT_THROW(tick(), std::runtime_error);
  r.velocity[4] = 0.;
  r.stamp += .06;
  EXPECT_THROW(gap.append(r, .02, .002, .3, .2, &q), std::runtime_error);
}

TEST(ManagedGravity, J5BurstNearTheEndOfTheFirstTwoSecondsCannotEnterTheFit)
{
  gi::ArmValues target{};
  gi::Capture window;
  gi::Reading frame;
  bool complete = false;
  for (int i = 0; i <= 320; ++i) {
    frame.stamp = 3. + i * .01;
    // The wrist can appear quiet from 1.31 to 1.95 s, then reverse again.
    const bool burst = i == 130 || (i >= 196 && i < 244);
    frame.velocity[4] = burst ? .022 : .007;
    frame.position[4] = i < 196 ? -.0019 : .0019;
    complete = window.append(frame, .02, .002, .3, .2, &target);
    if (i < 244) {ASSERT_FALSE(window.first);}
    if (complete) {break;}
  }
  ASSERT_TRUE(complete);
  EXPECT_GE(window.first, 5.74);
  EXPECT_LE(window.last, 6.);
  for (const auto & s : window.samples) {EXPECT_LT(std::abs(s.velocity[4]), .02);}
}

TEST(ManagedGravity, PlateauRejectsSparseCapture)
{
  const gi::ArmValues q{};
  gi::Capture c;
  gi::Reading r;
  auto run = [&]() {
      for (int i = 0; i < 100; ++i) {
        r.stamp = 1. + .04 * i;
        if (c.append(r, .02, .002, .3, .2, &q)) {return;}
      }
    };
  EXPECT_THROW(run(), std::runtime_error);
  EXPECT_GE(c.samples.size(), 5u);
  EXPECT_LT(c.samples.size(), 10u);
}

TEST(IdentificationPreflight, RequiresSourceContinuityAndDisarmsOnTransientMotion)
{
  gi::StartCheck gate;
  gi::Reading r;
  r.source_ns = 1798646701606000000LL;
  r.velocity[5] = -.02;
  gate.observe(r);
  for (int i = 0; i < 6; ++i) {
    EXPECT_FALSE(gate.ready());
    r.source_ns += 50000000;
    gate.observe(r);
    gate.observe(r);
  }
  EXPECT_FALSE(gate.ready());
  EXPECT_STREQ(gate.reason, "history");
  EXPECT_EQ(gate.quiet_ms(), 300);
  for (int i = 0; i < 34; ++i) {
    EXPECT_FALSE(gate.ready());
    r.source_ns += 50000000;
    gate.observe(r);
  }
  ASSERT_TRUE(gate.ready());
  r.source_ns++;
  r.velocity[5] = -.020001;
  gate.observe(r);
  EXPECT_FALSE(gate.ready());
  EXPECT_EQ(gate.revision, 1u);
  EXPECT_EQ(gate.axis, 6u);
  EXPECT_STREQ(gate.reason, "speed");
  r.velocity[5] = .007326;
  for (int i = 0; i < 31; ++i) {
    r.source_ns += 10000000;
    gate.observe(r);
    EXPECT_EQ(gate.ready(), i == 30);
  }
  EXPECT_STREQ(gate.reason, "ready");
  r.source_ns += 50000001;
  gate.observe(r);
  EXPECT_FALSE(gate.ready());
  EXPECT_STREQ(gate.reason, "gap");
  r.source_ns--;
  gate.observe(r);
  EXPECT_EQ(gate.last, 0);
  EXPECT_FALSE(gate.ready());
  r.velocity[0] = NAN;
  gate.observe(r);
  EXPECT_EQ(gate.last, 0);
}

TEST(IdentificationPreflight, DetectsExcursionsAndRecoversAfterQuietHold)
{
  gi::StartCheck gate;
  gi::Reading r;
  const auto step = [&](double q, int n = 1) {
      r.position[5] = q;
      for (int i = 0; i < n; ++i) {
        r.source_ns += 10000000;
        gate.observe(r);
      }
    };
  step(0., 201);
  step(.002);
  EXPECT_TRUE(gate.ready());
  step(-.0001);
  EXPECT_FALSE(gate.ready());
  EXPECT_STREQ(gate.reason, "span");
  step(-.0001, 40);
  EXPECT_FALSE(gate.ready());
  EXPECT_STREQ(gate.reason, "observing");
  step(.003, 40);
  EXPECT_FALSE(gate.ready());
  EXPECT_STREQ(gate.reason, "observing");
  step(-.0001, 40);
  EXPECT_FALSE(gate.ready());
  EXPECT_STREQ(gate.reason, "oscillation");
  EXPECT_EQ(gate.axis, 6u);
  r.source_ns += 50000001;
  step(-.0001, 50);
  EXPECT_FALSE(gate.ready());
  step(-.0001, 150);  // 200 samples span 199 intervals after the gap.
  EXPECT_FALSE(gate.ready());
  EXPECT_STREQ(gate.reason, "history");
  EXPECT_EQ(gate.value, 10.);
  step(-.0001);
  EXPECT_TRUE(gate.ready());
  gate.reset();
  for (int k = 0; k < 200; ++k) {
    r.velocity[5] = k % 2 ? .021978 : -.021978;
    step(k % 2 ? .000381 : .0);
    EXPECT_STREQ(gate.reason, "speed");
  }
  r.velocity[5] = 0.;
  step(0., 31);
  EXPECT_TRUE(gate.ready());
}

TEST(IdentificationPreflight, RefreshesOnEveryLegButCountsOnlyAlternatingDirections)
{
  for (double sign : {-1., 1.}) {
    gi::StartCheck gate;
    gi::Reading r;
    const auto step = [&](double q, int n) {
        r.position[5] = sign * q;
        for (int i = 0; i < n; ++i) {
          r.source_ns += 10000000;
          gate.observe(r);
        }
      };
    step(0., 201);
    ASSERT_TRUE(gate.ready());
    step(.003, 40);
    step(.006, 40);
    step(.009, 1);
    EXPECT_STREQ(gate.reason, "observing");
    EXPECT_DOUBLE_EQ(gate.value, 2000.);
    step(.009, 229);
    EXPECT_FALSE(gate.ready());
    EXPECT_EQ(gate.quiet_ms(), 290);
    step(.009, 1);
    EXPECT_TRUE(gate.ready());

    // Allow an earlier hold to expire, then move again in the same direction.
    step(.012, 2);
    EXPECT_STREQ(gate.reason, "observing");
    EXPECT_DOUBLE_EQ(gate.value, 1990.);
    step(.009, 5);
    EXPECT_STREQ(gate.reason, "observing");
    step(.012, 100);
    EXPECT_STREQ(gate.reason, "oscillation");
    step(.015, 110);
    EXPECT_FALSE(gate.ready());
    EXPECT_STREQ(gate.reason, "observing");
    step(.015, 121);
    EXPECT_TRUE(gate.ready());
  }
}

TEST(IdentificationStability, UsesRealTimesAndOnlyTheAcceptedWindow)
{
  std::vector<gi::Reading> samples;
  for (const int ms : {0, 10, 20, 60, 100}) {
    auto & r = samples.emplace_back();
    r.source_ns = 1798646701606000000LL + ms * 1000000;
    r.measured.fill(-1.23456789);
    r.measured[2] = 1. - .002 * ms;
    r.velocity[2] = ms == 20 ? -.02 : 0.;
    r.position[2] = ms * .00001;
  }
  const auto q = gi::window_stability(samples);
  EXPECT_EQ(q.effort_std[0], 0.);
  EXPECT_EQ(q.effort_span[0], 0.);
  EXPECT_EQ(q.effort_slope[0], 0.);
  EXPECT_EQ(q.effort_half_delta[0], 0.);
  EXPECT_NEAR(q.position_span[2], .001, 1e-12);
  EXPECT_NEAR(q.velocity_peak[2], .02, 1e-12);
  EXPECT_NEAR(q.velocity_rms[2], .02 / std::sqrt(5.), 1e-12);
  EXPECT_NEAR(q.effort_span[2], .2, 1e-12);
  EXPECT_NEAR(q.effort_std[2], std::sqrt(.005504), 1e-12);
  EXPECT_NEAR(q.effort_slope[2], -2., 1e-12);
  EXPECT_NEAR(q.effort_half_delta[2], -.14, 1e-12);
  EXPECT_THROW(gi::window_stability({}), std::invalid_argument);
  samples[2].source_ns = samples[1].source_ns;
  EXPECT_THROW(gi::window_stability(samples), std::invalid_argument);
  samples[1].measured[0] = NAN;
  EXPECT_THROW(gi::window_stability(samples), std::invalid_argument);
}
