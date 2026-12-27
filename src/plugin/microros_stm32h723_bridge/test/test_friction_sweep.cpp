#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <set>

#include "microros_stm32h723_bridge/friction_sweep.hpp"

using microros_stm32h723_bridge::identification::friction_sweep;
using microros_stm32h723_bridge::identification::friction_direction;
using microros_stm32h723_bridge::identification::friction_sweep_directional;

TEST(FrictionSweep, RejectsInvalidAndNearLimitSeeds)
{
  EXPECT_THROW(friction_sweep(0.875, -1, 1), std::invalid_argument);
  EXPECT_THROW(friction_sweep(-0.875, -1, 1), std::invalid_argument);
  EXPECT_THROW(friction_sweep(0, 1, -1), std::invalid_argument);
  EXPECT_THROW(friction_sweep(std::numeric_limits<double>::quiet_NaN(), -1, 1), std::invalid_argument);
  EXPECT_THROW(friction_sweep(0, -1, std::numeric_limits<double>::infinity()), std::invalid_argument);
}

TEST(FrictionSweep, SymmetricPlateausWithBoundedRampsAndStationaryReturn)
{
  const auto path = friction_sweep(-0.5, -1, 1);
  ASSERT_EQ(path.size(), 25u);
  EXPECT_DOUBLE_EQ(path.front().position, -0.5);
  EXPECT_DOUBLE_EQ(path.back().position, -0.5);
  EXPECT_DOUBLE_EQ(path.front().velocity, 0);
  EXPECT_DOUBLE_EQ(path.back().velocity, 0);
  EXPECT_NEAR(path.back().time_s, 16.7, 1e-9);
  std::set<double> plateaus;
  for (size_t i = 1; i < path.size(); ++i) {
    const auto & a = path[i - 1];
    const auto & b = path[i];
    const double dt = b.time_s - a.time_s;
    ASSERT_GT(dt, 0);
    EXPECT_LE(std::abs(b.position + 0.5), 0.120001);
    EXPECT_LE(std::abs(b.velocity), 0.16);
    EXPECT_LE(std::abs(b.velocity - a.velocity) / dt, 0.400001);
    EXPECT_NEAR(b.position - a.position, (a.velocity + b.velocity) * dt / 2, 1e-9);
    if (a.velocity == b.velocity && a.velocity != 0 && (a.position < -0.5) != (b.position < -0.5)) {
      EXPECT_GE(dt, 1.0);
      plateaus.insert(a.velocity);
    }
  }
  EXPECT_EQ(plateaus, (std::set<double>{-0.16, -0.08, 0.08, 0.16}));
}

TEST(FrictionSweep, ChoosesAvailableDirectionIncludingBothGuardBoundaries)
{
  EXPECT_EQ(REBOTARM_HAS_DIRECTIONAL_FRICTION, 1);
  EXPECT_EQ(friction_direction(-0.01, -3.14, 0), -1);  // J2 and J3 HOME
  EXPECT_EQ(friction_direction(-0.033761, -3.14, 0), -1);
  EXPECT_EQ(friction_direction(-0.13, -3.14, 0), 0);
  EXPECT_EQ(friction_direction(std::nextafter(-0.13, 0.0), -3.14, 0), -1);
  EXPECT_EQ(friction_direction(0.01, 0, 3.14), 1);
  EXPECT_EQ(friction_direction(0.13, 0, 3.14), 0);
  EXPECT_EQ(friction_direction(std::nextafter(0.13, 0.0), 0, 3.14), 1);
  EXPECT_EQ(friction_direction(0.01, 0, 0.14), 1);
  EXPECT_EQ(friction_direction(-0.01, -0.14, 0), -1);
}

TEST(FrictionSweep, RejectsUnsafeStartsAndChangedOrUnknownDirection)
{
  for (double bad : {NAN, INFINITY, -INFINITY}) {
    EXPECT_THROW(friction_direction(bad, -1, 1), std::invalid_argument);
    EXPECT_THROW(friction_direction(0, bad, 1), std::invalid_argument);
    EXPECT_THROW(friction_direction(0, -1, bad), std::invalid_argument);
  }
  EXPECT_THROW(friction_direction(0, 1, -1), std::invalid_argument);
  EXPECT_THROW(friction_direction(0, 0, 0), std::invalid_argument);
  EXPECT_THROW(friction_direction(0, -0.12, 0.12), std::invalid_argument);
  EXPECT_THROW(friction_direction(std::nextafter(-0.01, 0.0), -3.14, 0), std::invalid_argument);
  EXPECT_THROW(friction_direction(std::nextafter(0.01, 0.0), 0, 3.14), std::invalid_argument);
  EXPECT_THROW(friction_sweep_directional(0.01, -3.14, 0, -1), std::invalid_argument);
  EXPECT_THROW(friction_sweep_directional(0, -3.14, 0, -1), std::invalid_argument);
  EXPECT_THROW(friction_sweep_directional(-0.01, -3.14, 0, 0), std::invalid_argument);
  EXPECT_THROW(friction_sweep_directional(-0.01, -3.14, 0, 1), std::invalid_argument);
  EXPECT_THROW(friction_sweep_directional(-0.5, -3.14, 0, -1), std::invalid_argument);
  EXPECT_THROW(friction_sweep_directional(0.01, 0, 3.14, 2), std::invalid_argument);
}

TEST(FrictionSweep, OriginalApiNeverSelectsOneSidedMotionAndCenteredPlanIsUnchanged)
{
  EXPECT_THROW(friction_sweep(-0.01, -3.14, 0), std::invalid_argument);
  const auto expected = friction_sweep(-0.5, -3.14, 0);
  const auto path = friction_sweep_directional(-0.5, -3.14, 0, 0);
  ASSERT_EQ(path.size(), expected.size());
  for (std::size_t i = 0; i < path.size(); ++i) {
    EXPECT_DOUBLE_EQ(path[i].time_s, expected[i].time_s);
    EXPECT_DOUBLE_EQ(path[i].position, expected[i].position);
    EXPECT_DOUBLE_EQ(path[i].velocity, expected[i].velocity);
  }
}

TEST(FrictionSweep, OneSidedPassesPairBothSpeedsTwiceAndStopAtMeasuredStart)
{
  for (int direction : {-1, 1}) {
    const double lower = direction < 0 ? -3.14 : 0;
    const double upper = direction < 0 ? 0 : 3.14;
    for (double distance : {0.01, 0.033761, 0.035287, 0.129}) {
      const double start = direction * distance;
      const auto path = friction_sweep_directional(start, lower, upper, direction);
      ASSERT_EQ(path.size(), 33u);
      EXPECT_DOUBLE_EQ(path.front().time_s, 0.5);
      EXPECT_NEAR(path.back().time_s, 15.1, 1e-9);
      for (std::size_t pass = 0; pass < 8; ++pass) {
        const std::size_t i = pass * 4;
        const bool outbound = pass % 2 == 0;
        const double end = start + direction * 0.12;
        const double speed = pass < 4 ? 0.08 : 0.16;
        const double velocity = (outbound ? direction : -direction) * speed;
        EXPECT_DOUBLE_EQ(path[i].position, outbound ? start : end);
        EXPECT_DOUBLE_EQ(path[i].velocity, 0);
        EXPECT_DOUBLE_EQ(path[i + 1].velocity, velocity);
        EXPECT_DOUBLE_EQ(path[i + 2].velocity, velocity);
        EXPECT_NEAR(path[i + 2].time_s - path[i + 1].time_s, 0.12 / speed - 0.4, 1e-9);
        EXPECT_DOUBLE_EQ(path[i + 3].position, outbound ? end : start);
        EXPECT_DOUBLE_EQ(path[i + 4].position, outbound ? end : start);
        EXPECT_DOUBLE_EQ(path[i + 3].velocity, 0);
        EXPECT_DOUBLE_EQ(path[i + 4].velocity, 0);
        EXPECT_NEAR(path[i + 4].time_s - path[i + 3].time_s, 0.3, 1e-9);
      }
      for (std::size_t i = 1; i < path.size(); ++i) {
        const auto & a = path[i - 1];
        const auto & b = path[i];
        const double dt = b.time_s - a.time_s;
        ASSERT_GT(dt, 0);
        EXPECT_GE(b.position, lower + 0.01);
        EXPECT_LE(b.position, upper - 0.01);
        EXPECT_LE(std::abs(b.velocity - a.velocity) / dt, 0.400001);
        // Monotone constant-acceleration Hermite segments have no internal overshoot.
        EXPECT_GE(a.velocity * b.velocity, 0);
        EXPECT_NEAR(b.position - a.position, (a.velocity + b.velocity) * dt / 2, 1e-9);
      }
    }
  }
}

using microros_stm32h723_bridge::identification::friction_sweep_wide;

TEST(FrictionSweep, WideRequiresConfirmedFiniteRangeAndBoundedStart)
{
  const std::string preview = "-900000:900000";
  EXPECT_EQ(REBOTARM_HAS_WIDE_IDENTIFICATION, 1);
  EXPECT_THROW(friction_sweep_wide(0, -1, 1, ""), std::invalid_argument);
  EXPECT_THROW(friction_sweep_wide(0, -1, 1, "-900000:899999"), std::invalid_argument);
  EXPECT_THROW(friction_sweep_wide(0, -1, 1, preview + " "), std::invalid_argument);
  EXPECT_THROW(friction_sweep_wide(0, -1, 1.1, preview), std::invalid_argument);
  EXPECT_THROW(friction_sweep_wide(0.91, -1, 1, preview), std::invalid_argument);
  EXPECT_THROW(friction_sweep_wide(-0.91, -1, 1, preview), std::invalid_argument);
  EXPECT_THROW(friction_sweep_wide(NAN, -1, 1, preview), std::invalid_argument);
  EXPECT_THROW(friction_sweep_wide(0, -1, INFINITY, preview), std::invalid_argument);
  EXPECT_THROW(friction_sweep_wide(0, -0.1, 0.1, "-90000:90000"), std::invalid_argument);
  EXPECT_THROW(friction_sweep_wide(0, 1, -1, preview), std::invalid_argument);
}

TEST(FrictionSweep, WideSweepsBothSpeedsAndReturnsWithoutOvershootingNearAnEndpoint)
{
  for (const double start : {-0.9, -0.899999, -0.7, 0.0, 0.9}) {
    const auto path = friction_sweep_wide(start, -1, 1, "-900000:900000");
    ASSERT_EQ(path.size(), start == -0.9 ? 17u : 25u);
    EXPECT_DOUBLE_EQ(path.front().position, start);
    EXPECT_DOUBLE_EQ(path.back().position, start);
    EXPECT_DOUBLE_EQ(path.back().velocity, 0);
    const std::size_t offset = start == -0.9 ? 0 : 4;
    const double directions[] = {0.08, -0.08, 0.16, -0.16};
    for (std::size_t pass = 0; pass < 4; ++pass) {
      const std::size_t begin = offset + pass * 4;
      EXPECT_DOUBLE_EQ(path[begin].position, pass % 2 == 0 ? -0.9 : 0.9);
      EXPECT_DOUBLE_EQ(path[begin + 1].velocity, directions[pass]);
      EXPECT_DOUBLE_EQ(path[begin + 2].velocity, directions[pass]);
      EXPECT_DOUBLE_EQ(path[begin + 4].position, pass % 2 == 0 ? 0.9 : -0.9);
    }
    for (std::size_t i = 1; i < path.size(); ++i) {
      const auto & a = path[i - 1];
      const auto & b = path[i];
      const double dt = b.time_s - a.time_s;
      ASSERT_GT(dt, 0);
      EXPECT_LE(std::abs(b.position), 0.9);
      EXPECT_LE(std::abs(b.velocity), 0.16);
      EXPECT_LE(std::abs(b.velocity - a.velocity) / dt, 0.400001);
      EXPECT_NEAR(b.position - a.position, (a.velocity + b.velocity) * dt / 2, 1e-9);
    }
  }
}

TEST(FrictionSweep, TripleProfileRespectsTheGuardAndPreview)
{
  using namespace microros_stm32h723_bridge::identification;
  EXPECT_EQ(REBOTARM_HAS_TRIPLE_FRICTION, 1);
  EXPECT_EQ(triple_friction_profile(-0.13, -3.14, 0), "triple_both");
  EXPECT_EQ(triple_friction_profile(-0.05, -3.14, 0), "triple_negative_offset");
  EXPECT_EQ(triple_friction_profile(-0.049999, -3.14, 0), "triple_negative");
  EXPECT_EQ(triple_friction_profile(0.05, 0, 3.14), "triple_positive_offset");
  EXPECT_EQ(triple_friction_profile(0.01, 0, 3.14), "triple_positive");
  EXPECT_THROW(triple_friction_profile(-0.009, -3.14, 0), std::invalid_argument);
  EXPECT_THROW(triple_friction_profile(0, -0.12, 0.12), std::invalid_argument);
  EXPECT_THROW(triple_friction_profile(NAN, -1, 1), std::invalid_argument);
  EXPECT_THROW(triple_friction_profile(0, -1, INFINITY), std::invalid_argument);
  EXPECT_THROW(friction_sweep_triple(-0.049, -3.14, 0, "triple_negative_offset"), std::invalid_argument);
  EXPECT_THROW(friction_sweep_triple(0, -1, 1, "triple_positive"), std::invalid_argument);
  EXPECT_THROW(friction_sweep_triple(0, -1, 1, "custom"), std::invalid_argument);
}

TEST(FrictionSweep, TripleSweepsUseFixedBidirectionalPlateausAndReturn)
{
  using namespace microros_stm32h723_bridge::identification;
  for (double start : {-0.99, -0.93, -0.5, -0.07, -0.01}) {
    const auto profile = triple_friction_profile(start, -1, 0);
    const auto path = friction_sweep_triple(start, -1, 0, profile);
    const bool both = start == -0.5;
    const bool offset = start == -0.93 || start == -0.07;
    const double sign = start < -0.5 ? 1.0 : -1.0;
    const size_t transitions = both || offset ? 4u : 0u;
    const size_t rounds = both ? 1u : 2u;
    ASSERT_EQ(path.size(), 1 + 2 * transitions + 3 * rounds * 8);
    EXPECT_LE(path.size(), 64u);
    EXPECT_DOUBLE_EQ(path.front().position, start);
    EXPECT_DOUBLE_EQ(path.front().time_s, 0.5);
    EXPECT_NEAR(path.back().time_s, both ? 20.92857143 : offset ? 33.67777778 : 24.26363636, 1e-7);
    EXPECT_DOUBLE_EQ(path.back().position, start);
    EXPECT_DOUBLE_EQ(path.back().velocity, 0);
    const double first = both ? start - 0.12 : offset ? start - sign * 0.04 : start;
    const double second = both ? start + 0.12 : start + sign * 0.12;
    EXPECT_DOUBLE_EQ(path[transitions].position, first);
    size_t k = transitions;
    const auto speeds = both ? std::vector<double>{0.08, 0.14, 0.20} :
      std::vector<double>{0.06, offset ? 0.09 : 0.11, 0.16};
    for (double v : speeds) {
      for (size_t round = 0; round < rounds; ++round) {
        for (double end : {second, first}) {
          const double velocity = std::copysign(v, end - path[k].position);
          EXPECT_DOUBLE_EQ(path[k + 1].velocity, velocity);
          EXPECT_DOUBLE_EQ(path[k + 2].velocity, velocity);
          EXPECT_GE(path[k + 2].time_s - path[k + 1].time_s, 0.35 - 1e-9);
          EXPECT_DOUBLE_EQ(path[k + 4].position, end);
          EXPECT_DOUBLE_EQ(path[k + 4].velocity, 0);
          k += 4;
        }
      }
    }
    for (size_t i = 1; i < path.size(); ++i) {
      const auto & a = path[i - 1];
      const auto & b = path[i];
      const double dt = b.time_s - a.time_s;
      EXPECT_GT(dt, 0);
      EXPECT_GE(b.position, -0.99);
      EXPECT_LE(b.position, -0.01);
      EXPECT_LE(std::abs(b.position - start), 0.120001);
      EXPECT_LE(std::abs(b.velocity), both ? 0.20 : 0.16);
      EXPECT_LE(std::abs(b.velocity - a.velocity) / dt, 0.500001);
      EXPECT_NEAR(b.position - a.position, (a.velocity + b.velocity) * dt / 2, 1e-9);
    }
  }
}
