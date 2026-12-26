#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <set>

#include "microros_stm32h723_bridge/friction_sweep.hpp"

using microros_stm32h723_bridge::identification::friction_sweep;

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
