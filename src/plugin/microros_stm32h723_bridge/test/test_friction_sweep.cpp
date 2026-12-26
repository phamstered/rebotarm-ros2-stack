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
