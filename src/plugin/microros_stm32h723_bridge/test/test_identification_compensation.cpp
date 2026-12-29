// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <limits>

#include "microros_stm32h723_bridge/identification_compensation.hpp"

namespace bridge = microros_stm32h723_bridge;

TEST(IdentificationCompensation, ChecksSizesNumbersAndGuards)
{
  bridge::CompensationGains gains{std::vector<double>(10, .5), true, {.25, .2}, {.1, .3}, {true, false}};
  EXPECT_TRUE(gains.valid(2));
  EXPECT_FALSE(gains.valid(1));
  auto expected = std::vector<double>(11, .5);
  expected[0] = 1;
  EXPECT_TRUE(gains.matches_gravity(expected));
  expected[5] += .001;
  EXPECT_FALSE(gains.matches_gravity(expected));
  gains.beta[0] = NAN;
  EXPECT_FALSE(gains.valid(2));
  gains.beta[0] = -.1;
  EXPECT_TRUE(gains.valid(2));
  gains.beta.pop_back();
  EXPECT_FALSE(gains.valid(2));
  gains.beta.push_back(.2);
  EXPECT_FALSE(gains.matches_gravity({1., .5, 0., .1}));
  EXPECT_FALSE(gains.matches_gravity({}));
  EXPECT_TRUE(gains.matches_friction({.25, .2, .1, .3, 1., 0.}));
  EXPECT_FALSE(gains.matches_friction({.25, .2, .1, .3, 0., 0.}));
  EXPECT_FALSE(gains.matches_friction({.25, .2, .1, .3, 1.}));
  for (auto * field : {&gains.coulomb, &gains.viscous}) {
    const auto saved = *field;
    for (double bad : {-1., std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::quiet_NaN()})
    {
      field->at(1) = bad;
      EXPECT_FALSE(gains.valid(2));
    }
    field->clear();
    EXPECT_FALSE(gains.valid(2));
    *field = saved;
  }
  gains.enabled.pop_back();
  EXPECT_FALSE(gains.valid(2));
}

TEST(IdentificationCompensation, MeasuredVelocityDeadbandSignAndBothCaps)
{
  bridge::CompensationGains gains{std::vector<double>(10, 0.), false, {.1}, {.5}, {false}};
  auto effort = [&](double v, double limit = 6.3) {
      return bridge::compensation_effort(gains, 0, .9, v, limit).value();
    };
  EXPECT_DOUBLE_EQ(effort(.1), .9);
  gains.enabled[0] = true;
  for (double speed : {-.02, 0., .02}) {
    EXPECT_DOUBLE_EQ(effort(speed), .9);
  }
  EXPECT_NEAR(effort(.05), .9 + .5 * (.1 + .5 * .05), 1e-12);
  EXPECT_NEAR(effort(-.05), .9 - .5 * (.1 + .5 * .05), 1e-12);
  EXPECT_NEAR(effort(.08), 1.04, 1e-12);
  EXPECT_NEAR(effort(.1), 1.05, 1e-12);
  EXPECT_NEAR(effort(1.), 1.2, 1e-12);
  EXPECT_NEAR(effort(-1.), .6, 1e-12);
  EXPECT_DOUBLE_EQ(effort(1., 1.), 1.);
  EXPECT_DOUBLE_EQ(effort(1., 0.), 0.);
  EXPECT_FALSE(bridge::compensation_effort(gains, 0, 1., NAN, 1.));
  EXPECT_FALSE(bridge::compensation_effort(gains, 0, INFINITY, 0., 1.));
  EXPECT_FALSE(bridge::compensation_effort(gains, 0, 1., 0., -1.));
  gains.viscous[0] = std::numeric_limits<double>::max();
  EXPECT_FALSE(bridge::compensation_effort(gains, 0, 1., 2., 1.));
}
