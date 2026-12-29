// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>
#include <set>
#include "microros_stm32h723_bridge/gravity_regressor.hpp"
#include "microros_stm32h723_bridge/managed_gravity.hpp"
#include "microros_stm32h723_bridge/gravity_compensation.hpp"

namespace gi = microros_stm32h723_bridge::gravity_identification;
namespace
{
constexpr gi::ArmRanges kHard{{
    {-2.8, 2.8}, {-3.14, 0}, {-3.14, 0}, {-1.87, 1.57}, {-1.57, 1.57}, {-3.14, 3.14}}};
// Independent Pinocchio regressor from the locked B601, evaluated at 512 configurations.
constexpr gi::Parameters kReference{
  -.9062823055497072, -.004061656047007373, .5700505418969265, -.14917171123073253,
  .14227565372724296, -.023656709807696713, .07926433113523992, 7.32498328614171e-7,
  .002507798705737858, -.0007063730830572525};

TEST(GravityRegressor, FourLibrariesPredictIndependentPinocchioGravityAndRecoverChangedInertia)
{
  microros_stm32h723_bridge::GravityCompensation model;
  model.initialize(B601_MODEL, {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"});
  const auto limits = gi::wide_ranges(kHard);
  auto changed = kReference;
  changed[5] += .03;
  changed[8] -= .01;
  for (bool wide : {false, true}) {
    const auto * range = wide ? &limits : nullptr;
    const auto first = gi::gravity_poses(gi::kCenters, gi::kAmplitudes, range);
    for (auto count : {12u, 24u}) {
      const auto poses = gi::gravity_poses(gi::kCenters, gi::kAmplitudes, range, count);
      ASSERT_EQ(std::set<gi::ArmValues>(poses.begin(), poses.end()).size(), count);
      ASSERT_TRUE(std::equal(first.begin(), first.end(), poses.begin()));
      std::vector<gi::GravityPose> observations;
      auto from = gi::kManagedHome;
      for (const auto & q : poses) {
        gi::preflight_segment(from, q, nullptr, [](const auto &) {});
        from = q;
        const auto actual = model.compute({q.begin(), q.end()});
        const auto B = gi::regressor(q);
        const auto nominal = gi::predict(B, kReference);
        const auto measured = gi::predict(B, changed);
        for (int i = 0; i < 6; ++i) {EXPECT_NEAR(actual[i], nominal[i], 2e-6);}
        EXPECT_EQ(measured[0], 0.);
        auto & p = observations.emplace_back();
        for (size_t n = 0; n < observations.size() + 5; ++n) {p.add(q, measured, nominal);}
      }
      const auto solution = gi::solve_gravity(observations);
      const auto quality = gi::design_quality(poses);
      EXPECT_EQ(quality.rank, 10u);
      EXPECT_NEAR(quality.condition, solution.condition, 1e-8);
      EXPECT_NEAR(quality.worst_fold_condition, solution.worst_fold_condition, 1e-8);
      EXPECT_LT(solution.peak_held_out, 1e-10);
      EXPECT_LT(quality.worst_fold_condition, 100.);
      EXPECT_TRUE(solution.applicable);
      EXPECT_EQ(solution.rank, 10U);
      EXPECT_NEAR(solution.condition, wide ? (count == 12 ? 4.7985 : 4.3597) :
        (count == 12 ? 37.7088 : 21.9251), .001);
      EXPECT_LT(solution.validation_error, 1e-11);
      for (int j = 0; j < 10; ++j) {EXPECT_NEAR(solution.beta[j], changed[j], 1e-10);}
      observations[2].measured[2] += 18;
      const auto outlier = gi::solve_gravity(observations);
      EXPECT_FALSE(outlier.applicable);
      EXPECT_GT(outlier.peak_held_out, 1);
      EXPECT_GT(outlier.held_out[2], 1);
      EXPECT_NEAR(outlier.beta[0], changed[0], .01);
    }
  }
}

TEST(GravityRegressor, RejectsWeakInvalidAndIncompleteDataAndHoldsOutWholePoses)
{
  EXPECT_THROW(gi::gravity_poses(gi::kCenters, gi::kAmplitudes, nullptr, 13), std::invalid_argument);
  EXPECT_THROW(gi::design_quality(std::vector<gi::ArmValues>(12)), std::runtime_error);
  EXPECT_THROW(gi::design_quality(std::vector<gi::ArmValues>(24), 1), std::invalid_argument);
  std::vector<gi::GravityPose> observations(12);
  EXPECT_THROW(gi::solve_gravity(observations), std::invalid_argument);
  auto bad = gi::kCenters;
  bad[2] = NAN;
  EXPECT_THROW(observations[0].add({}, bad, {}), std::invalid_argument);
  for (auto & o : observations) {
    for (int k = 0; k < 5; ++k) {o.add(gi::kCenters, {}, {});}
  }
  EXPECT_THROW(gi::solve_gravity(observations), std::runtime_error);
  EXPECT_THROW(gi::solve_gravity(observations, 1), std::invalid_argument);
  observations.pop_back();
  EXPECT_THROW(gi::solve_gravity(observations), std::invalid_argument);
}
}  // namespace
