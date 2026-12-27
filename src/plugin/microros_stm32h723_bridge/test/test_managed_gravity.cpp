#include <gtest/gtest.h>

#include "microros_stm32h723_bridge/action/gravity_identification.hpp"
#include "microros_stm32h723_bridge/managed_gravity.hpp"

namespace gi = microros_stm32h723_bridge::gravity_identification;
using Goal = microros_stm32h723_bridge::action::GravityIdentification::Goal;

TEST(ManagedGravity, RequiresBoundManagedRouteAndConfirmedStart)
{
  Goal goal;
  goal.mode = gi::kManaged;
  goal.joint_mask = 30;
  goal.pose_set_id = {"STANDARD_12_V1", "1,-2,3,-4,5,0"};
  goal.lock_gripper = true;
  goal.settle_time_s = .5;
  goal.capture_window_s = .5;
  goal.max_effort_nm = 10;
  goal.max_velocity_rad_s = .15;
  goal.command_timeout_ms = 100;
  EXPECT_TRUE(gi::valid_managed_goal(goal, "wide"));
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
