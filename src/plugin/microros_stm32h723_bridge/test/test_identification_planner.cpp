// SPDX-License-Identifier: MIT
#include "microros_stm32h723_bridge/friction_regression.hpp"
#include "microros_stm32h723_bridge/identification_task.hpp"
#include <chrono>
#include <future>
#include <gtest/gtest.h>
#include "microros_stm32h723_bridge/identification_planner.hpp"

namespace id = microros_stm32h723_bridge::identification;
namespace gi = microros_stm32h723_bridge::gravity_identification;
namespace
{
TEST(IdentificationPlanner, ValidatesBothTrajectoriesAtAllKnotsAndBetweenThem)
{
  id::Planner planner(B601_MODEL, B601_CONFIG);
  for (const bool wide : {false, true}) {
    auto previous = gi::kManagedHome;
    const auto poses = gi::gravity_poses(gi::kCenters, gi::kAmplitudes,
      wide ? &planner.wide : nullptr, 24);
    size_t i = 0;
    for (const auto & q : poses) {
      ++i;
      SCOPED_TRACE(std::to_string(wide) + " - " + std::to_string(i));
      const auto leg = planner.gravity(previous, q, .02, wide, i == 1, .15, 10, i);
      ASSERT_EQ(leg.knots.size(), 2u);
      EXPECT_GE(leg.clearance, 80);
      EXPECT_LE(leg.peak_effort, 10);
      EXPECT_EQ(leg.knots.front().q, previous);
      EXPECT_EQ(leg.knots.back().q, q);
      EXPECT_GE(leg.knots.back().seconds, gi::largest_delta(previous, q) * 10 - 1.e-8);
      previous = q;
    }
  }
  const auto q = gi::kCenters;
  for (const auto & mode : {"standard", "triple"}) {
    const auto sweep = planner.friction(q, .02, 2, mode, 10);
    EXPECT_GE(sweep.clearance, 80);
    EXPECT_EQ(sweep.knots.back().q, q);
    EXPECT_GE(sweep.knots.size(), 10u);
  }
  const gi::ArmValues unsafe{.45, -1.1, -.35, .30, -.25, .35};
  EXPECT_THROW(planner.gravity(q, unsafe, .02, false, true, .15, 10, 1), std::runtime_error);
  EXPECT_THROW(planner.friction(q, .02, 0, "invalid", 10), std::invalid_argument);
  EXPECT_THROW(planner.friction(q, .1, 0, "triple", 10), std::invalid_argument);
  EXPECT_THROW(planner.friction(q, .02, 2, "triple", 1), std::runtime_error);
  const gi::ArmValues third{.40875149, -1.07862186, -.74444962, .27981186, -.24700546, .34008503};
  EXPECT_GE(planner.check_sample(third, .02, 3), 80);
  EXPECT_THROW(planner.check_sample(unsafe, .02, 3), std::runtime_error);
  EXPECT_THROW(planner.check_sample(third, NAN, 3), std::invalid_argument);
  auto invalid = third;
  invalid[2] = .1;
  EXPECT_THROW(planner.check_sample(invalid, .02, 3), std::invalid_argument);
  moveit_msgs::msg::PlanningScene world;
  auto & obstacle = world.world.collision_objects.emplace_back();
  obstacle.id = "blocking";
  obstacle.header.frame_id = "base_link";
  auto & box = obstacle.primitives.emplace_back();
  box.type = box.BOX;
  box.dimensions = {3, 3, 2};
  obstacle.primitive_poses.emplace_back().orientation.w = 1;
  planner.scene(world);
  EXPECT_THROW(planner.check_sample(third, .02, 3), std::runtime_error);
  EXPECT_THROW(planner.friction(q, .02, 2, "triple", 10), std::runtime_error);
  EXPECT_THROW(planner.gravity(q, gi::kManagedHome, .02, false, true, .15, 10, 1), std::runtime_error);
}
}  // namespace

TEST(IdentificationPlanner, WorkerRefreshesWholeSnapshotsWithinTheReferenceWatchdog)
{
  using Scene = moveit_msgs::msg::PlanningScene;
  id::Planner planner(B601_MODEL, B601_CONFIG);
  const auto q = gi::kCenters;
  const auto leg = [&]() {
      return planner.gravity(q, gi::kManagedHome, .02, false, true, .15, 10, 1);
    };
  // Preview runs on the executor. Each accepted goal starts a new worker
  // with a cold per-thread collision geometry cache.
  planner.scene(Scene{});
  ASSERT_NO_THROW(leg());
  Scene world;
  auto & object = world.world.collision_objects.emplace_back();
  object.id = "fixture";
  object.header.frame_id = "base_link";
  auto & box = object.primitives.emplace_back();
  box.type = box.BOX;
  box.dimensions = {3., 3., 2.};
  auto & pose = object.primitive_poses.emplace_back();
  pose.orientation.w = 1.;
  pose.position.x = 4.;
  for (const auto & snapshot : {Scene{}, world}) {
    auto worker = std::async(std::launch::async, [&]() {
        const auto start = std::chrono::steady_clock::now();
        planner.scene(snapshot);
        leg();
        return std::chrono::steady_clock::now() - start;
      });
    const auto elapsed = std::chrono::duration<double>(worker.get()).count();
    EXPECT_LT(elapsed, 2.0) << "seconds for the first leg with " <<
      snapshot.world.collision_objects.size() << " external objects";
  }

  pose.position.x = 0.;
  planner.scene(world);
  EXPECT_THROW(leg(), std::runtime_error);
  pose.position.x = 4.;
  auto invalid = world;
  auto & removal = invalid.world.collision_objects.emplace_back();
  removal.operation = removal.REMOVE;
  EXPECT_THROW(planner.scene(invalid), std::runtime_error);
  EXPECT_THROW(leg(), std::runtime_error);  // No partial import of the clear snapshot.
  planner.scene(world);
  EXPECT_NO_THROW(leg());
  pose.position.x = 0.;
  planner.scene(world);
  EXPECT_THROW(leg(), std::runtime_error);
  planner.scene(Scene{});
  EXPECT_NO_THROW(leg());
  EXPECT_NO_THROW(planner.friction(q, .02, 2, "triple", 10));
  const gi::ArmValues unsafe{.45, -1.1, -.35, .30, -.25, .35};
  EXPECT_THROW(planner.gravity(q, unsafe, .02, false, true, .15, 10, 1), std::runtime_error);

  Scene attached;
  attached.robot_state.attached_collision_objects.emplace_back();
  EXPECT_THROW(planner.scene(attached), std::runtime_error);
  Scene octomap;
  octomap.world.octomap.octomap.data.push_back(1);
  EXPECT_THROW(planner.scene(octomap), std::runtime_error);
}

TEST(IdentificationPlanner, PairsByMeasuredPoseAndSpeedAndDropsReversalsAndTransients)
{
  id::Planner planner(B601_MODEL, B601_CONFIG);
  for (const auto & profile : {"triple", "standard"}) {
    for (double start : {-.02, -.07, -.8}) {
      auto q = gi::kCenters;
      q[2] = start;
      // Test the two one-sided profiles on joint1 near its limit without
      // putting the gripper close to the table.
      q[2] = -.8;
      q[0] = planner.hard[0].upper + start;
      auto path = planner.friction(q, .02, 0, profile, 10);
      const auto windows = id::plateaus(path, 0);
      std::vector<gi::Reading> frames;
      for (double t = 0.; t < path.knots.back().seconds; t += .01) {
        auto & r = frames.emplace_back();
        r.stamp = t + 2;
        r.position = q;
        r.measured.fill(999);
        for (const auto & w : windows) {
          if (t < w.begin || t > w.end) {continue;}
          const auto k = std::find_if(path.knots.begin(), path.knots.end(),
            [&](const auto & knot) {return knot.seconds == w.begin;});
          r.position[0] = k->q[0] + (t - w.begin) * w.speed;
          r.velocity[0] = w.speed;
          r.measured[0] = 3. + .01 * r.position[0] + std::copysign(.12, w.speed) + .7 * w.speed;
        }
      }
      auto fit = id::fit_friction(frames, windows, 0, 2);
      ASSERT_TRUE(fit.applicable) << fit.message;
      EXPECT_NEAR(fit.viscous, .7, .001);
      EXPECT_NEAR(fit.coulomb, .12, .001);
      ASSERT_EQ(fit.bands.size(), std::string(profile) == "triple" ? 3u : 2u);
      for (const auto & b : fit.bands) {
        EXPECT_GE(b.count, 3u);
        EXPECT_LE(b.matched, std::min(b.forward, b.reverse));
        EXPECT_EQ(b.candidates, b.edge + b.unstable + b.forward + b.reverse);
        EXPECT_GT(b.edge, 0u);
      }
      auto weak = frames;
      for (size_t i = 0; i < weak.size(); ++i) {
        auto & r = weak[i];
        if (r.velocity[0] != 0.) {
          const double ripple = r.velocity[0] < 0 ? 0. : (i % 2 == 0 ? .003 : -.003);
          r.measured[0] = 3. + std::copysign(.12, r.velocity[0]) + .001 * r.velocity[0] + ripple;
        }
      }
      EXPECT_FALSE(id::fit_friction(weak, windows, 0, 2).applicable);
      for (auto & r : frames) {if (r.velocity[0] < 0) {r.position[2] += .02;}}
      EXPECT_FALSE(id::fit_friction(frames, windows, 0, 2).applicable);
      frames[2].stamp = frames[1].stamp;
      EXPECT_THROW(id::fit_friction(frames, windows, 0, 2), std::invalid_argument);
    }
  }
}

TEST(IdentificationTasks, PinsTheGravitySourceAndParametersActuallyUsedWhileSweeping)
{
  id::Planner planner(B601_MODEL, B601_CONFIG);
  id::Frame seed;
  seed.boot = 4;
  seed.epoch = 7;
  seed.source = 9;
  seed.admitted = true;
  seed.gripper_reference = seed.gripper = .02;
  seed.reference = seed.sample.position = gi::kManagedHome;
  auto & state = id::compensation_state();
  state.tracking = true;
  state.model_id = "active-model";
  state.learned = true;
  state.beta = {-.91, -.004, .57, -.149, .142, -.024, .079, 0., .0025, -.0007};
  const id::Json cfg{{"drive", "MIT"}, {"axis", 1}};
  EXPECT_THROW(id::plan_task(planner, "friction", cfg, seed, false, "wrong-model"), std::invalid_argument);
  const auto sweep = id::plan_task(planner, "friction", cfg, seed, false, state.model_id);
  EXPECT_EQ(sweep.summary["gravity_source"], "regressor");
  EXPECT_EQ(sweep.summary["gravity_beta"], id::Json(state.beta));
  const auto gravity = id::plan_task(planner, "gravity", id::Json{{"drive", "MIT"}},
    seed, false, state.model_id);
  EXPECT_EQ(gravity.summary["gravity_source"], "urdf");
  EXPECT_FALSE(gravity.summary.contains("gravity_beta"));
  EXPECT_FALSE(gravity.summary.contains("tolerance_by_joint_rad"));
  EXPECT_DOUBLE_EQ(gravity.speed, .5);
  EXPECT_EQ(gravity.trace_mode(), gi::kManaged);
  id::Json measured{{"drive", "MIT"}, {"sampling_policy", "measured_j123"}};
  const auto plan = id::plan_task(planner, "gravity", measured, seed, false, state.model_id);
  EXPECT_EQ(plan.trace_mode(), gi::kManagedMeasuredJ123);
  EXPECT_EQ(plan.summary["settings"], measured);
  EXPECT_EQ(plan.summary["tolerance_by_joint_rad"], (id::Json{.055, .040, .065, .03, .03, .03}));
  EXPECT_EQ(plan.poses, gravity.poses);
  auto friction = measured;
  friction["axis"] = 1;
  EXPECT_THROW(id::plan_task(planner, "friction", friction, seed, false, state.model_id),
    std::invalid_argument);
  for (const auto & bad : std::vector<id::Json>{
      {{"sampling_policy", nullptr}}, {{"sampling_policy", "auto"}}, {{"profile", "wide"}},
      {{"sampling_policy", "pos_vel_plateau"}}, {{"speed", 2.001}},
      {{"relax_j13", true}}, {{"tolerance_by_joint_rad", {.08, .08, .08, .08, .08, .08}}}})
  {
    auto spec = measured;
    spec.update(bad);
    EXPECT_THROW(id::plan_task(planner, "gravity", spec, seed, false, state.model_id),
      std::invalid_argument);
  }
  state.beta.fill(0.);
  state.learned = false;
  ++state.revision;
  EXPECT_EQ(sweep.gravity_beta[0], -.91);
  EXPECT_THROW(sweep.verify(seed), std::runtime_error);
  state.tracking = false;
  state.model_id.clear();
}

TEST(IdentificationTasks, RestrictsClientInputsAndPinsPreviewToActualPoseAndSession)
{
  id::Planner planner(B601_MODEL, B601_CONFIG);
  id::Frame seed;
  seed.boot = 4;
  seed.epoch = 7;
  seed.lease = 8;
  seed.source = 9;
  seed.admitted = seed.pos_vel = true;
  seed.speed_cap = .12;
  seed.gripper_reference = seed.gripper = .02;
  seed.reference = seed.sample.position = gi::kManagedHome;
  id::Json good{{"drive", "POS_VEL"}, {"pose_count", 12}, {"joint_mask", 30}, {"speed", .12}};
  auto plan = [&](auto config) {
      return id::plan_task(planner, "gravity", config, seed, false, "b601-test");
    };
  EXPECT_THROW(plan(id::Json::array()), std::invalid_argument);
  for (auto bad : std::vector<id::Json>{
      {{"pose_count", 16}}, {{"pose_count", 12.1}}, {{"joint_mask", 127}}, {{"joint_mask", 0}},
      {{"speed", .13}}, {{"speed", 0}}, {{"speed", "0.1"}}, {{"drive", "MIT"}},
      {{"timeout_ms", 251}}, {{"max_effort_nm", 29}}, {{"window_s", .01}}, {{"settle_s", -.1}},
      {{"sampling_policy", "measured_j123"}},
      {{"relax_j13", true}}, {{"profile", "third-party"}}, {{"joint_mask", 31}},
      {{"pose_set_id", {"TABLE_Z0_V1"}}}, {{"mode", 9}}, {{"hot_reload", true}},
      {{"target", {0, 0, 0, 0, 0, 0}}}, {{"axis", 1}}})
  {
    auto spec = good;
    spec.update(bad);
    SCOPED_TRACE(spec.dump());
    EXPECT_THROW(plan(spec), std::exception);
  }
  auto cfg = good;
  cfg["sampling_policy"] = "pos_vel_plateau";
  cfg.erase("speed");
  const auto slow = plan(cfg);
  EXPECT_DOUBLE_EQ(slow.speed, .12);
  EXPECT_TRUE(slow.plateau);
  EXPECT_DOUBLE_EQ(slow.drift(), .002);
  EXPECT_DOUBLE_EQ(slow.settle, .30);
  EXPECT_DOUBLE_EQ(slow.window, .20);
  EXPECT_EQ(slow.sampling, gi::Sampling::Strict);
  EXPECT_EQ(slow.summary["motor_speed_limit"], .12);
  EXPECT_FALSE(slow.summary.contains("tolerance_by_joint_rad"));
  for (const auto & bad : std::vector<id::Json>{
      {{"relax_j13", true}}, {{"window_s", .19}}, {{"settle_s", .299}}})
  {
    auto invalid = cfg;
    invalid.update(bad);
    EXPECT_THROW(plan(invalid), std::invalid_argument);
  }
  for (double cap : {0., -1., double(NAN), double(INFINITY)}) {
    seed.speed_cap = cap;
    EXPECT_THROW(plan(cfg), std::invalid_argument);
  }
  seed.speed_cap = .5;
  const auto normal = plan(cfg);
  EXPECT_DOUBLE_EQ(normal.speed, .5);
  EXPECT_LT(normal.summary["duration_s"], slow.summary["duration_s"]);
  cfg["speed"] = .501;
  EXPECT_THROW(plan(cfg), std::invalid_argument);
  seed.speed_cap = 1.5;
  cfg["speed"] = 1.001;
  EXPECT_THROW(plan(cfg), std::invalid_argument);
  cfg["speed"] = 1.;
  EXPECT_DOUBLE_EQ(plan(cfg).speed, 1.);
  seed.speed_cap = .12;
  const auto first = plan(good);
  EXPECT_EQ(first.summary["gravity_source"], "none");
  EXPECT_FALSE(first.summary.contains("gravity_beta"));
  EXPECT_EQ(first.count, 12u);
  EXPECT_EQ(first.summary["rank"], 10);
  EXPECT_EQ(first.summary["segments"].size(), 12u);
  EXPECT_FALSE(first.token.empty());
  auto longer = good;
  longer["pose_count"] = 24;
  const auto second = plan(longer);
  EXPECT_NE(first.token, second.token);
  EXPECT_EQ(second.poses.size(), 24u);
  EXPECT_TRUE(std::equal(first.poses.begin(), first.poses.end(), second.poses.begin()));
  EXPECT_LT(second.summary["condition"], first.summary["condition"]);
  EXPECT_NO_THROW(first.verify(seed));
  EXPECT_EQ(first.summary["start_tolerance_rad"], .03);
  EXPECT_EQ(first.summary["start_quiet_ms"], 300);
  for (size_t j = 0; j < 6; ++j) {
    for (double sign : {-1., 1.}) {
      auto current = seed;
      current.sample.position[j] += sign * .030;
      current.sample.velocity[j] = sign * .020;
      EXPECT_NO_THROW(first.verify(current));
      current.sample.velocity[j] = sign * .020001;
      EXPECT_TRUE(first.anchor_issue(current).empty());
      EXPECT_THROW(first.verify(current), std::runtime_error);
      current.sample.velocity[j] = 0.;
      current.sample.position[j] += sign * .000001;
      EXPECT_NE(first.anchor_issue(current).find("J" + std::to_string(j + 1)), std::string::npos);
      EXPECT_THROW(first.verify(current), std::runtime_error);
      current = seed;
      current.sample.position[j] = NAN;
      EXPECT_THROW(first.verify(current), std::runtime_error);
    }
  }
  auto shifted = seed;
  shifted.sample.position[5] += .004;
  EXPECT_NO_THROW(first.verify(shifted));
  EXPECT_EQ(first.segment(planner, shifted, 0).knots.front().q, shifted.sample.position);
  EXPECT_EQ(gi::kStartTolerance, .003);
  for (int i = 0; i < 12; ++i) {
    auto other = seed;
    switch (i) {
      case 0: ++other.boot; break;
      case 1: ++other.epoch; break;
      case 2: ++other.lease; break;
      case 3: ++other.source; break;
      case 4: other.sample.position[2] += .030001; break;
      case 5: other.sample.velocity[0] = .021; break;
      case 6: other.reference[1] += .001; break;
      case 7: other.gripper += .01; break;
      case 8: other.gripper_reference += .005; break;
      case 9: other.speed_cap = .15; break;
      case 10: other.pos_vel = false; break;
      default: other.admitted = false;
    }
    EXPECT_THROW(first.verify(other), std::exception);
  }
}

TEST(IdentificationTasks, RejectsUnrelatedCommandsEvenInsideEndpointBox)
{
  id::Corridor gate;
  gate.gripper = .02;
  gate.to = {.2, -.4, -.1, .1, 0., 0.};
  gate.initial = {.01, 0., 0., 0., 0., 0.};
  id::Seven q{.1, -.2, -.05, .05, 0., 0., .02};
  EXPECT_TRUE(gate.contains(q));
  q[6] += .001;
  EXPECT_FALSE(gate.contains(q));
  q[6] = .02;
  q[1] += .05;
  EXPECT_FALSE(gate.contains(q));
  q[1] = NAN;
  EXPECT_FALSE(gate.contains(q));
  EXPECT_TRUE(gate.contains({.01, 0., 0., 0., 0., 0., .02}));
}

TEST(IdentificationTasks, CancelOnlyAcceptsOneExactRecentMeasurementAndNeverTracksFurtherDrift)
{
  id::CancellationHold hold;
  id::Seven q{.001, -.002, -.003, .0001, 0., 0., .02};
  EXPECT_FALSE(hold.accept(q, .02));
  hold.observe({.001, -.002, -.003, .0001, 0., 0.});
  hold.observe({.0015, -.0025, -.003, .0001, 0., 0.});
  q[1] -= .0001;
  EXPECT_FALSE(hold.accept(q, .02));
  q[1] = -.002;
  EXPECT_FALSE(hold.accept(q, .01));
  EXPECT_TRUE(hold.accept(q, .02));
  hold.observe({.003, -.003, -.003, .0001, 0., 0.});
  EXPECT_TRUE(hold.accept(q, .02));
  q[0] = .003;
  q[1] = -.003;
  EXPECT_FALSE(hold.accept(q, .02));
}
