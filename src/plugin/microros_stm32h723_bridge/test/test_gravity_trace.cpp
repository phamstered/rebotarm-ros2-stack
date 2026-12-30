// SPDX-License-Identifier: MIT
#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>

#include "gtest/gtest.h"
#include "microros_stm32h723_bridge/gravity_trace.hpp"

namespace
{
namespace trace = microros_stm32h723_bridge::gravity_trace;
using namespace microros_stm32h723_bridge::gravity_identification;
constexpr auto setting = "REBOTARM_DYNAMICS_TRACE_DIR";

struct GravityTrace : testing::Test
{
  std::filesystem::path directory;
  trace::Goal goal{{}, 4, 30, .25, .2, .03, .02, .01, 10.};
  std::string filename = std::string(32, '0') + ".jsonl";

  void SetUp() override
  {
    char path[] = "/tmp/gravity-trace-XXXXXX";
    ASSERT_NE(mkdtemp(path), nullptr);
    directory = path;
    std::ofstream(directory / "model") << "abc";
    setenv(setting, path, 1);
  }
  void TearDown() override
  {
    unsetenv(setting);
    std::filesystem::remove_all(directory);
  }
  auto make() {return trace::Recorder::from_environment(directory / "model");}
  std::string read() const
  {
    std::ifstream file(directory / filename);
    return {std::istreambuf_iterator<char>(file), {}};
  }
};

TEST_F(GravityTrace, OptionalSingleOwner)
{
  unsetenv(setting);
  EXPECT_FALSE(make());
  setenv(setting, ".", 1);
  EXPECT_FALSE(make());
  setenv(setting, (directory / "missing").c_str(), 1);
  EXPECT_FALSE(make());
  setenv(setting, directory.c_str(), 1);
  EXPECT_FALSE(trace::Recorder::from_environment(directory / "missing"));
  auto recorder = make();
  ASSERT_TRUE(recorder);
  EXPECT_FALSE(make());
  EXPECT_EQ(trace::active_goal(), 0U);
  recorder.reset();
  EXPECT_TRUE(make());
}

TEST_F(GravityTrace, IndependentStampsAndTerminalWindow)
{
  auto recorder = make();
  ASSERT_TRUE(recorder);
  recorder->start(goal);
  const auto token = trace::active_goal();
  ASSERT_NE(token, 0U);
  Reading reading{};
  reading.velocity[0] = std::numeric_limits<double>::quiet_NaN();
  recorder->state(reading, PHASE_ARMING, 0, nullptr);
  reading.stamp = 1.5;
  recorder->state(reading, PHASE_CAPTURING, 0, &reading.position);
  recorder->state(reading, PHASE_CAPTURING, 0, &reading.position);
  recorder->event("captured", 0, &reading.position);
  trace::Command command{};
  command.sequence = 18;
  trace::published(token + 1, command);
  command.sequence = 19;
  trace::published(token, command);
  recorder->finish("success", "ok\n\"text\"");
  EXPECT_EQ(trace::active_goal(), 0U);
  trace::published(token, command);
  recorder.reset();

  const auto text = read();
  EXPECT_NE(text.find("ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"), std::string::npos);
  EXPECT_NE(text.find("\"source_ns\":null"), std::string::npos);
  EXPECT_NE(text.find("\"dq\":[null,"), std::string::npos);
  const auto sample = text.find("\"source_ns\":\"1500000000\"");
  const auto captured = text.find("\"event\":\"captured\"");
  const auto published = text.find("\"sequence\":19");
  const auto end = text.find("\"kind\":\"end\"");
  EXPECT_LT(sample, captured);
  EXPECT_LT(captured, published);
  EXPECT_LT(published, end);
  EXPECT_NE(end, std::string::npos);
  EXPECT_EQ(text.find("\"sequence\":18"), std::string::npos);
  EXPECT_NE(text.find("\"accepted_sequence\":null"), std::string::npos);
  EXPECT_NE(text.find("\"message\":\"ok\\u000a\\\"text\\\"\",\"dropped\":0"), std::string::npos);
  EXPECT_EQ(std::count(text.begin(), text.end(), '\n'), 6);
}

TEST_F(GravityTrace, DistinguishesSweepFramesAndNormalStopVerification)
{
  auto recorder = make();
  ASSERT_TRUE(recorder);
  goal.friction = true;
  recorder->start(goal);
  Reading reading{};
  reading.stamp = 1.0;
  recorder->state(reading, PHASE_MOVING, 0, &reading.position, {950000000, 0, 0.});
  reading.stamp = 1.1;
  recorder->state(reading, PHASE_MOVING, 0, &reading.position, {950000000, 2, -.125});
  reading.stamp = 1.2;
  recorder->state(reading, PHASE_VERIFY_STOP, 0, &reading.position);
  recorder->finish("success", "ok");
  recorder.reset();
  const auto text = read();
  EXPECT_NE(text.find("\"sweep_band\":0,\"target_speed_rad_s\":0"), std::string::npos);
  EXPECT_NE(text.find("\"sweep_origin_ns\":\"950000000\",\"sweep_band\":2,"
    "\"target_speed_rad_s\":-0.125"), std::string::npos);
  const auto verify = text.find("\"phase\":\"VERIFY_STOP\"");
  ASSERT_NE(verify, std::string::npos);
  EXPECT_EQ(text.find("sweep_band", verify), std::string::npos);
  EXPECT_EQ(text.find("ABORTING"), std::string::npos);
}

TEST_F(GravityTrace, PinsLearnedModelAndRecordsItsParameters)
{
  goal.friction = true;
  goal.learned_gravity = true;
  goal.gravity_beta = {1., 2., 3., 4., 5., 6., 7., 8., 9., 10.};
  goal.compensation_revision = 3;
  auto recorder = make();
  ASSERT_TRUE(recorder);
  recorder->start(goal);
  recorder->finish("success", "");
  recorder.reset();
  const auto text = read();
  EXPECT_NE(text.find("\"gravity_source\":\"regressor\""), std::string::npos);
  EXPECT_NE(text.find("\"gravity_model_id\":\"b601-z-xy-j2-j6-v1/ba7816bf"), std::string::npos);
  EXPECT_NE(text.find("\"gravity_beta\":[1,2,3,4,5,6,7,8,9,10]"), std::string::npos);
  EXPECT_NE(text.find("\"compensation_revision\":3"), std::string::npos);
}

TEST_F(GravityTrace, DistinguishesVelocityLimitsFromFeedforward)
{
  auto recorder = make();
  ASSERT_TRUE(recorder);
  goal.mode = kManagedPosVel;
  recorder->start(goal);
  trace::Command c{};
  c.lease_id = 31;
  c.source_id = 4000000000000000123ULL;
  c.velocity_limit.fill(.125);
  trace::published(trace::active_goal(), c);
  recorder->finish("success", "ok");
  goal.uuid.back() = 1;
  goal.mode = kManagedMeasured;
  recorder->start(goal);
  recorder->event("captured", 0, nullptr, review_note(0, 5).c_str());
  recorder->finish("failed", "later failure");
  recorder.reset();
  const auto text = read();
  EXPECT_NE(text.find("trace.v2"), std::string::npos);
  EXPECT_NE(text.find("\"source_id\":\"4000000000000000123\""), std::string::npos);
  EXPECT_NE(text.find("\"lease_id\":31"), std::string::npos);
  EXPECT_NE(text.find("\"velocity_limit\":[0.125,"), std::string::npos);
  for (const auto key : {"\"ff\"", "\"kp\"", "\"kd\"", "\"dq_ref\""}) {
    EXPECT_EQ(text.find(key), std::string::npos);
  }
  filename[31] = '1';
  EXPECT_NE(read().find("trace.v1"), std::string::npos);
  EXPECT_NE(read().find("\"tolerance_by_joint_rad\":[0.055"), std::string::npos);
  EXPECT_NE(read().find(review_note(0, 5)), std::string::npos);
}

TEST_F(GravityTrace, PosVelObservationDoesNotEnableRelaxedJointTolerance)
{
  auto recorder = make();
  ASSERT_TRUE(recorder);
  goal.mode = kManagedPosVel;
  goal.plateau = true;
  goal.transition_speed = .5;
  recorder->start(goal);
  recorder->finish("success", "ok");
  recorder.reset();
  const auto text = read();
  EXPECT_NE(text.find("\"sampling_policy\":\"pos_vel_plateau\""), std::string::npos);
  EXPECT_NE(text.find("\"observation_s\":2,"), std::string::npos);
  EXPECT_NE(text.find("\"transition_speed_rad_s\":0.5"), std::string::npos);
  EXPECT_EQ(text.find("\"tolerance_by_joint_rad\""), std::string::npos);
}

TEST_F(GravityTrace, MeasuredJ123RecordsThePolicyAndReviewedAxes)
{
  auto recorder = make();
  ASSERT_TRUE(recorder);
  goal.mode = kManagedMeasuredJ123;
  recorder->start(goal);
  recorder->event("captured", 4, nullptr, review_note(4, 7).c_str());
  recorder->finish("failed", "later failure");
  recorder.reset();
  const auto text = read();
  EXPECT_NE(text.find("\"sampling_policy\":\"measured_j123\""), std::string::npos);
  EXPECT_NE(text.find("\"tolerance_by_joint_rad\":[0.055"), std::string::npos);
  EXPECT_NE(text.find(review_note(4, 7)), std::string::npos);
}

TEST_F(GravityTrace, OverflowAcrossGoalsIsBoundedAndReported)
{
  auto recorder = make();
  ASSERT_TRUE(recorder);
  recorder->start(goal);
  const auto previous = trace::active_goal();
  // No controller rows yet, so the 512-entry command queue cannot drain.
  for (unsigned i = 0; i < 513; ++i) {trace::published(previous, {});}
  recorder->finish("failed", "timeout");
  goal.uuid.back() = 1;
  recorder->start(goal);
  ASSERT_NE(previous, trace::active_goal());
  trace::published(previous, {});
  recorder->finish("canceled", "cancel");
  recorder.reset();
  EXPECT_NE(read().find("\"dropped\":1"), std::string::npos);
  EXPECT_NE(read().find("\"command_queue_peak\":512"), std::string::npos);
  filename[31] = '1';
  EXPECT_NE(read().find("\"dropped\":0"), std::string::npos);
  EXPECT_EQ(read().find("\"kind\":\"command\""), std::string::npos);
}

TEST_F(GravityTrace, InterruptedAndDuplicateGoalsNeverReplaceEvidence)
{
  {
    auto recorder = make();
    ASSERT_TRUE(recorder);
    recorder->start(goal);
  }
  EXPECT_EQ(trace::active_goal(), 0U);
  EXPECT_FALSE(std::filesystem::exists(directory / filename));
  EXPECT_TRUE(std::filesystem::exists(directory / (filename + ".part")));
  std::ofstream(directory / filename) << "protected";
  std::filesystem::remove(directory / (filename + ".part"));
  {
    auto recorder = make();
    ASSERT_TRUE(recorder);
    recorder->start(goal);
    recorder->finish("failed", "timeout");
  }
  EXPECT_EQ(read(), "protected");
}
}  // namespace
