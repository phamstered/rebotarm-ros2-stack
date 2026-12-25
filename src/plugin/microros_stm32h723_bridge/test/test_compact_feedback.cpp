#include <gtest/gtest.h>

#include <limits>

#include "microros_stm32h723_bridge/compact_feedback.hpp"

namespace microros_stm32h723_bridge
{
namespace
{
using namespace std::chrono_literals;

class Compact : public ::testing::Test
{
protected:
  Compact()
  {
    status.protocol_version = 4;
    frame.boot_id = status.boot_id = 0x100000001ULL;
    frame.control_epoch = status.control_epoch = 2;
    frame.format_version = 1;
    frame.valid_joint_mask = 0x7f;
    frame.sequence = 1;
    frame.clock_generation = 5;
    frame.stamp.sec = 42;
    frame.stamp.nanosec = 1234;
    for (size_t i = 0; i < 7; ++i) {
      frame.position[i] = static_cast<float>(i) - 2.1f;
      frame.velocity[i] = static_cast<float>(i) / 10;
      frame.effort[i] = -frame.position[i];
      frame.age_ms[i] = 100 - i;
    }
  }
  CompactFeedback feedback;
  CompactFeedback::Time now{};
  msg::MotorControlStatus status;
  msg::CompactJointState frame;
};

TEST_F(Compact, ExactMotorUnitsAndReusableStorage)
{
  EXPECT_FALSE(feedback.decode(frame, now));
  feedback.observe(status, now);
  auto result = feedback.decode(frame, now + 500ms);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->header.frame_id, "base_link");
  EXPECT_EQ(result->header.stamp, frame.stamp);
  EXPECT_EQ(result->name.size(), 7U);
  for (size_t i = 0; i < 7; ++i) {
    EXPECT_EQ(result->name[i], kProtocolJointNames[i]);
    EXPECT_EQ(result->position[i], frame.position[i]);
    EXPECT_EQ(result->velocity[i], frame.velocity[i]);
    EXPECT_EQ(result->effort[i], frame.effort[i]);
  }
  const auto data = result->position.data();
  frame.sequence++;
  EXPECT_FALSE(feedback.decode(frame, now + 501ms));
  feedback.observe(status, now + 501ms);
  ASSERT_EQ(feedback.decode(frame, now + 501ms), result);
  EXPECT_EQ(data, result->position.data());
  frame.sequence++;
  feedback.invalidate();
  EXPECT_FALSE(feedback.decode(frame, now + 502ms));
}

TEST_F(Compact, RejectsIncompleteFramesWithoutRefreshingSequenceOrOutput)
{
  feedback.observe(status, now);
  auto * output = feedback.decode(frame, now);
  ASSERT_TRUE(output);
  const auto before = *output;
  frame.sequence++;
  frame.position[0] += 0.25f;
  auto invalid = [this, output, &before](auto change) {
      auto bad = frame;
      change(bad);
      EXPECT_FALSE(feedback.decode(bad, now));
      EXPECT_EQ(*output, before);
    };
  invalid([](auto & m) {m.format_version = 2;});
  invalid([](auto & m) {m.sequence = 0;});
  invalid([](auto & m) {m.valid_joint_mask = 0xff;});
  invalid([](auto & m) {m.valid_joint_mask = 0x3f;});
  invalid([](auto & m) {m.stamp.sec = -1;});
  invalid([](auto & m) {m.stamp.nanosec = 1000000000;});
  invalid([](auto & m) {m.age_ms[6] = 101;});
  invalid([](auto & m) {m.age_ms[1] = UINT16_MAX;});
  invalid([](auto & m) {m.effort[4] = std::numeric_limits<float>::quiet_NaN();});
  invalid([](auto & m) {m.velocity[0] = std::numeric_limits<float>::infinity();});
  invalid([](auto & m) {m.position[6] = -std::numeric_limits<float>::infinity();});
  EXPECT_TRUE(feedback.decode(frame, now));
}

TEST_F(Compact, NoReplayAcrossClockOrControlEpochChanges)
{
  feedback.observe(status, now);
  frame.sequence = UINT32_MAX;
  ASSERT_TRUE(feedback.decode(frame, now));
  EXPECT_FALSE(feedback.decode(frame, now));
  frame.sequence = 1;
  ASSERT_TRUE(feedback.decode(frame, now));
  frame.sequence = UINT32_MAX;
  EXPECT_FALSE(feedback.decode(frame, now));
  frame.sequence = 0x80000001U;
  EXPECT_FALSE(feedback.decode(frame, now));
  frame.sequence = 2;
  frame.stamp = builtin_interfaces::msg::Time{};
  auto zero = feedback.decode(frame, now);
  ASSERT_TRUE(zero);
  EXPECT_EQ(zero->header.stamp, frame.stamp);
  frame.sequence = 3;
  frame.stamp.sec = 40;
  EXPECT_FALSE(feedback.decode(frame, now));
  ++frame.clock_generation;
  ASSERT_TRUE(feedback.decode(frame, now));
  ++frame.sequence;
  --frame.clock_generation;
  EXPECT_FALSE(feedback.decode(frame, now));
  ++frame.clock_generation;
  ++frame.control_epoch;
  EXPECT_FALSE(feedback.decode(frame, now));
  ++status.control_epoch;
  feedback.observe(status, now);
  --frame.sequence;
  EXPECT_FALSE(feedback.decode(frame, now));
  ++frame.sequence;
  ASSERT_TRUE(feedback.decode(frame, now));
  --status.control_epoch;
  --frame.control_epoch;
  ++frame.sequence;
  feedback.observe(status, now);
  EXPECT_FALSE(feedback.decode(frame, now));
}

TEST_F(Compact, RequiresMatchingV4IdentityAndRejectsPreviousBoot)
{
  for (int field = 0; field < 4; ++field) {
    auto bad = status;
    if (field == 0) {bad.protocol_version = 2;}
    if (field == 1) {bad.boot_id = 0;}
    if (field == 2) {bad.control_epoch = 0;}
    if (field == 3) {bad.boot_id = 1;}
    feedback.observe(bad, now);
    EXPECT_FALSE(feedback.decode(frame, now));
  }
  feedback.observe(status, now);
  ASSERT_TRUE(feedback.decode(frame, now));
  const auto old = status;
  ++frame.boot_id;
  EXPECT_FALSE(feedback.decode(frame, now));
  ++status.boot_id;
  feedback.observe(status, now);
  ASSERT_TRUE(feedback.decode(frame, now));
  ++frame.sequence;
  frame.boot_id = old.boot_id;
  feedback.observe(old, now);
  EXPECT_FALSE(feedback.decode(frame, now));
}
}  // namespace
}  // namespace microros_stm32h723_bridge
