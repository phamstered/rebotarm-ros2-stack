// SPDX-License-Identifier: MIT
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>

#include "microros_stm32h723_bridge/managed_gravity.hpp"

namespace microros_stm32h723_bridge::gravity_trace
{
using gravity_identification::ArmValues;
using gravity_identification::Reading;
using GoalId = std::array<uint8_t, 16>;

// Same UUID representation in the report, feedback, file header and path.
std::string trace_id(const GoalId & goal);

// For initialization only. Also used to validate collision meshes.
std::string fingerprint(const std::string & path);

struct Goal
{
  GoalId uuid;
  uint32_t mode, mask;
  double settle, window, tolerance, speed, drift, limit;
  uint32_t count{};
  uint64_t boot{}, source{};
  uint32_t epoch{}, lease{};
  bool friction{}, learned_gravity{};
  bool triple{};
  std::array<char, 81> command_id{};
  std::array<char, 33> preview_id{};
  uint64_t compensation_revision{};
  std::array<double, 10> gravity_beta{};
  double timeout_ms{}, transition_speed{};
  bool plateau{};
};

struct Command
{
  int64_t source_ns{};
  uint64_t boot_id{}, status_source_ns{}, source_id{};
  uint32_t epoch{}, accepted{}, sequence{}, lease_id{};
  uint16_t fault{};
  uint8_t mode{};
  // The first six entries are arm joint values, the seventh is the raw gripper.
  std::array<float, 7> q{}, dq{}, kp{}, kd{}, ff{}, velocity_limit{};
};

// Called from the single synchronous ros2_control hardware writer. The returned
// token is valid only for the current goal. No allocations, disk access, ROS
// subscriptions or waits on the command path, including during shutdown.
uint64_t active_goal() noexcept;
void published(uint64_t token, const Command & command) noexcept;

// Only set for feedback admitted to the friction sweep, after the JTC
// acknowledgement. A zero band denotes acceleration, reversal or rest.
struct SweepFrame
{
  int64_t origin_ns{};
  size_t band{};
  double target_speed{};
};

// A single worker produces the task records.
// File operations and serialization are isolated in the background consumer.
class Recorder
{
public:
  static std::unique_ptr<Recorder> from_environment(const std::string & model_path) noexcept;
  static std::unique_ptr<Recorder> for_task(const std::string & model_path);
  bool started() const noexcept;
  bool flushed() const noexcept;
  ~Recorder();
  void start(const Goal & goal) noexcept;
  void state(
    const Reading & value, uint8_t phase, size_t pose, const ArmValues * target,
    SweepFrame sweep = {}) noexcept;
  void event(const char * name, size_t pose, const ArmValues * target, const char * message = "") noexcept;
  bool intact() const noexcept;
  void finish(const char * outcome, const char * message) noexcept;

private:
  struct Impl;
  Recorder(const char * directory, const std::string & model_path);
  std::unique_ptr<Impl> impl_;
};
}  // namespace microros_stm32h723_bridge::gravity_trace
