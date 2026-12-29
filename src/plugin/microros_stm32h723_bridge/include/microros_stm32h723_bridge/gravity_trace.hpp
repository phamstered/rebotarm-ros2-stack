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

// For initialization only. Also used to validate collision meshes.
std::string fingerprint(const std::string & path);

struct Goal
{
  GoalId uuid;
  uint32_t mode, mask;
  double settle, window, tolerance, speed, drift, limit;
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

// All instance methods run in the controller's mutually exclusive action group.
// File operations and serialization are isolated in the background consumer.
class Recorder
{
public:
  static std::unique_ptr<Recorder> from_environment(const std::string & model_path) noexcept;
  ~Recorder();
  void start(const Goal & goal) noexcept;
  void state(const Reading & value, uint8_t phase, size_t pose, const ArmValues * target) noexcept;
  void event(const char * name, size_t pose, const ArmValues * target, const char * message = "") noexcept;
  void finish(const char * outcome, const char * message) noexcept;

private:
  struct Impl;
  Recorder(const char * directory, const std::string & model_path);
  std::unique_ptr<Impl> impl_;
};
}  // namespace microros_stm32h723_bridge::gravity_trace
