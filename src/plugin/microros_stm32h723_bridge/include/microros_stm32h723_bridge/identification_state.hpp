// SPDX-License-Identifier: MIT
#pragma once
#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include "microros_stm32h723_bridge/gravity_regressor.hpp"

namespace microros_stm32h723_bridge::identification
{
// One arm per controller_manager. Shared by the hardware and effort DSOs.
// Only non-RT configuration/goal callbacks acquire the transaction lock.
enum class Task : uint8_t {Idle, Gravity, Friction};
struct CompensationState
{
  std::mutex transaction;
  std::atomic<Task> task{Task::Idle};
  std::atomic<uint32_t> tested_mask{0};
  std::atomic<bool> tracking{false};
  std::atomic<bool> settled{false};
  std::atomic<double> limit{0.};
  std::atomic<uint64_t> revision{0};
  // Accessed only under transaction, never in the controller update loop.
  // The preview and the trace must describe exactly the same feed-forward.
  std::string model_id;
  bool learned{};
  gravity_identification::Parameters beta{};
};
CompensationState & compensation_state() noexcept;
}  // namespace microros_stm32h723_bridge::identification
