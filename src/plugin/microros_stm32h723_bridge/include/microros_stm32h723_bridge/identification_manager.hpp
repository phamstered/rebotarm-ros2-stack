// SPDX-License-Identifier: MIT
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include "microros_stm32h723_bridge/identification_state.hpp"
#include "microros_stm32h723_bridge/managed_gravity.hpp"

namespace microros_stm32h723_bridge::identification
{
using Clock = std::chrono::steady_clock;
using Seven = std::array<double, 7>;
using gravity_identification::ArmValues;

struct Frame
{
  gravity_identification::Reading sample{};
  ArmValues reference{};
  Clock::time_point received{};
  uint64_t boot{}, source{}, cycle{};
  uint32_t epoch{}, lease{};
  double gripper{}, gripper_reference{}, speed_cap{};
  bool admitted{}, pos_vel{};
};

// The writer never blocks a hardware cycle. The consumer rejects a goal if
// anything is dropped while it owns the robot.
template<typename T, unsigned Capacity>
class Mailbox
{
public:
  bool push(const T & value) noexcept
  {
    const auto head = head_.load(std::memory_order_relaxed);
    if (head - tail_.load(std::memory_order_acquire) >= Capacity) {return false;}
    buffer_[head % Capacity] = value;
    head_.store(head + 1, std::memory_order_release);
    return true;
  }

  bool pop(T & value) noexcept
  {
    const auto tail = tail_.load(std::memory_order_relaxed);
    if (tail == head_.load(std::memory_order_acquire)) {return false;}
    value = buffer_[tail % Capacity];
    tail_.store(tail + 1, std::memory_order_release);
    return true;
  }

private:
  std::array<T, Capacity> buffer_{};
  std::atomic<unsigned> head_{0}, tail_{0};
};

struct Corridor
{
  ArmValues initial{}, from{}, to{};
  double gripper{};
  // The normal JTC may still publish the previous hold before accepting the
  // action. A new reference must lie on this exact joint-space segment.
  bool contains(const Seven & q) const noexcept;
};

// JTC cancels by holding the last measured state. A controller tick can
// separate that observation from write(). Accept one exact measured hold,
// then freeze that reference. This never widens the moving path tolerance.
struct CancellationHold
{
  ArmValues current{}, previous{}, held{};
  unsigned readings{};
  bool frozen{};
  void observe(const ArmValues & q) noexcept;
  bool accept(const Seven & target, double gripper) noexcept;
};

class IdentificationManager
{
public:
  IdentificationManager();
  ~IdentificationManager();
  IdentificationManager(const IdentificationManager &) = delete;
  IdentificationManager & operator=(const IdentificationManager &) = delete;
  void read(const Frame & frame) noexcept;
  bool permit(const Seven & target) noexcept;
  bool busy() const noexcept;
  bool locked() const noexcept;
  void trip() noexcept;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace microros_stm32h723_bridge::identification
