// SPDX-License-Identifier: MIT
#pragma once

#include <memory>
#include <string>
#include <vector>
#include "microros_stm32h723_bridge/gravity_compensation.hpp"
#include "microros_stm32h723_bridge/managed_gravity.hpp"
#include "microros_stm32h723_bridge/friction_sweep.hpp"
#include "moveit_msgs/msg/planning_scene.hpp"

namespace microros_stm32h723_bridge::identification
{
using gravity_identification::ArmRanges;
using gravity_identification::ArmValues;
struct Knot
{
  double seconds{};
  ArmValues q{}, v{};
};

struct Segment
{
  std::vector<Knot> knots;
  ArmValues low{}, high{};
  double clearance{INFINITY};
  double peak_effort{};
};

// Deterministic MoveIt joint-space planner. A collision invalidates the
// experiment. An automatic detour could perturb its measured speed profile.
class Planner
{
public:
  Planner(const std::string & physical_urdf, const std::string & config);
  ~Planner();
  void scene(const moveit_msgs::msg::PlanningScene & world);
  Segment gravity(
    const ArmValues & from, const ArmValues & to, double opening, bool extended,
    bool first, double peak, double effort, size_t pose);
  Segment friction(
    const ArmValues & from, double opening, unsigned axis, const std::string & profile,
    double effort);
  double check_sample(const ArmValues & q, double opening, size_t pose) const;
  ArmValues nominal(const ArmValues & q);
  ArmRanges hard{}, wide{};

private:
  void plan(Segment & leg, double opening, const ArmRanges & limits, double effort, size_t pose);
  struct Impl;
  std::unique_ptr<Impl> impl_;
  GravityCompensation gravity_;
};
}  // namespace microros_stm32h723_bridge::identification
