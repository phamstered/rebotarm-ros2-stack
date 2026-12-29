// SPDX-License-Identifier: MIT
#pragma once

#include <charconv>
#include <optional>
#include "microros_stm32h723_bridge/gravity_profiles.hpp"
#include "microros_stm32h723_bridge/gravity_identification_path.hpp"

namespace microros_stm32h723_bridge::gravity_identification
{
constexpr double kStartTolerance = 0.003;
// The managed preset runs without move_group. Keep this reference in sync
// with arm/home in rebotarm.srdf and the desktop preview. It is never a goal.
constexpr ArmValues kManagedHome{0., -0.01, -0.01, 0., 0., 0.};
constexpr double kHomeTolerance = 0.1;
constexpr ArmValues kCenters{0., -0.70, -0.80, 0., 0., 0.};
constexpr ArmValues kAmplitudes{0.45, 0.40, 0.45, 0.30, 0.25, 0.35};

inline void require_home_start(const ArmValues & q)
{
  for (std::size_t j = 0; j < kArmDof; ++j) {
    if (!(std::abs(q[j] - kManagedHome[j]) <= kHomeTolerance)) {
      throw std::invalid_argument(
        "J" + std::to_string(j + 1) + " 偏离 HOME 超过 0.1 rad，不能从大行程区间外起步");
    }
  }
}

// Admit the whole measured posture, never a mixture of per-joint exceptions.
// Only the initial segment can span the gap from HOME to the sampling interval.
inline ArmRanges wide_start_limits(
  const ArmValues & from, const ArmRanges & hard, const ArmRanges & wide)
{
  if (!inside(from, hard)) {throw std::invalid_argument("实测起点超出 URDF 硬限位");}
  if (inside(from, wide)) {return wide;}
  if (!inside(kManagedHome, hard)) {throw std::invalid_argument("HOME 超出 URDF 硬限位");}
  require_home_start(from);
  auto limits = wide;
  for (std::size_t j = 0; j < kArmDof; ++j) {
    // Allow small encoder fluctuations while JTC takes over. Bound the
    // outside edge once, without extending HOME or the URDF hard stops.
    if (from[j] < wide[j].lower) {
      limits[j].lower = std::max(
        {from[j] - kStartTolerance, hard[j].lower, kManagedHome[j] - kHomeTolerance});
    } else if (from[j] > wide[j].upper) {
      limits[j].upper = std::min(
        {from[j] + kStartTolerance, hard[j].upper, kManagedHome[j] + kHomeTolerance});
    }
  }
  return limits;
}

// Close each entry as soon as the joint reaches its regular interval.
inline bool in_wide_approach(
  const ArmValues & q, const ArmRanges & wide, ArmRanges & limits)
{
  if (!inside(q, limits)) {return false;}
  for (std::size_t j = 0; j < kArmDof; ++j) {
    if (wide[j].contains(q[j])) {limits[j] = wide[j];}
  }
  return true;
}

inline std::optional<ArmValues> confirmed_start(const std::string & text)
{
  ArmValues result{};
  const char * next = text.data();
  const char * end = next + text.size();
  for (std::size_t axis = 0; axis < kArmDof; ++axis) {
    int32_t value = 0;
    const auto parsed = std::from_chars(next, end, value);
    if (parsed.ec != std::errc{} || std::string(next, parsed.ptr) != std::to_string(value)) {
      return std::nullopt;
    }
    next = parsed.ptr;
    if (axis + 1 < kArmDof && (next == end || *next++ != ',')) {return std::nullopt;}
    result[axis] = value / 1e6;
  }
  if (next != end) {return std::nullopt;}
  return result;
}

template<class Goal>
bool valid_managed_goal(
  const Goal & goal, const std::string & wide_preview, bool pos_vel = false,
  double tolerance = .03, double motor_speed = 0.0)
{
  if (goal.pose_set_id.size() != 2 || !confirmed_start(goal.pose_set_id[1]) ||
    !goal.joint_mask || (goal.joint_mask & ~DEFAULT_JOINT_MASK) || !goal.lock_gripper ||
    goal.write_yaml || goal.hot_reload || !goal.output_yaml_path.empty())
  {
    return false;
  }
  // A direct Action client must satisfy the same speed bound as the Bridge.
  if (pos_vel && (!std::isfinite(motor_speed) || motor_speed < 0.001 ||
    goal.max_velocity_rad_s > static_cast<float>(motor_speed))) {return false;}
  if (pos_vel_profile(goal.mode) != pos_vel ||
    (goal.mode != kManaged && goal.mode != kManagedMeasured && goal.mode != kManagedPosVel &&
    !wide_profile(goal.mode)) || (goal.mode == kManagedMeasured && tolerance != .03))
  {
    return false;
  }
  if (wide_profile(goal.mode) ?
    (wide_preview.empty() || goal.pose_set_id[0] != wide_preview) :
    goal.pose_set_id[0] != standard_tag(goal.mode))
  {
    return false;
  }
  return goal.settle_time_s > 0 && goal.settle_time_s <= 60 &&
         goal.capture_window_s >= 0.1F && goal.capture_window_s <= 60 &&
         goal.max_velocity_rad_s >= 0.001F && goal.max_velocity_rad_s <= 0.15F &&
         goal.max_effort_nm > 0 && goal.max_effort_nm <= kIdentificationEffortLimits[0] &&
         std::isfinite(goal.command_timeout_ms) && goal.command_timeout_ms > 0;
}

// Two zero-velocity knots give JTC the same cubic path as preflight. Its
// maximum speed is 1.5 * distance / duration. Round time up to a millisecond.
inline int64_t duration_ms(const ArmValues & from, const ArmValues & to, double peak)
{
  if (!(peak >= 0.001 && peak <= 0.15F)) {throw std::invalid_argument("invalid speed");}
  return static_cast<int64_t>(std::ceil(std::max(
      1000., 1500. * largest_delta(from, to) / std::min(0.15, peak))));
}

struct Reading
{
  double stamp{};
  ArmValues position{}, velocity{}, measured{}, model{};
};

// Keep the measured snapshot for both live feedback and the terminal result.
// Never derive a correction trajectory or adjust the requested pose here.
struct PoseError
{
  ArmValues measured, target;
  double tolerance;
  bool measured_j13{false};

  double limit(std::size_t joint) const
  {
    return measured_j13 && (joint == 0 || joint == 2) ? kMeasuredTolerance : tolerance;
  }

  bool within() const
  {
    for (std::size_t j = 0; j < kArmDof; ++j) {
      if (!(std::abs(measured[j] - target[j]) <= limit(j))) {return false;}
    }
    return true;
  }

  uint8_t review_mask() const
  {
    if (!measured_j13) {return 0;}
    uint8_t mask = 0;
    for (std::size_t j : {0u, 2u}) {
      if (std::abs(measured[j] - target[j]) > tolerance) {mask |= 1u << j;}
    }
    return mask;
  }

  double maximum() const
  {
    double error = 0.;
    for (std::size_t j = 0; j < kArmDof; ++j) {
      const auto delta = std::abs(measured[j] - target[j]);
      if (!std::isfinite(delta)) {throw std::runtime_error("姿态角度无效");}
      error = std::max(error, delta);
    }
    return error;
  }

  std::string detail(std::size_t pose) const
  {
    std::string detail = "第 " + std::to_string(pose + 1) + " 姿，采样容差 " +
      std::to_string(tolerance) + " rad";
    if (measured_j13) {detail += "（J1、J3 为 0.055 rad）";}
    for (std::size_t j = 0; j < kArmDof; ++j) {
      const auto delta = std::abs(measured[j] - target[j]);
      if (delta <= limit(j)) {continue;}
      detail += "\nJ" + std::to_string(j + 1) + " 目标 " + std::to_string(target[j]) +
        "，实测 " + std::to_string(measured[j]) + "，偏差 " + std::to_string(delta) + " rad";
    }
    return detail;
  }
};

inline std::string review_note(std::size_t pose, uint8_t mask)
{
  if (!mask) {return {};}
  return "第 " + std::to_string(pose + 1) + " 姿 " +
         (mask == 5 ? "J1、J3" : (mask == 1 ? "J1" : "J3")) + " 超过 0.030 rad，待复核";
}

inline bool ready_for_next(
  const PoseError & previous, const ArmValues & reference, const ArmValues & velocity,
  double speed, double drift)
{
  return previous.within() && stationary(previous.measured, reference, velocity, speed, drift);
}

// Source time, never executor ticks, earns settling and capture credit.
struct Capture
{
  double quiet_since{}, first{}, last{};
  ArmValues reference{};
  std::vector<Reading> samples;

  std::optional<PoseError> waiting;

  // JTC success and the sampling window are separate. Out-of-band samples
  // before capture earn no settling time. A live window must never restart.
  bool at_pose(const PoseError & error, std::size_t pose, bool timed_out)
  {
    const auto maximum = error.maximum();
    const bool inside_tolerance = error.within();
    if (!inside_tolerance) {
      if (first || maximum > 0.1) {
        const std::string reason = first ? "采样中偏离目标" : "换姿后位置偏差超过 0.1 rad";
        throw std::runtime_error(reason + "。" + error.detail(pose));
      }
      waiting = error;
      quiet_since = 0;
      last = 0;
    }
    if (timed_out && waiting) {
      throw std::runtime_error("换姿后等待到位超时（5 秒）。" + waiting->detail(pose));
    }
    if (inside_tolerance) {waiting.reset();}
    return !waiting;
  }

  bool append(const Reading & r, double speed, double drift, double settle, double window)
  {
    if (!(r.stamp > 0) || r.stamp < last || (last && r.stamp - last >= .25)) {
      throw std::runtime_error("state time jumped during capture");
    }
    if (last == r.stamp) {return false;}
    last = r.stamp;
    if (!quiet_since) {reference = r.position;}
    if (!stationary(r.position, reference, r.velocity, speed, drift)) {
      if (first) {throw std::runtime_error("motion detected during capture");}
      quiet_since = 0;
      return false;
    }
    if (!quiet_since) {quiet_since = r.stamp;}
    if (r.stamp - quiet_since < settle) {return false;}
    if (!first) {first = r.stamp;}
    samples.push_back(r);
    if (r.stamp - first < window) {return false;}
    if (samples.size() < 5) {throw std::runtime_error("need five independent capture samples");}
    return true;
  }
};

struct Observations
{
  std::vector<std::vector<double>> model{kArmDof}, measured{kArmDof};

  void add_pose(const Capture & capture)
  {
    if (capture.samples.size() < 5) {throw std::invalid_argument("incomplete pose");}
    for (std::size_t j = 0; j < kArmDof; ++j) {
      std::vector<double> x, y;
      for (const auto & r : capture.samples) {
        x.push_back(r.model[j]);
        y.push_back(r.measured[j]);
      }
      model[j].push_back(median(std::move(x)));
      measured[j].push_back(median(std::move(y)));
    }
  }
  JointFitResult fit(uint32_t mask, double span) const
  {
    return fit_per_joint(mask, model, measured, span, {}, {});
  }
};
}  // namespace microros_stm32h723_bridge::gravity_identification
