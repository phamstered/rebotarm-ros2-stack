// SPDX-License-Identifier: MIT
#pragma once

#include <charconv>
#include <deque>
#include <optional>
#include "microros_stm32h723_bridge/gravity_profiles.hpp"
#include "microros_stm32h723_bridge/gravity_identification_path.hpp"

namespace microros_stm32h723_bridge::gravity_identification
{
constexpr double kStartTolerance = 0.003;
// Keep the local planning scene and this reference in sync
// with arm/home in rebotarm.srdf and the desktop preview. It is never a goal.
constexpr ArmValues kManagedHome{0., -0.01, -0.01, 0., 0., 0.};
constexpr double kHomeTolerance = 0.1;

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

// The B601 MoveIt joint limits also apply to our direct JTC goals. For two
// zero-velocity knots the cubic peaks are 1.5*d/T and 6*d/T^2. Round T up.
constexpr double kPlanVelocity = 2.;
constexpr double kPlanAcceleration = 2.;
constexpr double kPosVelVelocity = 1.;  // Tightest B601 motor (J1-J3).
inline int64_t duration_ms(const ArmValues & from, const ArmValues & to, double peak)
{
  if (!(peak >= .001 && peak <= kPlanVelocity)) {throw std::invalid_argument("invalid speed");}
  const auto distance = largest_delta(from, to);
  const auto seconds = std::max({1., 1.5 * distance / peak,
      std::sqrt(6. * distance / kPlanAcceleration)});
  return static_cast<int64_t>(std::ceil(1000. * seconds));
}

struct Reading
{
  double stamp{};
  ArmValues position{}, velocity{}, measured{}, model{};
  int64_t source_ns{};
  uint64_t cycle{};
  double gripper{};
};

// Keep the measured snapshot for both live feedback and the terminal result.
// Never derive a correction trajectory or adjust the requested pose here.
struct PoseError
{
  ArmValues measured, target;
  double tolerance;
  Sampling sampling{Sampling::Strict};

  double limit(std::size_t joint) const
  {
    if (sampling == Sampling::MeasuredJ123) {
      if (joint == 1) {return .040;}
      if (joint == 2) {return .065;}
    }
    return sampling != Sampling::Strict && (joint == 0 || joint == 2) ?
           kMeasuredTolerance : tolerance;
  }

  ArmValues limits() const
  {
    ArmValues result{};
    for (size_t j = 0; j < result.size(); ++j) {result[j] = limit(j);}
    return result;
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
    uint8_t mask = 0;
    for (std::size_t j = 0; j < kArmDof; ++j) {
      if (limit(j) > tolerance && std::abs(measured[j] - target[j]) > tolerance) {
        mask |= 1u << j;
      }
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
    if (sampling == Sampling::RelaxJ13) {detail += "（J1、J3 为 0.055 rad）";}
    if (sampling == Sampling::MeasuredJ123) {
      detail += "（按实测姿态采样，J1 0.055、J2 0.040、J3 0.065 rad）";
    }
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
  std::string joints;
  for (std::size_t j = 0; j < kArmDof; ++j) {
    if (!(mask & (1u << j))) {continue;}
    if (!joints.empty()) {joints += "、";}
    joints += "J" + std::to_string(j + 1);
  }
  return "第 " + std::to_string(pose + 1) + " 姿 " + joints + " 超过 0.030 rad，待复核";
}

inline bool ready_for_next(
  const PoseError & previous, const ArmValues & reference, const ArmValues & velocity,
  double speed, double drift)
{
  return previous.within() && stationary(previous.measured, reference, velocity, speed, drift);
}

// POS_VEL only. First observe a small bounded region near the goal. This
// history never earns quiet time and none of it is copied into the fit.
struct PlateauObservation
{
  static constexpr double duration = 2., range = .005, speed = .10, gap = .050;
  static constexpr double settle = .30, window = .20, drift = .002;
  struct Point {double stamp; ArmValues q;};
  std::deque<Point> history;
  bool qualified{};
  size_t gaps{};

  bool admit(const Reading & r, const ArmValues & target)
  {
    if (!history.empty() && r.stamp - history.back().stamp > gap) {
      history.clear();
      ++gaps;
    }
    if (!stationary(r.position, target, r.velocity, speed, range)) {
      history.clear();
      return false;
    }
    history.push_back({r.stamp, r.position});
    while (history.size() > 1 && r.stamp - history[1].stamp >= duration) {history.pop_front();}
    if (history.size() > 2048) {throw std::runtime_error("静稳观察帧数异常");}
    if (r.stamp - history.front().stamp < duration) {return false;}
    auto low = r.position, high = r.position;
    for (const auto & p : history) {
      for (size_t j = 0; j < kArmDof; ++j) {
        low[j] = std::min(low[j], p.q[j]);
        high[j] = std::max(high[j], p.q[j]);
        if (high[j] - low[j] > range) {return false;}
      }
    }
    qualified = true;
    return true;
  }
};

// Source time, never executor ticks, earns settling and capture credit.
struct Capture
{
  double quiet_since{}, first{}, last{};
  ArmValues reference{};
  std::vector<Reading> samples;

  std::optional<PoseError> waiting;
  PlateauObservation observation;
  double longest{};
  ArmValues peaks{};
  std::array<size_t, kArmDof> fast{}, drifting{};

  std::string timeout_detail(size_t pose, double required, double speed, double drift, bool plateau) const
  {
    auto detail = "静稳或采样超时。第 " + std::to_string(pose + 1) + " 姿，" +
      (first ? "采样未完成" : "尚未开始采样") + "，最长连续静稳 " +
      std::to_string(longest) + " / " + std::to_string(required) + " s，已采 " +
      std::to_string(samples.size()) + " 帧。";
    if (plateau) {
      detail += observation.qualified ? "已通过位置观察。" : "未通过连续 2 s 位置观察。";
      detail += "反馈间隔超过 50 ms 共 " + std::to_string(observation.gaps) + " 次。";
    }
    detail += "速度上限 " + std::to_string(speed) + " rad/s，漂移上限 " +
      std::to_string(drift) + " rad。";
    for (size_t j = 0; j < kArmDof; ++j) {
      if (!fast[j] && !drifting[j]) {continue;}
      detail += " J" + std::to_string(j + 1) + " 超速 " + std::to_string(fast[j]) +
        " 帧，峰值 " + std::to_string(peaks[j]) + " rad/s，漂移超限 " +
        std::to_string(drifting[j]) + " 帧。";
    }
    return detail;
  }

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
      observation.history.clear();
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

  bool append(
    const Reading & r, double speed, double drift, double settle, double window,
    const ArmValues * plateau_target = nullptr)
  {
    if (!(r.stamp > 0) || !std::isfinite(r.stamp) || r.stamp < last ||
      (last && r.stamp - last >= .25))
    {
      throw std::runtime_error("state time jumped during capture");
    }
    if (last == r.stamp) {return false;}
    last = r.stamp;
    if (!quiet_since) {reference = r.position;}
    for (size_t j = 0; j < kArmDof; ++j) {
      const auto v = std::abs(r.velocity[j]);
      peaks[j] = std::max(peaks[j], v);
      if (v > speed) {++fast[j];}
      if (std::abs(r.position[j] - reference[j]) > drift) {++drifting[j];}
    }
    if (plateau_target && !observation.admit(r, *plateau_target)) {
      if (first) {throw std::runtime_error("短窗采样中位置不稳或反馈不连续");}
      quiet_since = 0;
      return false;
    }
    if (!stationary(r.position, reference, r.velocity, speed, drift)) {
      if (first) {
        for (size_t j = 0; j < kArmDof; ++j) {
          const auto v = std::abs(r.velocity[j]);
          const auto delta = std::abs(r.position[j] - reference[j]);
          if (!(v <= speed && delta <= drift)) {
            throw std::runtime_error("采样中检测到运动。J" + std::to_string(j + 1) +
                    " 速度 " + std::to_string(v) + " rad/s，漂移 " + std::to_string(delta) + " rad");
          }
        }
      }
      quiet_since = 0;
      return false;
    }
    if (!quiet_since) {quiet_since = r.stamp;}
    if (!first) {longest = std::max(longest, r.stamp - quiet_since);}
    if (r.stamp - quiet_since < settle) {return false;}
    if (!first) {first = r.stamp;}
    samples.push_back(r);
    if (r.stamp - first < window) {return false;}
    // The report is validated in nanoseconds. A rounded seconds timestamp
    // must never credit a window a few nanoseconds short.
    if (plateau_target && r.source_ns > 0 &&
      r.source_ns - samples.front().source_ns < std::llround(window * 1e9)) {return false;}
    if (plateau_target && samples.size() < 10) {
      throw std::runtime_error("连续短窗需要至少 10 帧独立反馈");
    }
    if (samples.size() < 5) {throw std::runtime_error("need five independent capture samples");}
    return true;
  }
};

}  // namespace microros_stm32h723_bridge::gravity_identification
