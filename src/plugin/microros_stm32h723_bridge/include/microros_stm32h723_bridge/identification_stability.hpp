// SPDX-License-Identifier: MIT
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "microros_stm32h723_bridge/managed_gravity.hpp"

namespace microros_stm32h723_bridge::gravity_identification
{
// Only the distance to the preview seed. Keep JTC segment joins and the
// wide-range approach corridor at kStartTolerance.
constexpr double kPreviewStartTolerance = .030;
constexpr double kStillVelocity = .020;

// A leg requires real displacement. Repeated velocity codes at a fixed
// position, a one-way move and an isolated out-and-back are not oscillation.
struct Reversals
{
  static constexpr int64_t observation_ns = 2000000000LL;
  double low{}, high{};
  int direction{};
  int64_t previous{}, last{}, inhibit_until{}, repeated_until{};

  bool observe(int64_t now, double q, bool first)
  {
    if (first) {low = high = q;}
    low = std::min(low, q);
    high = std::max(high, q);
    // Each full excursion restarts observation, even in the same direction.
    // Keep alternating directions separate from successive one-way steps.
    const int next = q - low > PlateauObservation::drift ? 1 :
      high - q > PlateauObservation::drift ? -1 : 0;
    if (next) {
      inhibit_until = now + observation_ns;
      if (next != direction) {
        if (previous && now - previous <= 3000000000LL) {repeated_until = inhibit_until;}
        previous = last;
      }
      last = now;
      direction = next;
      low = high = q;
    }
    return now < inhibit_until;
  }
};

// Used by the non-real-time manager before accepting an Action and again
// before its first JTC goal. Never credits callbacks or wall clock ticks.
struct StartCheck
{
  static constexpr int64_t duration_ns = 300000000, gap_ns = 50000000;
  static constexpr double span_limit = PlateauObservation::drift;
  std::array<Reversals, kArmDof> legs{};
  ArmValues low{}, high{};
  int64_t first{}, last{}, since{};
  uint64_t revision{};
  const char * reason{"feedback"};
  std::size_t axis{};  // 1-based, 0 when no single axis is responsible
  double value{};

  bool ready() const
  {
    return since && last - since >= duration_ns && last - first >= Reversals::observation_ns;
  }
  int64_t quiet_ms() const {return since ? std::min(duration_ns, last - since) / 1000000 : 0;}

  void interrupt(const char * why, std::size_t joint = 0, double measurement = 0.)
  {
    if (since) {++revision;}
    since = 0;
    reason = why;
    axis = joint;
    value = measurement;
  }

  void reset()
  {
    interrupt("feedback");
    first = last = 0;
    legs = {};
  }

  void observe(const Reading & r)
  {
    const auto now = r.source_ns;
    if (now <= 0 || now < last) {reset(); return;}
    for (std::size_t j = 0; j < kArmDof; ++j) {
      if (!std::isfinite(r.position[j]) || !std::isfinite(r.velocity[j]) ||
        !std::isfinite(r.measured[j])) {reset(); return;}
    }
    if (now == last) {return;}
    if (last && now - last > gap_ns) {
      interrupt("gap", 0, (now - last) * 1.e-6);
      // Missing observations cannot establish a reversal. A known active
      // inhibition, however, must not be cleared by losing a single frame.
      for (auto & leg : legs) {
        const auto saved = leg;
        leg = {};
        leg.inhibit_until = saved.inhibit_until;
        leg.repeated_until = saved.repeated_until;
      }
      last = 0;
    }
    // A cold stream can start in the middle of an apparently quiet half-cycle.
    // Build observation history concurrently with the 300 ms quiet check.
    if (!last) {first = now;}
    if (!since) {low = high = r.position;}
    std::size_t moving = 0, drifting = 0, reversing = 0, observing = 0;
    double speed = kStillVelocity, span = span_limit;
    for (std::size_t j = 0; j < kArmDof; ++j) {
      const auto q = r.position[j];
      const auto v = std::abs(r.velocity[j]);
      if (legs[j].observe(now, q, !last)) {
        if (now < legs[j].repeated_until) {reversing = j + 1;} else {observing = j + 1;}
      }
      low[j] = std::min(low[j], q);
      high[j] = std::max(high[j], q);
      if (v > speed) {moving = j + 1; speed = v;}
      if (high[j] - low[j] > span) {drifting = j + 1; span = high[j] - low[j];}
    }
    last = now;
    if (reversing) {interrupt("oscillation", reversing); return;}
    if (moving) {interrupt("speed", moving, speed); return;}
    if (drifting) {interrupt("span", drifting, span); return;}
    if (observing) {
      interrupt("observing", observing, (legs[observing - 1].inhibit_until - now) * 1.e-6);
      return;
    }
    if (!since) {since = now;}
    if (ready()) {reason = "ready"; axis = 0; value = 0.;}
    else if (last - since >= duration_ns) {
      reason = "history";
      axis = 0;
      value = (Reversals::observation_ns - (last - first)) * 1.e-6;
    } else if (!axis && !value) {reason = "warming";}
  }
};

// Descriptive only. No filtering, reweighting or change to fit acceptance.
// Use the final accepted samples, never the earlier observation or settle.
struct WindowStability
{
  ArmValues position_span{}, velocity_peak{}, velocity_rms{};
  ArmValues effort_std{}, effort_span{}, effort_slope{}, effort_half_delta{};
};

inline WindowStability window_stability(const std::vector<Reading> & rows)
{
  if (rows.size() < 2) {throw std::invalid_argument("力矩评价缺少独立帧");}
  WindowStability quality;
  auto qlo = rows.front().position, qhi = qlo;
  auto elo = rows.front().measured, ehi = elo;
  const auto start = rows.front().source_ns;
  const auto end = rows.back().source_ns;
  if (start <= 0 || end <= start) {throw std::invalid_argument("力矩评价源时间无效");}
  ArmValues mean{}, first{}, second{};
  double tmean = 0.;
  std::size_t nfirst = 0;
  int64_t last = 0;
  for (const auto & r : rows) {
    if (r.source_ns <= last) {throw std::invalid_argument("力矩评价源时间未递增");}
    last = r.source_ns;
    const auto dt = r.source_ns - start;
    tmean += dt * 1.e-9;
    const bool early = dt < (end - start) - dt;
    if (early) {++nfirst;}
    for (std::size_t j = 0; j < kArmDof; ++j) {
      const double q = r.position[j], v = std::abs(r.velocity[j]), e = r.measured[j];
      if (!std::isfinite(q) || !std::isfinite(v) || !std::isfinite(e)) {
        throw std::invalid_argument("力矩评价含非有限反馈");
      }
      qlo[j] = std::min(qlo[j], q);
      qhi[j] = std::max(qhi[j], q);
      elo[j] = std::min(elo[j], e);
      ehi[j] = std::max(ehi[j], e);
      quality.velocity_peak[j] = std::max(quality.velocity_peak[j], v);
      quality.velocity_rms[j] += v * v;
      // Center first. A constant non-binary torque must give exactly zero
      // variance, slope and half-window shift, even in an uneven window.
      const auto delta = e - rows.front().measured[j];
      mean[j] += delta;
      (early ? first : second)[j] += delta;
    }
  }
  tmean /= rows.size();
  for (auto & e : mean) {e /= rows.size();}
  double tt = 0.;
  for (const auto & r : rows) {
    const auto t = (r.source_ns - start) * 1.e-9 - tmean;
    tt += t * t;
    for (std::size_t j = 0; j < kArmDof; ++j) {
      const auto d = (r.measured[j] - rows.front().measured[j]) - mean[j];
      quality.effort_std[j] += d * d;
      quality.effort_slope[j] += t * d;
    }
  }
  for (std::size_t j = 0; j < kArmDof; ++j) {
    quality.position_span[j] = qhi[j] - qlo[j];
    quality.velocity_rms[j] = std::sqrt(quality.velocity_rms[j] / rows.size());
    quality.effort_span[j] = ehi[j] - elo[j];
    quality.effort_std[j] = std::sqrt(quality.effort_std[j] / rows.size());
    quality.effort_slope[j] /= tt;
    quality.effort_half_delta[j] = second[j] / (rows.size() - nfirst) - first[j] / nfirst;
  }
  return quality;
}
}  // namespace microros_stm32h723_bridge::gravity_identification
