// SPDX-License-Identifier: MIT
#include "microros_stm32h723_bridge/friction_regression.hpp"
#include <map>
#include <numeric>

namespace microros_stm32h723_bridge::identification
{
namespace gi = gravity_identification;

std::vector<Plateau> plateaus(const Segment & path, unsigned axis)
{
  const auto & k = path.knots;
  if (axis >= 6 || k.size() < 17 || (k.size() - 1) % 4) {
    throw std::invalid_argument("invalid sweep or axis");
  }
  // Each move is a ramp, a constant-speed interval, braking and a dwell.
  // Only a one-sided sweep returns to its initial angle on move two.
  const bool approach = k[8].q[axis] != k[0].q[axis];
  std::vector<Plateau> out;
  size_t band = 0;
  for (size_t i = approach ? 5 : 1; i + 3 < k.size() - (approach ? 4 : 0); i += 4) {
    const auto v = k[i].v[axis];
    if (!out.empty() && std::abs(out.back().speed) != std::abs(v)) {++band;}
    if (v != k[i + 1].v[axis] || !v || !(k[i + 1].seconds > k[i].seconds)) {
      throw std::runtime_error("摩擦测量段缺少匀速窗口");
    }
    out.push_back({k[i].seconds, k[i + 1].seconds, v, band});
  }
  return out;
}

namespace
{
struct Point
{
  const gi::Reading * r;
  double speed;
};
struct Pair
{
  double speed, torque;
  size_t band;
};

bool close(double a, double b, unsigned j)
{
  const auto step = (j < 3 ? 20. : 60.) / 4095.;
  return std::abs(a - b) <= std::max({.008, step + 2.e-6,
    .1 * std::min(std::abs(a), std::abs(b))});
}

void sample(
  const std::vector<gi::Reading> & frames, unsigned j, double origin, const Plateau & w,
  std::vector<Point> & out, Band & stats)
{
  // Encoder slope and measured velocity must agree on both sides of a
  // candidate frame. Exclude reversal, acceleration and packet gaps.
  constexpr double span = .065;
  for (size_t i = 1; i + 1 < frames.size(); ++i) {
    const auto & r = frames[i];
    const auto t = r.stamp - origin;
    if (t < w.begin || t > w.end) {continue;}
    ++stats.candidates;
    if (t < w.begin + .04 + span || t > w.end - .04 - span) {++stats.edge; continue;}
    size_t lo = i - 1, hi = i + 1;
    while (lo && r.stamp - frames[lo].stamp < span) {--lo;}
    while (hi + 1 < frames.size() && frames[hi].stamp - r.stamp < span) {++hi;}
    if (frames[lo].stamp - origin < w.begin + .03 || frames[hi].stamp - origin > w.end - .03) {
      ++stats.edge;
      continue;
    }
    bool steady = true;
    double velocity = 0, observed = 0;
    for (size_t p = lo; p <= hi; ++p) {
      const auto & s = frames[p];
      if (p != lo) {
        const auto dt = s.stamp - frames[p - 1].stamp;
        if (!(dt > 0 && dt < .2)) {steady = false; break;}
        velocity += .5 * dt * (s.velocity[j] + frames[p - 1].velocity[j]);
      }
      for (size_t m = 0; m < 6; ++m) {
        if (m == j) {continue;}
        steady &= std::abs(s.velocity[m]) <= .02 && std::abs(s.position[m] - r.position[m]) <= .01;
      }
      steady &= s.velocity[j] * w.speed >= 0;
      if (std::abs(s.velocity[j]) >= .04) {++observed;}
    }
    if (!steady || observed < (hi - lo + 1) * .6) {continue;}
    const auto slope = [&](size_t a, size_t b) {
        return (frames[b].position[j] - frames[a].position[j]) / (frames[b].stamp - frames[a].stamp);
      };
    const double speed = slope(lo, hi);
    velocity /= frames[hi].stamp - frames[lo].stamp;
    if (!close(speed, w.speed, j) || !close(velocity, speed, j) ||
      !close(slope(lo, i), slope(i, hi), j) || !close(r.velocity[j], speed, j)) {continue;}
    out.push_back({&r, speed});
  }
}

void match(const std::vector<Point> & positive, const std::vector<Point> & negative,
  unsigned j, size_t band, std::vector<Pair> & pairs)
{
  std::multimap<double, Point> remaining;
  for (const auto & point : negative) {remaining.emplace(point.r->position[j], point);}
  for (const auto & a : positive) {
    double best = INFINITY;
    auto chosen = remaining.end();
    const double angle = a.r->position[j];
    for (auto it = remaining.lower_bound(angle - .01);
      it != remaining.end() && it->first <= angle + .01; ++it)
    {
      const auto & b = it->second;
      if (!close(a.speed, -b.speed, j) || !close(a.r->velocity[j], -b.r->velocity[j], j) ||
        gi::largest_delta(a.r->position, b.r->position) > .01) {continue;}
      double distance = 0.;
      for (int m = 0; m < 6; ++m) {
        const auto d = a.r->position[m] - b.r->position[m];
        distance += d * d;
      }
      if (distance < best) {chosen = it; best = distance;}
    }
    if (chosen == remaining.end()) {continue;}
    const auto & b = chosen->second;
    pairs.push_back({(a.speed - b.speed) * .5,
      (a.r->measured[j] - b.r->measured[j]) * .5, band});
    remaining.erase(chosen);
  }
}
}  // namespace

FrictionResult fit_friction(
  const std::vector<gi::Reading> & frames, const std::vector<Plateau> & windows,
  unsigned j, double origin)
{
  if (j >= 6 || windows.empty() || windows.back().band > 2 || frames.size() > 40000) {
    throw std::invalid_argument("摩擦测量窗口无效");
  }
  for (size_t i = 0; i < frames.size(); ++i) {
    const auto & r = frames[i];
    if (!std::isfinite(r.stamp) || (i && !(r.stamp > frames[i - 1].stamp &&
      r.stamp - frames[i - 1].stamp < .2)))
    {
      throw std::invalid_argument("摩擦反馈时间不连续");
    }
    for (size_t m = 0; m < 6; ++m) {
      if (!std::isfinite(r.measured[m]) || !std::isfinite(r.velocity[m]) ||
        !std::isfinite(r.position[m])) {throw std::invalid_argument("摩擦反馈无效");}
    }
  }
  FrictionResult fit;
  fit.bands.resize(windows.back().band + 1);
  std::vector<Pair> retained;
  double low = INFINITY, high = -INFINITY;
  for (size_t b = 0; b < fit.bands.size(); ++b) {
    auto & band = fit.bands[b];
    std::vector<Point> positive, negative;
    for (const auto & w : windows) {
      if (w.band != b) {continue;}
      band.target = std::abs(w.speed);
      sample(frames, j, origin, w, w.speed > 0 ? positive : negative, band);
    }
    band.forward = positive.size();
    band.reverse = negative.size();
    band.unstable = band.candidates - band.edge - band.forward - band.reverse;
    std::vector<Pair> pairs;
    match(positive, negative, j, b, pairs);
    band.matched = pairs.size();
    if (pairs.size() < 3) {continue;}
    std::vector<double> speeds, values;
    for (const auto & pair : pairs) {values.push_back(pair.torque);}
    const auto center = gi::median(values);
    for (auto & v : values) {v = std::abs(v - center);}
    const double cutoff = std::max(.015, 4.5 * gi::median(values));
    for (const auto & p : pairs) {
      if (std::abs(p.torque - center) > cutoff) {continue;}
      speeds.push_back(p.speed);
      band.torque += p.torque;
    }
    band.count = speeds.size();
    if (band.count) {band.speed = gi::median(speeds); band.torque /= band.count;}
    if (band.count < 3) {continue;}
    for (const auto & p : pairs) {
      if (std::abs(p.torque - center) <= cutoff) {retained.push_back(p);}
    }
    low = std::min(low, band.speed);
    high = std::max(high, band.speed);
  }
  fit.count = retained.size();
  fit.span = high > low ? high - low : 0;
  if (fit.span < .05 - 1e-6 || fit.count < 6) {
    fit.message = "需要至少两档各三对且实测速率相差 ≥0.05 rad/s";
    return fit;
  }
  double x = 0, y = 0, covariance = 0, variance = 0;
  for (const auto & p : retained) {x += p.speed; y += p.torque;}
  x /= retained.size();
  y /= retained.size();
  for (const auto & p : retained) {
    covariance += (p.speed - x) * (p.torque - y);
    variance += (p.speed - x) * (p.speed - x);
  }
  fit.viscous = covariance / variance;
  fit.coulomb = y - fit.viscous * x;
  if (fit.viscous < 0. && fit.viscous >= -1e-8) {fit.viscous = 0.;}
  if (fit.coulomb < 0. && fit.coulomb >= -1e-8) {fit.coulomb = 0.;}
  for (const auto & p : retained) {
    const double e = p.torque - fit.coulomb - fit.viscous * p.speed;
    fit.rmse += e * e;
  }
  fit.rmse = std::sqrt(fit.rmse / retained.size());
  fit.applicable = std::isfinite(fit.rmse) && fit.coulomb >= 0 && fit.viscous >= 0 && y > 1e-8;
  fit.message = fit.applicable ? "配对拟合完成，待人工复核" : "摩擦系数、方向或信号异常";
  if (fit.applicable && fit.rmse > std::max(1.e-8, fit.viscous * fit.span)) {
    fit.applicable = false;
    fit.message = "黏性力矩变化小于残差 RMSE，仅供诊断，请复核实测速率和配对离散度";
  }
  return fit;
}
}  // namespace microros_stm32h723_bridge::identification
