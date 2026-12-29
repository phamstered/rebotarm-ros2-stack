// SPDX-License-Identifier: MIT
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>

#include "microros_stm32h723_bridge/gravity_identification_fit.hpp"
#include "microros_stm32h723_bridge/gravity_table_geometry.hpp"

namespace microros_stm32h723_bridge::gravity_identification::table
{
// Infinite plane z=0 in base_link. The bolted base is the sole exclusion.
// The generator bounds the distance from any arm axis to any enclosed point
// by 1200 mm. From the closest grid node the maximum vertical displacement
// is 6 * 1200 * 0.005 / 2 = 18 mm, even when all six joints turn together.
constexpr double kGridRad = .005;
constexpr double kPlanMm = 80.;
constexpr double kLiveMm = 60.;
static_assert(kPlanMm - kArmDof * 1200 * kGridRad / 2 > kLiveMm);
constexpr char kTag[] = "TABLE_Z0_V2";

struct Clearance
{
  const char * link;
  double mm;
};

struct Row
{
  double x, y, z, height;
  double dot(const double v[3]) const {return x * v[0] + y * v[1] + z * v[2];}
};

// Only the last spatial row of each rigid transform is needed. The minimum
// of z over a box is at a corner. The two finger boxes include full travel.
inline Clearance minimum(const ArmValues & q)
{
  for (double angle : q) {
    if (!std::isfinite(angle)) {return {"invalid", -INFINITY};}
  }
  std::array<Row, std::size(bodies) + 1> frames;
  frames[0] = {0., 0., 1., 0.};
  Clearance result{"", INFINITY};
  for (std::size_t i = 0; i < std::size(bodies); ++i) {
    const auto & b = bodies[i];
    const Row & parent = frames[b.parent];
    Row & r = frames[i + 1];
    const double x = parent.dot(b.rotation[0]), y = parent.dot(b.rotation[1]);
    r = {x, y, parent.dot(b.rotation[2]), parent.height + parent.dot(b.xyz)};
    if (b.spin) {
      const double angle = q.at(i) * b.spin;
      const double c = std::cos(angle), s = std::sin(angle);
      r.x = x * c + y * s;
      r.y = y * c - x * s;
    }
    const double z = r.height - b.radius +
      std::min(r.x * b.low[0], r.x * b.high[0]) +
      std::min(r.y * b.low[1], r.y * b.high[1]) +
      std::min(r.z * b.low[2], r.z * b.high[2]);
    if (!std::isfinite(z)) {return {b.link, -INFINITY};}
    if (z < result.mm) {result = {b.link, z};}
  }
  return result;
}

inline std::string violation(Clearance h, double limit, std::size_t destination = 0)
{
  const auto target = destination ? "第 " + std::to_string(destination) + " 姿，" : "";
  return target + (limit == kPlanMm ? "路径预检" : "实测姿态") + "桌面净空不足，" +
         h.link + " 包络 " + std::to_string(h.mm) + " mm，要求至少 " +
         std::to_string(static_cast<int>(limit)) + " mm（base_link z=0）";
}

inline void require_clearance(const ArmValues & q, double limit, std::size_t destination = 0)
{
  const auto h = minimum(q);
  if (!(h.mm >= limit)) {throw std::runtime_error(violation(h, limit, destination));}
}

// Configuration only. Never parse XML or read meshes on the command path.
void verify_geometry(const std::string & urdf_path, const std::string & gazebo_share);
}  // namespace microros_stm32h723_bridge::gravity_identification::table
