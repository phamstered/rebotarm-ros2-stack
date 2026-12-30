// SPDX-License-Identifier: MIT
#pragma once

#include <nlohmann/json.hpp>
#include "microros_stm32h723_bridge/friction_regression.hpp"
#include "microros_stm32h723_bridge/gravity_regressor.hpp"
#include "microros_stm32h723_bridge/identification_manager.hpp"
#include "microros_stm32h723_bridge/identification_stability.hpp"

namespace microros_stm32h723_bridge::identification
{
using Json = nlohmann::json;
namespace gi = gravity_identification;
struct Preview
{
  std::string kind, profile, token, model_id;
  size_t count{12};
  uint32_t mask{gi::kFitAxes};
  unsigned axis{0};
  double speed{.5}, effort{10.}, settle{1.5}, window{1.}, timeout_ms{250.};
  gi::Sampling sampling{gi::Sampling::Strict};
  bool plateau{};
  double drift() const {return plateau ? gi::PlateauObservation::drift : .01;}
  double observation() const {return plateau ? gi::PlateauObservation::duration : 0.;}
  bool live_scene{};
  uint64_t revision{};
  bool learned_gravity{};
  gi::Parameters gravity_beta{};
  Frame seed{};
  Clock::time_point expires{};
  std::vector<ArmValues> poses;
  Json summary;
  bool gravity() const {return kind == "gravity";}
  bool wide() const {return profile == "wide";}
  uint8_t trace_mode() const;
  std::string anchor_issue(const Frame & current) const;
  void verify(const Frame & current) const;
  Segment segment(Planner & planner, const Frame & from, size_t index) const;
};

Preview plan_task(
  Planner & planner, const std::string & kind, const Json & settings,
  const Frame & frame, bool live, const std::string & id);
Json gravity_report(const Preview & plan, const gi::GravityResult & result);
Json friction_report(const Preview & plan, const FrictionResult & result);
}  // namespace microros_stm32h723_bridge::identification
