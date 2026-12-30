// SPDX-License-Identifier: MIT
#include "microros_stm32h723_bridge/identification_task.hpp"

#include <algorithm>
#include <iomanip>
#include <random>
#include <sstream>

namespace microros_stm32h723_bridge::identification
{
namespace
{
std::string make_id()
{
  std::random_device device;
  std::ostringstream out;
  out << std::hex << std::setfill('0');
  for (int i = 0; i < 4; ++i) {out << std::setw(8) << device();}
  return out.str();
}

double field(const Json & cfg, const char * key, double fallback, double min, double max)
{
  if (!cfg.contains(key)) {return fallback;}
  const auto & entry = cfg.at(key);
  if (!entry.is_number()) {throw std::invalid_argument(key);}
  const auto value = entry.get<double>();
  if (!(value >= min && value <= max)) {throw std::invalid_argument(key);}
  return value;
}
}  // namespace

uint8_t Preview::trace_mode() const
{
  if (seed.pos_vel) {return wide() ? gi::kManagedPosVelWide : gi::kManagedPosVel;}
  if (wide()) {return gi::kManagedWide;}
  if (sampling == gi::Sampling::MeasuredJ123) {return gi::kManagedMeasuredJ123;}
  return sampling == gi::Sampling::RelaxJ13 ? gi::kManagedMeasured : gi::kManaged;
}

std::string Preview::anchor_issue(const Frame & f) const
{
  if (!f.admitted || f.pos_vel != seed.pos_vel || f.boot != seed.boot || f.epoch != seed.epoch ||
    f.source != seed.source || f.lease != seed.lease || f.speed_cap != seed.speed_cap ||
    compensation_state().revision.load() != revision)
  {
    return "驱动、会话或补偿参数已变化，请重新预览";
  }
  if (!(std::abs(f.gripper - seed.gripper) <= .001) ||
    !(std::abs(f.gripper_reference - seed.gripper_reference) <= 1e-6))
  {
    return "夹爪位置或参考值已变化，请重新预览";
  }
  for (size_t j = 0; j < gi::kArmDof; ++j) {
    const auto q = f.sample.position[j], origin = seed.sample.position[j];
    if (!(q >= origin - gi::kPreviewStartTolerance && q <= origin + gi::kPreviewStartTolerance)) {
      return "J" + std::to_string(j + 1) + " 预览起点偏差 " + std::to_string(std::abs(q - origin)) +
             " rad，要求 ≤ 0.030 rad，请重新预览";
    }
    if (!(std::abs(f.reference[j] - seed.reference[j]) <= 1.e-5)) {
      return "J" + std::to_string(j + 1) + " 轨迹参考值已变化，请重新预览";
    }
    if (!std::isfinite(f.sample.velocity[j]) || !std::isfinite(f.sample.measured[j])) {
      return "J" + std::to_string(j + 1) + " 反馈无效，请重新预览";
    }
  }
  return {};
}

void Preview::verify(const Frame & f) const
{
  const auto issue = anchor_issue(f);
  if (!issue.empty()) {throw std::runtime_error(issue);}
  for (size_t j = 0; j < gi::kArmDof; ++j) {
    const auto speed = std::abs(f.sample.velocity[j]);
    if (speed > gi::kStillVelocity) {
      throw std::runtime_error("J" + std::to_string(j + 1) + " 核验时速度绝对值 " +
              std::to_string(speed) + " rad/s，要求 ≤ 0.020 rad/s");
    }
    // Friction's first knot, unlike gravity's, is fixed by the confirmed sweep.
    if (!gravity() && std::abs(f.sample.position[j] - seed.sample.position[j]) > gi::kStartTolerance) {
      throw std::runtime_error("摩擦往返首段接缝偏差超过 0.003 rad，请重新预览");
    }
  }
}

Segment Preview::segment(Planner & planner, const Frame & from, size_t index) const
{
  if (gravity()) {
    return planner.gravity(from.sample.position, poses.at(index), from.gripper, wide(),
      index == 0, speed, effort, index + 1);
  }
  // Pin the exact endpoints and plateau schedule confirmed at preview.
  return planner.friction(seed.sample.position, from.gripper, axis, profile, effort);
}

Preview plan_task(
  Planner & planner, const std::string & kind, const Json & settings,
  const Frame & frame, bool live, const std::string & model_id)
{
  if ((kind != "gravity" && kind != "friction") || !settings.is_object() ||
    !frame.admitted || !frame.boot || !frame.epoch ||
    (!frame.pos_vel && !compensation_state().tracking.load()))
  {
    throw std::invalid_argument("请核对普通七轴轨迹、反馈和补偿控制器状态");
  }
  if (frame.pos_vel && (!std::isfinite(frame.speed_cap) || frame.speed_cap < .001)) {
    throw std::invalid_argument("POS_VEL 会话速度上限无效");
  }
  Preview plan;
  plan.kind = kind;
  plan.model_id = model_id;
  plan.live_scene = live;
  plan.seed = frame;
  {
    auto & state = compensation_state();
    std::lock_guard<std::mutex> transaction(state.transaction);
    if (!frame.pos_vel && (state.model_id.empty() || state.model_id != model_id)) {
      throw std::invalid_argument("MIT 重力控制器与规划所用的物理模型不一致");
    }
    plan.revision = state.revision.load();
    plan.learned_gravity = !frame.pos_vel && !plan.gravity() && state.learned;
    if (plan.learned_gravity) {plan.gravity_beta = state.beta;}
  }
  const auto & q = frame.sample.position;
  plan.verify(frame);
  for (const auto & entry : settings.items()) {
    const auto & key = entry.key();
    if (key == "profile" || key == "drive" || key == "max_effort_nm" || key == "timeout_ms" ||
      (plan.gravity() && (key == "pose_count" || key == "joint_mask" || key == "relax_j13" ||
      key == "sampling_policy" || key == "speed" || key == "settle_s" || key == "window_s")) ||
      (!plan.gravity() && key == "axis")) {continue;}
    throw std::invalid_argument("未知辨识参数 " + key);
  }
  if (settings.value("drive", "") != (frame.pos_vel ? "POS_VEL" : "MIT")) {
    throw std::invalid_argument("当前普通轨迹驱动与请求不符");
  }
  plan.profile = settings.value("profile", "standard");
  plan.effort = field(settings, "max_effort_nm", 10., .001, 28.);
  plan.timeout_ms = field(settings, "timeout_ms", 250., 1., 250.);
  if (plan.gravity()) {
    const double count = field(settings, "pose_count", 12, 12, 24);
    const double mask = field(settings, "joint_mask", gi::kFitAxes, 2, 62);
    if ((count != 12 && count != 24) || mask != int(mask) || (int(mask) & 1) ||
      (!plan.wide() && plan.profile != "standard") ||
      (settings.contains("relax_j13") && !settings.at("relax_j13").is_boolean()))
    {
      throw std::invalid_argument("姿态集、拟合轴或采样策略无效");
    }
    plan.count = size_t(count);
    plan.mask = uint32_t(mask);
    if (settings.value("relax_j13", false)) {plan.sampling = gi::Sampling::RelaxJ13;}
    if (settings.contains("sampling_policy")) {
      const auto & policy = settings.at("sampling_policy");
      if (plan.sampling != gi::Sampling::Strict) {
        throw std::invalid_argument("重复的采样策略");
      }
      if (policy == "measured_j123") {
        plan.sampling = gi::Sampling::MeasuredJ123;
      } else if (policy == "pos_vel_plateau" && frame.pos_vel) {
        plan.plateau = true;
      } else {
        throw std::invalid_argument("采样策略无效或与驱动不匹配");
      }
    }
    if (plan.sampling != gi::Sampling::Strict && (plan.wide() || frame.pos_vel)) {
      throw std::invalid_argument("仅 MIT 小行程允许放宽采样容差");
    }
    const auto cap = frame.pos_vel ? std::min(gi::kPosVelVelocity, double(frame.speed_cap)) :
      gi::kPlanVelocity;
    plan.speed = field(settings, "speed", std::min(.5, cap), .001, cap);
    using Obs = gi::PlateauObservation;
    plan.settle = field(settings, "settle_s", plan.plateau ? Obs::settle : 1.5, .01, 60.);
    plan.window = field(settings, "window_s", plan.plateau ? Obs::window : 1., .1, 60.);
    if (plan.plateau && (plan.settle != Obs::settle || plan.window != Obs::window)) {
      throw std::invalid_argument("连续短窗要求静稳 0.30 s、采样 0.20 s");
    }
    plan.poses = gi::gravity_poses(gi::kCenters, gi::kAmplitudes,
      plan.wide() ? &planner.wide : nullptr, plan.count);
  } else {
    const auto axis = field(settings, "axis", 0, 1, 6);
    if (!axis || axis != int(axis) || frame.pos_vel) {
      throw std::invalid_argument("摩擦辨识要求普通 MIT 和一个有效关节");
    }
    plan.count = 1;
    plan.axis = unsigned(axis) - 1;
    plan.mask = 1u << plan.axis;
    plan.poses = {q};
  }
  auto from = frame;
  double duration = 0, clearance = INFINITY, maximum = 0;
  auto segments = Json::array();
  for (size_t i = 0; i < plan.poses.size(); ++i) {
    const auto leg = plan.segment(planner, from, i);
    duration += leg.knots.back().seconds;
    clearance = std::min(clearance, leg.clearance);
    maximum = std::max(maximum, leg.peak_effort);
    auto row = Json{{"index", i + 1}, {"target", plan.poses[i]}, {"clearance_mm", leg.clearance},
      {"peak_effort_nm", leg.peak_effort}, {"duration_s", leg.knots.back().seconds}};
    if (plan.gravity()) {
      duration += plan.observation() + plan.settle + plan.window;
    } else {
      row["limits"] = {leg.low[plan.axis], leg.high[plan.axis]};
      auto targets = Json::array();
      for (const auto & w : plateaus(leg, plan.axis)) {
        if (targets.size() <= w.band) {targets.push_back(std::abs(w.speed));}
      }
      row["speeds"] = targets;
    }
    segments.push_back(row);
    from.sample.position = plan.poses[i];
  }
  plan.token = make_id();
  plan.summary = {{"preview_id", plan.token}, {"kind", kind}, {"model_id", model_id},
    {"drive", frame.pos_vel ? "POS_VEL" : "MIT"}, {"pose_count", plan.count},
    {"start_tolerance_rad", gi::kPreviewStartTolerance}, {"start_quiet_ms", 300},
    {"scene", live ? "move_group" : "local_moveit"}, {"start", q}, {"gripper_m", frame.gripper},
    {"segments", segments}, {"duration_s", duration}, {"clearance_mm", clearance},
    {"peak_effort_nm", maximum}, {"settings", settings}, {"valid_for_s", 120}};
  if (plan.gravity() && frame.pos_vel) {plan.summary["motor_speed_limit"] = frame.speed_cap;}
  if (plan.sampling == gi::Sampling::MeasuredJ123) {
    plan.summary["tolerance_by_joint_rad"] = gi::PoseError{{}, {}, .03, plan.sampling}.limits();
  }
  plan.summary["gravity_source"] = frame.pos_vel ? "none" :
    (plan.learned_gravity ? "regressor" : "urdf");
  if (plan.learned_gravity) {plan.summary["gravity_beta"] = plan.gravity_beta;}
  if (plan.gravity()) {
    const auto result = gi::design_quality(plan.poses, plan.mask);
    plan.summary["rank"] = result.rank;
    plan.summary["condition"] = result.condition;
    plan.summary["worst_fold_condition"] = result.worst_fold_condition;
    if (std::max(result.condition, result.worst_fold_condition) > 100) {
      throw std::invalid_argument("预览回归矩阵或留姿训练集条件数过高");
    }
  }
  plan.expires = Clock::now() + std::chrono::seconds(120);
  return plan;
}

Json gravity_report(const Preview & plan, const gi::GravityResult & r)
{
  return {{"schema", "rebotarm.identification.v2"}, {"kind", "gravity"}, {"source", "live"},
    {"model_id", plan.model_id}, {"basis", gi::kBasis}, {"beta", r.beta}, {"rank", r.rank},
    {"condition", r.condition}, {"pose_count", plan.count}, {"joint_mask", plan.mask},
    {"worst_fold_condition", r.worst_fold_condition}, {"peak_held_out", r.peak_held_out},
    {"held_out", r.held_out}, {"baseline", r.baseline}, {"rmse_per_joint", r.rmse},
    {"training_error", r.training_error}, {"baseline_error", r.baseline_error},
    {"validation_error", r.validation_error}, {"applicable", r.applicable}};
}

Json friction_report(const Preview & plan, const FrictionResult & r)
{
  auto rows = Json::array();
  for (unsigned j = 0; j < 6; ++j) {
    auto row = Json{{"name", "joint" + std::to_string(j + 1)}};
    if (j != plan.axis) {row["error"] = "本轮未测量";}
    else {
      row["count"] = r.count;
      row["span"] = r.span;
      row["rmse_nm"] = r.rmse;
      row["coulomb_nm"] = r.coulomb;
      row["viscous_nm_s_rad"] = r.viscous;
      if (!r.applicable) {row["error"] = r.message;}
    }
    rows.push_back(row);
  }
  auto bands = Json::array();
  for (const auto & b : r.bands) {
    bands.push_back({{"target", b.target}, {"speed", b.speed}, {"torque", b.torque},
      {"candidates", b.candidates}, {"edge", b.edge}, {"unstable", b.unstable},
      {"forward", b.forward}, {"reverse", b.reverse}, {"matched", b.matched}, {"count", b.count}});
  }
  return {{"schema", "rebotarm.identification.v2"}, {"kind", "friction"}, {"source", "live"},
    {"model_id", plan.model_id}, {"axis", plan.axis + 1}, {"profile", plan.profile},
    {"bands", bands}, {"joints", rows}, {"applicable", r.applicable}};
}
}  // namespace microros_stm32h723_bridge::identification
