// SPDX-License-Identifier: MIT
#include "microros_stm32h723_bridge/identification_planner.hpp"
#include <fstream>
#include <stdexcept>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_state/robot_state.h>
#include <srdfdom/model.h>
#include <urdf/model.h>

namespace microros_stm32h723_bridge::identification
{
namespace gi = gravity_identification;
namespace
{
std::string read_file(const std::string & path)
{
  std::ifstream file(path);
  if (!file) {throw std::runtime_error("缺少辨识模型文件 " + path);}
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

moveit::core::RobotModelPtr load_model(const std::string & physical, const std::string & config)
{
  auto robot = read_file(physical);
  const auto table = read_file(config + "/worktable.urdf");
  robot.insert(robot.rfind("</robot>"), table.substr(table.find("<link "),
    table.rfind("</robot>") - table.find("<link ")));
  auto model = std::make_shared<urdf::Model>();
  if (!model->initString(robot)) {throw std::invalid_argument("MoveIt 物理模型解析失败");}
  const auto link = model->getLink("worktable");
  const auto fixed = model->getJoint("worktable_fixed");
  const auto * box = link && link->collision ?
    dynamic_cast<const urdf::Box *>(link->collision->geometry.get()) : nullptr;
  const auto aligned = [](const urdf::Pose & pose, double z) {
      const auto & p = pose.position;
      const auto & r = pose.rotation;
      return p.x == 0 && p.y == 0 && p.z == z && r.x == 0 && r.y == 0 && r.z == 0;
    };
  if (!fixed || fixed->parent_link_name != "base_link" || fixed->type != urdf::Joint::FIXED ||
    !box || box->dim.x != 3. || box->dim.y != 3. || box->dim.z != 1.5 ||
    !aligned(link->collision->origin, -.75) || !aligned(fixed->parent_to_joint_origin_transform, 0.))
  {
    throw std::runtime_error("工作台必须与 base_link 的 z=0 齐平");
  }
  auto semantics = read_file(config + "/rebotarm.srdf");
  const std::string tag = "<robot name=\"rebotarm\">";
  semantics.replace(semantics.find(tag), tag.size(), "<robot name=\"" + model->getName() + "\">");
  auto srdf = std::make_shared<srdf::Model>();
  if (!srdf->initString(*model, semantics)) {throw std::runtime_error("SRDF 解析失败");}
  for (const auto & pair : srdf->getDisabledCollisionPairs()) {
    if ((pair.link1_ == "worktable" && pair.link2_ != "base_link") ||
      (pair.link2_ == "worktable" && pair.link1_ != "base_link"))
    {
      throw std::runtime_error("仅允许固定底座接触工作台");
    }
  }
  return std::make_shared<moveit::core::RobotModel>(model, srdf);
}
}  // namespace

struct Planner::Impl
{
  moveit::core::RobotModelPtr robot;
  // Build the immutable collision geometry once, before the first goal.
  // A new task thread must never rebuild the mesh BVHs inside the watchdog.
  planning_scene::PlanningSceneConstPtr base;
  planning_scene::PlanningSceneConstPtr scene;

  double checked_clearance(
    moveit::core::RobotState & point, const ArmValues & q, size_t pose) const
  {
    const auto h = gi::table::minimum(q);
    if (!(h.mm >= gi::table::kPlanMm)) {
      throw std::runtime_error(gi::table::violation(h, gi::table::kPlanMm, pose));
    }
    if (!point.satisfiesBounds(robot->getJointModelGroup("arm"), 1e-8) ||
      !scene->isStateValid(point))
    {
      throw std::runtime_error("MoveIt 检测到自碰撞、环境碰撞或越限，第 " +
        std::to_string(pose) + " 段");
    }
    return h.mm;
  }
};

Planner::Planner(const std::string & physical, const std::string & config)
: impl_(std::make_unique<Impl>())
{
  gi::table::verify_geometry(physical, ament_index_cpp::get_package_share_directory("rebotarm_gazebo"));
  impl_->robot = load_model(physical, config);
  const auto * arm = impl_->robot->getJointModelGroup("arm");
  const std::vector<std::string> names{"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
  if (!arm || arm->getVariableNames() != names) {throw std::runtime_error("MoveIt 六轴顺序错误");}
  impl_->base = std::make_shared<planning_scene::PlanningScene>(impl_->robot);
  impl_->scene = impl_->base;
  gravity_.initialize(physical, names);
  for (std::size_t j = 0; j < 6; ++j) {
    const auto bounds = gravity_.revolute_limits(j);
    hard[j] = {bounds.first, bounds.second};
  }
  wide = gi::wide_ranges(hard);
}
Planner::~Planner() = default;

void Planner::scene(const moveit_msgs::msg::PlanningScene & world)
{
  // Never import an external allowed-collision matrix or robot state.
  if (!world.robot_state.attached_collision_objects.empty()) {
    throw std::runtime_error("检测到附加物体，请先核对负载与几何");
  }
  if (!world.world.octomap.octomap.data.empty()) {
    throw std::runtime_error("当前场景包含动态占据地图，禁止使用静态辨识路径");
  }
  // Each reply is a complete snapshot. Always branch from the empty world,
  // never from the previous reply or a partially imported object list.
  if (world.world.collision_objects.empty()) {
    impl_->scene = impl_->base;
    return;
  }
  auto current = impl_->base->diff();
  for (const auto & object : world.world.collision_objects) {
    if (object.operation != object.ADD || !current->processCollisionObjectMsg(object)) {
      throw std::runtime_error("不能核验规划场景中的障碍物 " + object.id);
    }
  }
  impl_->scene = std::move(current);
}

ArmValues Planner::nominal(const ArmValues & q)
{
  auto g = gravity_.compute({q.begin(), q.end()});
  ArmValues result;
  std::copy_n(g.begin(), 6, result.begin());
  return result;
}

// Called on the Action worker only. A position accepted by JTC can be off
// the previewed path. Check the measured arm and fingers in the same scene.
double Planner::check_sample(const ArmValues & q, double opening, size_t pose) const
{
  if (!gi::inside(q, hard) || !(opening >= 0 && opening <= .0715)) {
    throw std::invalid_argument("实测采样姿态或夹爪开度无效");
  }
  moveit::core::RobotState point(impl_->robot);
  point.setToDefaultValues();
  point.setVariablePosition("gripper_finger_left_joint", opening);
  point.setJointGroupPositions(impl_->robot->getJointModelGroup("arm"), q.data());
  point.update();
  return impl_->checked_clearance(point, q, pose);
}

void Planner::plan(
  Segment & leg, double opening, const ArmRanges & limits, double effort, size_t pose)
{
  if (!std::isfinite(opening) || opening < 0 || opening > .0715 ||
    !(effort > 0. && effort <= 28.) || leg.knots.size() < 2)
  {
    throw std::invalid_argument("夹爪开度、力矩上限或路径无效");
  }
  moveit::core::RobotState start(impl_->robot);
  start.setToDefaultValues();
  start.setVariablePosition("gripper_finger_left_joint", opening);
  start.update();
  auto end = start, point = start;
  const auto * group = impl_->robot->getJointModelGroup("arm");
  leg.low = leg.high = leg.knots.front().q;
  for (size_t k = 1; k < leg.knots.size(); ++k) {
    const auto & a = leg.knots[k - 1];
    const auto & b = leg.knots[k];
    if (!gi::inside(a.q, limits) || !gi::inside(b.q, limits) || !(b.seconds > a.seconds)) {
      throw std::invalid_argument("路径时间或关节限位不符");
    }
    // Both zero-speed PTP knots, and every fixed single-axis sweep pair,
    // are monotone cubic Hermite segments. Check the full spatial image.
    for (size_t j = 0; j < 6; ++j) {
      const double delta = b.q[j] - a.q[j];
      leg.low[j] = std::min(leg.low[j], b.q[j]);
      leg.high[j] = std::max(leg.high[j], b.q[j]);
      const double ratio = delta ? (b.seconds - a.seconds) / delta : 0.;
      if ((!delta && (a.v[j] || b.v[j])) || a.v[j] * ratio < 0 || b.v[j] * ratio < 0 ||
        (a.v[j] + b.v[j]) * ratio > 3.000001)
      {
        throw std::invalid_argument("轨迹插值超出预览包络");
      }
    }
    start.setJointGroupPositions(group, a.q.data());
    end.setJointGroupPositions(group, b.q.data());
    const int n = std::max(1, int(std::ceil(gi::largest_delta(a.q, b.q) / gi::table::kGridRad)));
    for (int s = 0; s <= n; ++s) {
      start.interpolate(end, double(s) / n, point, group);
      point.update();
      ArmValues q{};
      point.copyJointGroupPositions(group, q.data());
      leg.clearance = std::min(leg.clearance, impl_->checked_clearance(point, q, pose));
      const auto g = nominal(q);
      for (size_t i = 0; i < 6; ++i) {
        if (!(std::abs(g[i]) <= gi::effort_limit(i, gi::kIdentificationEffortLimits[i], effort))) {
          throw std::runtime_error("第 " + std::to_string(pose) + " 段 J" +
            std::to_string(i + 1) + " 模型力矩超限");
        }
        leg.peak_effort = std::max(leg.peak_effort, std::abs(g[i]));
      }
    }
  }
}

Segment Planner::gravity(
  const ArmValues & from, const ArmValues & to, double opening, bool extended,
  bool first, double peak, double effort, size_t pose)
{
  const auto range = !extended ? hard : (first ? gi::wide_start_limits(from, hard, wide) : wide);
  if (extended && !gi::inside(to, wide)) {throw std::invalid_argument("大行程目标无效");}
  Segment leg;
  leg.knots = {{0, from, {}}, {gi::duration_ms(from, to, peak) * .001, to, {}}};
  plan(leg, opening, range, effort, pose);
  return leg;
}

Segment Planner::friction(
  const ArmValues & from, double opening, unsigned axis, const std::string & profile, double effort)
{
  const auto angle = from.at(axis);
  const auto bounds = hard.at(axis);
  const auto lo = bounds.lower, hi = bounds.upper;
  std::vector<SweepPoint> sweep;
  if (profile == "wide") {
    sweep = friction_sweep_wide(angle, lo, hi,
      identification_range(lo, hi, {lo + .01, hi - .01}).preview());
  } else if (profile == "triple") {
    sweep = friction_sweep_triple(angle, lo, hi, triple_friction_profile(angle, lo, hi));
  } else if (profile == "standard") {
    sweep = friction_sweep_directional(angle, lo, hi, friction_direction(angle, lo, hi));
  } else {throw std::invalid_argument("未知的摩擦辨识轨迹");}
  Segment leg;
  for (const auto & p : sweep) {
    Knot knot{p.time_s, from, {}};
    knot.q[axis] = p.position;
    knot.v[axis] = p.velocity;
    leg.knots.push_back(knot);
  }
  plan(leg, opening, hard, effort, 1);
  return leg;
}
}  // namespace microros_stm32h723_bridge::identification
