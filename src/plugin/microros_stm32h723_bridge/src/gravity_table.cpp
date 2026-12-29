// SPDX-License-Identifier: MIT
#include "microros_stm32h723_bridge/gravity_table.hpp"

#include <urdf/model.h>
#include "microros_stm32h723_bridge/gravity_trace.hpp"

namespace microros_stm32h723_bridge::gravity_identification::table
{
namespace
{
bool same(const urdf::Vector3 & v, double x, double y, double z)
{
  return std::abs(v.x - x) < 1e-10 && std::abs(v.y - y) < 1e-10 &&
         std::abs(v.z - z) < 1e-10;
}

bool same_frame(const urdf::Pose & pose, const Body & b)
{
  if (!same(pose.position, b.xyz[0] / 1000., b.xyz[1] / 1000., b.xyz[2] / 1000.)) {
    return false;
  }
  for (int j = 0; j < 3; ++j) {
    const auto & col = b.rotation[j];
    const urdf::Vector3 axis(j == 0, j == 1, j == 2);
    if (!same(pose.rotation * axis, col[0], col[1], col[2])) {return false;}
  }
  return true;
}

bool same_joint(const urdf::Joint & j, const Body & b)
{
  const char * parent = b.parent ? bodies[b.parent - 1].link : "base_link";
  if (j.parent_link_name != parent || j.child_link_name != b.link ||
    !same_frame(j.parent_to_joint_origin_transform, b)) {return false;}
  if (b.spin) {
    return j.type == urdf::Joint::REVOLUTE && !j.mimic && same(j.axis, 0, 0, b.spin);
  }
  if (std::string(b.link).find("gripper_finger_") == 0) {
    return j.type == urdf::Joint::PRISMATIC && same(j.axis, 1, 0, 0) && j.limits &&
           j.limits->lower == 0 && j.limits->upper == .0715 &&
           (!j.mimic || (j.mimic->joint_name == "gripper_finger_left_joint" &&
           j.mimic->multiplier == 1 && j.mimic->offset == 0));
  }
  return j.type == urdf::Joint::FIXED;
}

bool same_collision(const urdf::Link & link, const Body & b, const std::string & share)
{
  if (b.radius > 0) {return link.collision_array.empty() && link.visual_array.empty();}
  const auto & c = link.collision;
  if (!c || link.collision_array.size() != 1 || !same(c->origin.position, 0, 0, 0) ||
    !same(c->origin.rotation * urdf::Vector3(1, 0, 0), 1, 0, 0) ||
    !same(c->origin.rotation * urdf::Vector3(0, 1, 0), 0, 1, 0))
  {
    return false;
  }
  const auto * mesh = dynamic_cast<const urdf::Mesh *>(c->geometry.get());
  return mesh && same(mesh->scale, 1, 1, 1) &&
         mesh->filename == std::string("package://rebotarm_gazebo/meshes/") + b.mesh &&
         gravity_trace::fingerprint(share + "/meshes/" + b.mesh) == b.digest;
}
}  // namespace

void verify_geometry(const std::string & urdf_path, const std::string & gazebo_share)
{
  urdf::Model model;
  if (!model.initFile(urdf_path) || !model.getRoot() || model.getRoot()->name != "base_link" ||
    model.links_.size() != std::size(bodies) + 1 || model.joints_.size() != std::size(bodies))
  {
    throw std::invalid_argument("桌面净空检查要求已核验的 B601 base_link 和完整运动链");
  }
  for (const auto & b : bodies) {
    const auto joint = model.getJoint(b.joint);
    const auto link = model.getLink(b.link);
    if (!joint || !link || !same_joint(*joint, b) || !same_collision(*link, b, gazebo_share)) {
      throw std::invalid_argument(std::string("桌面净空模型与实际 URDF 或碰撞网格不匹配，") + b.link);
    }
  }
}
}  // namespace microros_stm32h723_bridge::gravity_identification::table
