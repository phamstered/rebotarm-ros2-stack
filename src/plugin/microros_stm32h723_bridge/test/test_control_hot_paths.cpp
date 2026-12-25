// Measure C++ heap calls in the actual callback and model. DDS, the ROS
// executor, Eigen's C allocator, and lifecycle transitions are outside scope.
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <new>
#include <stdexcept>
#include <vector>

#include "microros_stm32h723_bridge/gravity_compensation.hpp"
#include "microros_stm32h723_bridge/micro_ros_system.hpp"

static thread_local size_t allocations = 0;
static thread_local bool count_allocations = false;
void * operator new(std::size_t size)
{
  if (count_allocations) {++allocations;}
  if (auto * result = std::malloc(size ? size : 1)) {return result;}
  throw std::bad_alloc();
}
void * operator new[](std::size_t size) {return ::operator new(size);}
void operator delete(void * ptr) noexcept {std::free(ptr);}
void operator delete[](void * ptr) noexcept {std::free(ptr);}
void operator delete(void * ptr, std::size_t) noexcept {std::free(ptr);}
void operator delete[](void * ptr, std::size_t) noexcept {std::free(ptr);}

namespace microros_stm32h723_bridge
{
struct MicroRosSystemTestAccess
{
  static void exercise_feedback()
  {
    MicroRosSystem system;
    system.joint_names_ = {"joint1", "gripper_finger_left_joint"};
    system.configured_protocol_indices_ = {0, 6};
    system.position_scales_.fill(1.);
    system.position_scales_[6] = -.01;
    system.position_offsets_[6] = .01;
    auto input = std::make_shared<sensor_msgs::msg::JointState>();
    input->name = {"joint1", "joint2", "gripper_finger_left_joint"};
    input->position = {1., 2., .5};
    input->velocity = {1., 2., 3.};
    input->effort = {10., 20., 30.};
    system.joint_state_callback(input);
    assert(system.feedback_.valid && system.feedback_.position[0] == 1.);
    assert(system.feedback_.position[6] == .005 && system.feedback_.velocity[6] == -.03);
    assert(system.feedback_.effort[6] == 30.);
    std::swap(input->name[0], input->name[2]);
    system.joint_state_callback(input);
    assert(system.feedback_.position[0] == .5 && system.feedback_.position[6] == 0.);
    assert(system.feedback_.effort[6] == 10.);
    const auto valid = system.feedback_.received_at;
    const auto order = input->name;
    for (const auto & invalid : {"joint1", "wrong_joint"}) {
      input->name[0] = invalid;
      system.joint_state_callback(input);
      assert(system.feedback_.received_at == valid && system.feedback_names_ == order);
    }
    input->name = order;
    input->name[1] = "joint1";  // All required names still exist, but one is duplicated.
    system.joint_state_callback(input);
    assert(system.feedback_.received_at == valid && system.feedback_names_ == order);
    input->name = order;
    input->velocity[2] = std::numeric_limits<double>::infinity();
    system.joint_state_callback(input);
    assert(system.feedback_.received_at == valid);
    input->velocity[2] = 1.;
    allocations = 0;
    count_allocations = true;
    for (unsigned i = 0; i < 10000; ++i) {
      input->position[2] = i;
      system.joint_state_callback(input);
    }
    count_allocations = false;
    assert(allocations == 0 && system.feedback_.position[0] == 9999.);
    std::cout << "10000 feedback callbacks, C++ allocations: " << allocations << '\n';
  }
};
}  // namespace microros_stm32h723_bridge

int main()
{
  using namespace microros_stm32h723_bridge;
  MicroRosSystemTestAccess::exercise_feedback();
  GravityCompensation model;
  model.initialize(TEST_URDF, {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"});
  std::vector<double> q{.1, -.3, -.2, 0, .05, 0};
  const auto reference = model.compute(q);
  std::vector<double> effort(6), wrong(3);
  try {
    model.compute_into(q, wrong);
    assert(false);
  } catch (const std::runtime_error &) {}
  const auto * storage = effort.data();
  allocations = 0;
  count_allocations = true;
  for (unsigned i = 0; i < 10000; ++i) {
    q[2] = i % 2 ? -.2 : -.4;
    model.compute_into(q, effort);
    for (double value : effort) {assert(std::isfinite(value));}
  }
  count_allocations = false;
  assert(storage == effort.data() && allocations == 0 && effort == reference);
  std::cout << "10000 gravity calls, C++ allocations: " << allocations << '\n';
}
