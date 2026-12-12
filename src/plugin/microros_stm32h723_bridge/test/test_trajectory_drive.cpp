#include <cassert>
#include <limits>
#include "microros_stm32h723_bridge/trajectory_drive.hpp"
using namespace microros_stm32h723_bridge;
using namespace std::chrono_literals;
int main()
{
  const auto now = MotorModeGate::Clock::now();
  MotorModeGate::Snapshot status;
  status.protocol_version = 4; status.boot_id = 11; status.control_epoch = 3;
  status.source_stamp = 100; status.owner_source_id = 27; status.lease_id = 5;
  status.selected_joint_mask = 0x41; status.verified_joint_mask = 0x7f;
  status.pos_vel_supported_mask = 0x7f; status.control_modes.fill(2);
  status.position_min.fill(-3); status.position_max.fill(3); status.velocity_limit_max.fill(1);
  MotorModeGate gate;
  gate.observe(status, now);
  auto allowed = [&](MotorModeGate & g) {return g.allows_pos_vel(0x41, 27, 5, 11, 3, now, 1s);};
  assert(allowed(gate));
  assert(!gate.allows_pos_vel(0x41, 27, 5, 11, 3, now + 1s, 1s));
  assert(!gate.allows_pos_vel(0x41, 27, 0, 11, 3, now, 1s));
  assert(!gate.allows_pos_vel(1, 27, 5, 11, 3, now, 1s));
  const auto rejects = [&](MotorModeGate::Snapshot changed) {
      MotorModeGate other; other.observe(changed, now); assert(!allowed(other));
    };
  auto c = status; c.boot_id++; rejects(c);
  c = status; c.control_epoch++; rejects(c);
  c = status; c.owner_source_id++; rejects(c);
  c = status; c.lease_id++; rejects(c);
  c = status; c.control_modes[6] = 1; rejects(c);
  c = status; c.enabled_joint_mask = 2; rejects(c);
  c = status; c.selected_joint_mask = 1; rejects(c);
  c = status; c.pos_vel_supported_mask = 1; rejects(c);
  c = status; c.verified_joint_mask = 1; rejects(c);
  c = status; c.switching = true; rejects(c);
  c = status; c.fault_code = 11; rejects(c);
  c = status; c.error_code = 12; rejects(c);
  c = status; c.operation_state = 1; rejects(c);

  TrajectoryDrive::Values q{}, dq{}, effort{}, scale{}, offset{}, lo{}, hi{}, cap{};
  scale.fill(1); lo.fill(-2.8); hi.fill(2.8); cap.fill(.2);
  // Calibrated prismatic gripper: metres -> motor rad, negative direction.
  scale[6] = -.01; offset[6] = .02; lo[6] = 0; hi[6] = .05; cap[6] = .002;
  q[0] = -.3; dq[0] = -.1; q[6] = .03; dq[6] = -.001;
  TrajectoryDrive::PosVelFrame frame;
  std::string error;
  const auto encode = [&] {return TrajectoryDrive::encode_pos_vel(
      0x41, q, dq, effort, scale, offset, lo, hi, cap, status, frame, error);};
  assert(encode());
  assert(std::abs(frame.position[0] + .3F) < 1e-6F);
  assert(std::abs(frame.position[6] + 1.F) < 1e-6F);
  assert(std::abs(frame.velocity_limit[6] - .2F) < 1e-6F);
  for (std::size_t i = 1; i < 6; ++i) {
    assert(frame.position[i] == 0 && frame.velocity_limit[i] == 0);
  }
  dq.fill(0); assert(encode()); assert(frame.velocity_limit[0] > 0); // Arrival still holds.
  q[0] = -2.8; status.position_min[0] = -2.8F;
  assert(encode()); // Same on-wire float32 endpoint, not a false precision rejection.
  q[0] = -2.81; assert(!encode()); q[0] = 0;
  effort[0] = .1; assert(!encode()); effort[0] = 0;
  dq[0] = .21; assert(!encode()); dq[0] = 0;
  cap[6] = .02; assert(!encode()); cap[6] = .002;
  scale[6] = 0; assert(!encode()); scale[6] = -.01;
  q[6] = std::numeric_limits<double>::quiet_NaN(); assert(!encode());
  for (std::size_t i = 0; i < 7; ++i) {
    assert(frame.position[i] == 0 && frame.velocity_limit[i] == 0);
  }
  assert(!error.empty());
  TrajectoryDrive::Values seed{};
  q.fill(0); lo.fill(-3.14); hi.fill(0); lo[6] = 0; hi[6] = .05;
  q[1] = .0043869; q[2] = .0028610; q[6] = -.000131;
  assert(TrajectoryDrive::initial_targets(127, q, lo, hi, seed, error));
  assert(seed[1] == 0 && seed[2] == 0 && seed[6] == 0);
  // Measurements remain unchanged; commanded goals still have strict bounds.
  assert(q[1] > 0 && q[6] < 0);
  q[0] = .0101;
  assert(!TrajectoryDrive::initial_targets(127, q, lo, hi, seed, error));
  assert(error.find("joint1") != std::string::npos);
  q[0] = 0; q[6] = -.000201;
  assert(!TrajectoryDrive::initial_targets(127, q, lo, hi, seed, error));
  assert(error.find("joint7") != std::string::npos);
  q[6] = 0; q[2] = std::numeric_limits<double>::quiet_NaN();
  assert(!TrajectoryDrive::initial_targets(127, q, lo, hi, seed, error));
  // Unselected joints cannot contaminate the startup seed.
  assert(TrajectoryDrive::initial_targets(0x41, q, lo, hi, seed, error));
  assert(seed[2] == 0);

  // At full closure the measured raw motor position is the float immediately
  // above the firmware maximum. The physical jaw coordinate remains >= 0 m.
  const float closed_motor = 0.49725341796875f;
  const float max_motor = std::nextafter(closed_motor, 0.f);
  scale[6] = -0.008612826752; offset[6] = 0.004282757541;
  cap[6] = .2 * std::abs(scale[6]); lo[6] = 0; hi[6] = .05;
  status.position_min[6] = -7.80431795f; status.position_max[6] = max_motor;
  q[6] = closed_motor * scale[6] + offset[6];
  const auto fit_seed = [&] {return TrajectoryDrive::fit_measured_pos_vel(
      0x41, seed, scale, offset, lo, hi, status, error);};
  assert(TrajectoryDrive::initial_targets(0x41, q, lo, hi, seed, error));
  assert(fit_seed());
  assert(seed[6] == max_motor * scale[6] + offset[6] && seed[6] > q[6]);
  assert(encode() && frame.position[6] == max_motor);
  q[6] = 0; assert(encode() && frame.position[6] == max_motor);
  q[6] = -1e-13; assert(!encode());
  q[6] = 0;
  status.position_max[6] = std::nextafter(max_motor, 0.f);  // Two ULP.
  assert(!encode());
  assert(TrajectoryDrive::initial_targets(0x41, q, lo, hi, seed, error));
  assert(!fit_seed());
  status.position_max[6] = max_motor;
  lo[6] = -.001;  // Ordinary interior goal with the same raw error must fail.
  assert(!encode());
  assert(fit_seed());  // Valid measured holding seed only.
  lo[6] = 0; cap[6] = 2 * std::abs(scale[6]);
  assert(!encode());  // Inward projection cannot hide an excessive speed cap.
  cap[6] = .2 * std::abs(scale[6]);
  // Mirror the calibration to exercise the lower motor boundary, positive
  // scale, and both signs of the zero-metre URDF endpoint.
  scale[6] = -scale[6];
  status.position_min[6] = -max_motor; status.position_max[6] = 7.80431795f;
  assert(encode() && frame.position[6] == -max_motor);
  q[6] = -closed_motor * scale[6] + offset[6];
  assert(TrajectoryDrive::initial_targets(0x41, q, lo, hi, seed, error));
  assert(fit_seed() && seed[6] == -max_motor * scale[6] + offset[6]);
  status.position_min[6] = std::nextafter(-max_motor, 0.f);
  assert(!encode());
  assert(TrajectoryDrive::initial_targets(0x41, q, lo, hi, seed, error));
  assert(!fit_seed());
}
