#include <cassert>
#include <chrono>
#include <string>
#include "microros_stm32h723_bridge/motor_mode_gate.hpp"

using microros_stm32h723_bridge::MotorModeGate;
using namespace std::chrono_literals;

static void check_protocol(uint8_t version)
{
  const auto now = MotorModeGate::Clock::now();
  MotorModeGate legacy;
  assert(legacy.allows_mit(0x7f, false, now, 1s));
  assert(!legacy.allows_mit(0x7f, true, now, 1s));
  legacy.discovered();
  assert(!legacy.allows_mit(0x7f, false, now, 1s));

  MotorModeGate::Snapshot status;
  status.protocol_version = version;
  status.boot_id = 12;
  status.source_stamp = 100;
  status.control_epoch = 3;
  status.verified_joint_mask = 0x7f;
  status.control_modes.fill(1);
  assert(!legacy.observe(status, now));
  assert(legacy.allows_mit(0x7f, true, now, 1s));
  assert(!legacy.allows_mit(0x7f, false, now + 1s, 1s));
  legacy.observe(status, now + 900ms);  // Replay does not refresh reception age.
  assert(!legacy.allows_mit(0x7f, false, now + 1s, 1s));

  const auto reject = [&](MotorModeGate::Snapshot changed) {
      MotorModeGate gate;
      gate.observe(changed, now);
      assert(!gate.allows_mit(0x7f, false, now, 1s));
    };
  auto changed = status;
  changed.control_modes[6] = 2;
  reject(changed);
  changed = status; changed.verified_joint_mask = 0x3f; reject(changed);
  changed = status; changed.owner_source_id = 99; reject(changed);
  changed = status; changed.lease_id = 1; reject(changed);
  changed = status; changed.switching = true; reject(changed);
  changed = status; changed.operation_state = 1; reject(changed);
  changed = status; changed.error_code = 12; reject(changed);
  changed = status; changed.fault_code = 11; reject(changed);
  changed = status; changed.protocol_version = 5; reject(changed);
  changed = status; changed.boot_id = 0; reject(changed);
  changed = status; changed.source_stamp = 0; reject(changed);
  changed = status; changed.control_epoch = 0; reject(changed);
  changed = status; changed.operation_state = 99; reject(changed);

  status.source_stamp++;
  legacy.observe(status, now + 1s);
  assert(legacy.allows_mit(0x7f, true, now + 1s, 1s));
  changed = status; changed.control_epoch--; changed.source_stamp++;
  legacy.observe(changed, now + 1s);
  assert(!legacy.allows_mit(0x7f, false, now + 1s, 1s));
  changed.source_stamp++;
  legacy.observe(changed, now + 1s);
  assert(!legacy.allows_mit(0x7f, false, now + 1s, 1s));
  changed.boot_id++;
  changed.source_stamp = 1;  // Source clock may restart with a new boot.
  assert(legacy.observe(changed, now + 2s));
  assert(legacy.allows_mit(0x7f, true, now + 2s, 1s));
  assert(!legacy.allows_mit(0, true, now + 2s, 1s));
  assert(!legacy.allows_mit(0x80, true, now + 2s, 1s));

  MotorModeGate stop;
  assert(stop.confirms_disable(10, 12, now, 1s));
  status.mode = 3;
  status.last_command_sequence = 9;
  stop.observe(status, now);
  assert(!stop.confirms_disable(10, 12, now, 1s));

  MotorModeGate retired;
  status.control_modes.fill(1);
  retired.observe(status, now);
  changed = status; changed.boot_id++; changed.source_stamp = 1;
  changed.control_modes[0] = 2;
  retired.observe(changed, now);
  status.source_stamp++;
  assert(!retired.observe(status, now + 500ms));
  assert(!retired.allows_mit(0x7f, true, now + 500ms, 1s));

  MotorModeGate many_boots;
  status.control_modes.fill(1); status.boot_id = 100; status.source_stamp = 1;
  many_boots.observe(status, now);
  for (unsigned index = 1; index <= 16; ++index) {
    status.boot_id++;
    assert(many_boots.observe(status, now));
    assert(many_boots.allows_mit(0x7f, true, now, 1s));
  }
  status.boot_id++;
  assert(many_boots.observe(status, now));
  assert(!many_boots.allows_mit(0x7f, true, now, 1s));
  status.boot_id--; status.source_stamp++;
  assert(!many_boots.observe(status, now));
  assert(!many_boots.allows_mit(0x7f, true, now, 1s));
  status.last_command_sequence = 11; status.source_stamp++;
  stop.observe(status, now);
  assert(!stop.confirms_disable(10, 12, now, 1s));
  status.disabled_verified = true; status.source_stamp++;
  stop.observe(status, now);
  assert(stop.confirms_disable(10, 12, now, 1s));
  assert(!stop.confirms_disable(10, 12, now + 1s, 1s));
  status.enabled_joint_mask = 1; status.source_stamp++;
  stop.observe(status, now);
  assert(!stop.confirms_disable(10, 12, now, 1s));
  status.enabled_joint_mask = 0; status.mode = 0; status.source_stamp++;
  stop.observe(status, now);
  assert(!stop.confirms_disable(10, 12, now, 1s));
}

static void check_mit_diagnostics()
{
  const auto now = MotorModeGate::Clock::now();
  MotorModeGate gate;
  assert(gate.age_ms(now) == -1);
  assert(gate.mit_rejection(0x41, false, now, 1s, true, 12, 4));
  MotorModeGate::Snapshot status;
  status.protocol_version = 4;
  status.boot_id = 12;
  status.control_epoch = 4;
  status.source_stamp = 100;
  status.verified_joint_mask = 0x7f;
  status.control_modes.fill(1);
  auto check = [&](MotorModeGate::Snapshot sample, const char * expected) {
      sample.source_stamp = ++status.source_stamp;
      gate.observe(sample, now);
      const auto * reason = gate.mit_rejection(0x41, true, now, 1s, true, 12, 4);
      if (expected) {assert(reason && std::string(reason) == expected);}
      else {assert(!reason);}
    };
  check(status, nullptr);
  auto changed = status; changed.protocol_version = 3; check(changed, "protocol 4 required");
  changed = status; changed.enabled_joint_mask = 2; check(changed, "unexpected enabled joint");
  changed = status; changed.verified_joint_mask = 0x41; check(changed, "unverified joint");
  assert(gate.allows_mit(0x41, true, now, 1s));  // Legacy partial mask.
  changed = status; changed.control_modes[2] = 2; check(changed, "drive mode mismatch");
  changed = status; changed.owner_source_id = 1; check(changed, "unexpected owner_source_id");
  changed = status; changed.lease_id = 5; check(changed, "unexpected lease_id");
  changed = status; changed.switching = true; check(changed, "drive switching");
  changed = status; changed.error_code = 8; check(changed, "firmware operation error");
  changed.fault_code = 8; check(changed, "CAN_TX");
  gate.observe(status, now + 900ms);  // Same stamp cannot erase the fault or renew its age.
  assert(gate.age_ms(now + 950ms) == 950);
  assert(std::string(gate.mit_rejection(0x41, true, now + 950ms, 1s)) == "CAN_TX");
  assert(std::string(gate.mit_rejection(0x41, true, now + 1s, 1s)) == "stale MotorControlStatus");
  changed.fault_code = 11; check(changed, "COMMAND_LOSS_LATCHED");
  changed.fault_code = 99; check(changed, "firmware fault");
  changed = status; changed.control_epoch++; check(changed, "control_epoch changed");
  changed = status; changed.boot_id++; check(changed, "boot_id changed");
}

static void check_pos_vel_diagnostics()
{
  const auto now = MotorModeGate::Clock::now();
  MotorModeGate::Snapshot status;
  status.protocol_version = 4;
  status.boot_id = 12;
  status.source_stamp = 100;
  status.control_epoch = 4;
  status.owner_source_id = 23;
  status.lease_id = 7;
  status.selected_joint_mask = status.verified_joint_mask = status.pos_vel_supported_mask = 0x41;
  status.control_modes[0] = status.control_modes[6] = 2;
  auto check = [&](const MotorModeGate::Snapshot & sample, const char * expected, int age_ms = 0) {
      MotorModeGate gate;
      gate.observe(sample, now);
      const auto at = now + std::chrono::milliseconds(age_ms);
      const auto * reason = gate.pos_vel_rejection(0x41, 23, 7, 12, 4, at, 1s);
      assert(gate.allows_pos_vel(0x41, 23, 7, 12, 4, at, 1s) == (expected == nullptr));
      if (expected) {assert(reason && std::string(reason) == expected);}
    };
  check(status, nullptr);
  check(status, "stale MotorControlStatus", 1000);
  auto changed = status; changed.lease_id = 0; check(changed, "lease revoked");
  changed = status; changed.lease_id++; check(changed, "lease_id changed");
  changed = status; changed.owner_source_id++; check(changed, "owner_source_id changed");
  changed = status; changed.control_epoch++; check(changed, "control_epoch changed");
  changed = status; changed.enabled_joint_mask = 2; check(changed, "unexpected enabled joint");
  changed = status; changed.control_modes[6] = 1; check(changed, "drive mode mismatch");
  changed = status; changed.fault_code = 11; check(changed, "firmware fault");
  changed = status; changed.error_code = 7; check(changed, "firmware operation error");
}

int main()
{
  check_mit_diagnostics();
  check_pos_vel_diagnostics();
  check_protocol(2);
  check_protocol(3);
  check_protocol(4);
}
