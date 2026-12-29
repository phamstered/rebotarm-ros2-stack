// SPDX-License-Identifier: MIT
// Numeric phase IDs are kept for raw trace compatibility.
#pragma once

#include <cstdint>

namespace microros_stm32h723_bridge {
namespace gravity_identification {

// All six feedback channels. Independent of the regressor row selection.
constexpr uint32_t DEFAULT_JOINT_MASK = 0x3Fu;

// Coarse feedback.phase IDs are stable. Use state_json.stage for the detailed step.
constexpr uint8_t PHASE_IDLE = 0;
constexpr uint8_t PHASE_ARMING = 1;
constexpr uint8_t PHASE_ARMED = 2;
constexpr uint8_t PHASE_MOVING = 3;
constexpr uint8_t PHASE_HOLD_SETTLE = 4;
constexpr uint8_t PHASE_CAPTURING = 5;
constexpr uint8_t PHASE_FITTING = 6;
constexpr uint8_t PHASE_WRITING = 7;
constexpr uint8_t PHASE_ABORTING = 8;
constexpr uint8_t PHASE_DONE = 9;
constexpr uint8_t PHASE_FAILED = 10;
constexpr uint8_t PHASE_VERIFY_STOP = 11;

}  // namespace gravity_identification
}  // namespace microros_stm32h723_bridge
