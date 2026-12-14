#pragma once
#include "easy_debug_bridge/trajectory_drive_core.hpp"
#include <rclcpp/rclcpp.hpp>
#include <memory>

namespace easy_debug_bridge {
class ControllerRegistry;
class MotorControl;
class TrajectoryDriveRegistry {
 public:
  struct Snapshot {
    TrajectoryDriveCore drive;
    motor_v2::Cache firmware;
    bool controllers_fresh{}, effort_active{};
    motor_v2::Time at, hold_started{};
    bool holding() const { return hold_started != motor_v2::Time{} && drive.holding(firmware, at, hold_started); }
    std::string error(uint32_t mask) const { return drive.error(firmware, at, mask, controllers_fresh, effort_active); }
    std::string json() const;
    std::string identity() const;
  };
  TrajectoryDriveRegistry(rclcpp::Node &node, std::shared_ptr<ControllerRegistry> controllers, MotorControl &motor);
  ~TrajectoryDriveRegistry();
  Snapshot snapshot() const;
  // Asynchronous, bounded request. Completion must use fresh plugin + firmware
  // feedback, never the Trigger response alone. No DISABLE fallback.
  void request_hold(const std::string &expected_identity);
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
