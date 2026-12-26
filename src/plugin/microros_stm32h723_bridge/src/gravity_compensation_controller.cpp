#include "microros_stm32h723_bridge/gravity_compensation_controller.hpp"
#include "microros_stm32h723_bridge/mit_effort_limits.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <utility>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace microros_stm32h723_bridge
{

controller_interface::CallbackReturn GravityCompensationController::on_init()
{
  try {
    const auto joints = auto_declare<std::vector<std::string>>(
      "joints", {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"});
    auto_declare<std::string>("model_urdf_path", "");
    auto_declare<std::vector<double>>("gravity_scales", std::vector<double>(6, 1.0));
    auto_declare<std::vector<double>>("torque_biases", std::vector<double>(6, 0.0));
    auto_declare<std::vector<double>>("friction_coulomb_nm", std::vector<double>(joints.size(), 0.0));
    auto_declare<std::vector<double>>("friction_viscous_nm_s_rad", std::vector<double>(joints.size(), 0.0));
    auto_declare<std::vector<bool>>("friction_enabled", std::vector<bool>(joints.size(), false));
    auto_declare<std::vector<double>>("expected_gravity_params", {});
    auto_declare<std::vector<double>>("expected_friction_params", {});
    auto_declare<std::vector<double>>(
      "effort_limits", std::vector<double>(kMitEffortLimits.begin(), kMitEffortLimits.end() - 1));
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Parameter declaration failed: %s", error.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn GravityCompensationController::on_configure(
  const rclcpp_lifecycle::State &)
{
  joints_ = get_node()->get_parameter("joints").as_string_array();
  model_urdf_path_ = get_node()->get_parameter("model_urdf_path").as_string();
  gains_.scales = get_node()->get_parameter("gravity_scales").as_double_array();
  gains_.biases = get_node()->get_parameter("torque_biases").as_double_array();
  gains_.coulomb = get_node()->get_parameter("friction_coulomb_nm").as_double_array();
  gains_.viscous = get_node()->get_parameter("friction_viscous_nm_s_rad").as_double_array();
  gains_.enabled = get_node()->get_parameter("friction_enabled").as_bool_array();
  effort_limits_ = get_node()->get_parameter("effort_limits").as_double_array();

  if (!gains_.valid(joints_.size()) || !constrain_arm_effort_limits(joints_, effort_limits_)) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Invalid arm joints, gravity/friction arrays or effort limits");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (model_urdf_path_.empty()) {
    model_urdf_path_ =
      ament_index_cpp::get_package_share_directory("rebotarm_gazebo") + "/urdf/rebotarm.urdf";
  }
  try {
    gravity_.initialize(model_urdf_path_, joints_);
    positions_.resize(joints_.size());
    gravity_effort_.resize(joints_.size());
    snapshot_ = gains_;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Gravity model initialization failed: %s", error.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  parameter_callback_handle_ = get_node()->add_on_set_parameters_callback(
    std::bind(&GravityCompensationController::on_parameters_set, this, std::placeholders::_1));

  RCLCPP_INFO(
    get_node()->get_logger(), "Using gravity model: %s (dynamic gravity and friction)",
    model_urdf_path_.c_str());
  return controller_interface::CallbackReturn::SUCCESS;
}

rcl_interfaces::msg::SetParametersResult GravityCompensationController::on_parameters_set(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  auto reject = [&](const std::string & reason) {
      result.successful = false;
      result.reason = reason;
      return result;
    };
  // The node serializes parameter callbacks. Keep allocation and validation
  // out of the mutex on the control loop; swap only a complete valid set.
  auto next = gains_;
  bool guard_gravity = false, guard_friction = false, unrelated = false;
  bool scales = false, biases = false, coulomb = false, viscous = false, enabled = false;
  for (const auto & parameter : parameters) {
    const auto & name = parameter.get_name();
    if (name == "joints" || name == "model_urdf_path" || name == "effort_limits") {
      return reject(name + " cannot change after configuration");
    }
    if (name == "friction_enabled") {
      if (enabled || parameter.get_type() != rclcpp::ParameterType::PARAMETER_BOOL_ARRAY) {
        return reject("friction_enabled requires one bool array");
      }
      enabled = true;
      next.enabled = parameter.as_bool_array();
      continue;
    }
    if (name != "gravity_scales" && name != "torque_biases" && name != "friction_coulomb_nm" &&
      name != "friction_viscous_nm_s_rad" && name != "expected_gravity_params" &&
      name != "expected_friction_params")
    {
      unrelated = true;
      continue;
    }
    if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
      return reject(name + " requires a double array");
    }
    const auto & values = parameter.as_double_array();
    if (name == "expected_gravity_params") {
      if (guard_gravity || !gains_.matches_gravity(values)) {return reject("stale gravity snapshot");}
      guard_gravity = true;
    } else if (name == "expected_friction_params") {
      if (guard_friction || !gains_.matches_friction(values)) {return reject("stale friction snapshot");}
      guard_friction = true;
    } else if (name == "gravity_scales" && !scales) {
      scales = true;
      next.scales = values;
    } else if (name == "torque_biases" && !biases) {
      biases = true;
      next.biases = values;
    } else if (name == "friction_coulomb_nm" && !coulomb) {
      coulomb = true;
      next.coulomb = values;
    } else if (name == "friction_viscous_nm_s_rad" && !viscous) {
      viscous = true;
      next.viscous = values;
    } else {
      return reject("duplicate parameter: " + name);
    }
  }
  // Preserve legacy single-array gravity updates. Identification tools always
  // send both gravity arrays and a guard, or all three friction arrays and a guard.
  if (guard_gravity && !(scales && biases)) {
    return reject("guarded gravity update requires scales and biases");
  }
  if ((guard_friction || coulomb || viscous || enabled) &&
    !(guard_friction && coulomb && viscous && enabled))
  {
    return reject("friction requires an atomic update with all arrays and expected_friction_params");
  }
  if (unrelated) {
    if (scales || biases || coulomb || viscous || enabled) {
      return reject("submit compensation parameters separately");
    }
    result.successful = true;
    return result;
  }
  if (!next.valid(joints_.size())) {
    return reject("invalid compensation length, non-finite value or negative scale/friction");
  }
  {
    std::lock_guard<std::mutex> lock(gains_mutex_);
    std::swap(gains_, next);
  }
  result.successful = true;
  return result;
}

controller_interface::InterfaceConfiguration
GravityCompensationController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration configuration;
  configuration.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : joints_) {
    configuration.names.push_back(joint + "/" + hardware_interface::HW_IF_EFFORT);
  }
  return configuration;
}

controller_interface::InterfaceConfiguration
GravityCompensationController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration configuration;
  configuration.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : joints_) {
    configuration.names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
  }
  for (const auto & joint : joints_) {
    configuration.names.push_back(joint + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  return configuration;
}

controller_interface::CallbackReturn GravityCompensationController::on_activate(
  const rclcpp_lifecycle::State &)
{
  if (state_interfaces_.size() != joints_.size() * 2 || command_interfaces_.size() != joints_.size()) {
    return controller_interface::CallbackReturn::ERROR;
  }
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    command_interfaces_[i].set_value(0.0);
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn GravityCompensationController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  for (auto & command_interface : command_interfaces_) {
    if (command_interface.get_interface_name() == hardware_interface::HW_IF_EFFORT) {
      command_interface.set_value(0.0);
    }
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type GravityCompensationController::update(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    positions_[i] = state_interfaces_[i].get_value();
    if (!std::isfinite(positions_[i])) {
      return controller_interface::return_type::ERROR;
    }
  }

  try {
    gravity_.compute_into(positions_, gravity_effort_);
  } catch (const std::exception & error) {
    RCLCPP_ERROR_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 1000,
      "Gravity computation failed: %s", error.what());
    return controller_interface::return_type::ERROR;
  }

  {
    std::lock_guard<std::mutex> lock(gains_mutex_);
    snapshot_ = gains_;
  }
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const auto effort = compensation_effort(
      snapshot_, i, gravity_effort_[i], state_interfaces_[joints_.size() + i].get_value(),
      effort_limits_[i]);
    if (!effort) {return controller_interface::return_type::ERROR;}
    gravity_effort_[i] = *effort;
  }
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    command_interfaces_[i].set_value(gravity_effort_[i]);
  }
  return controller_interface::return_type::OK;
}

}  // namespace microros_stm32h723_bridge

PLUGINLIB_EXPORT_CLASS(
  microros_stm32h723_bridge::GravityCompensationController,
  controller_interface::ControllerInterface)
