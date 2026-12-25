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

namespace
{
bool finite_values(const std::vector<double> & values)
{
  return std::all_of(values.begin(), values.end(), [](double v) {return std::isfinite(v);});
}
}  // namespace

controller_interface::CallbackReturn GravityCompensationController::on_init()
{
  try {
    auto_declare<std::vector<std::string>>(
      "joints", {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"});
    auto_declare<std::string>("model_urdf_path", "");
    auto_declare<std::vector<double>>("gravity_scales", std::vector<double>(6, 1.0));
    auto_declare<std::vector<double>>("torque_biases", std::vector<double>(6, 0.0));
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
  gravity_scales_ = get_node()->get_parameter("gravity_scales").as_double_array();
  torque_biases_ = get_node()->get_parameter("torque_biases").as_double_array();
  effort_limits_ = get_node()->get_parameter("effort_limits").as_double_array();

  if (joints_.empty() || gravity_scales_.size() != joints_.size() ||
    torque_biases_.size() != joints_.size() ||
    effort_limits_.size() != joints_.size())
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "joints, gravity_scales, torque_biases and effort_limits must have the same non-zero length");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!finite_values(gravity_scales_) || !finite_values(torque_biases_) ||
    !constrain_arm_effort_limits(joints_, effort_limits_))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Invalid arm joint, gravity tuning or effort limit");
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
    scales_ = gravity_scales_;
    biases_ = torque_biases_;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Gravity model initialization failed: %s", error.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  parameter_callback_handle_ = get_node()->add_on_set_parameters_callback(
    std::bind(&GravityCompensationController::on_parameters_set, this, std::placeholders::_1));

  RCLCPP_INFO(
    get_node()->get_logger(), "Using gravity model: %s (dynamic gravity_scales/torque_biases)",
    model_urdf_path_.c_str());
  return controller_interface::CallbackReturn::SUCCESS;
}

rcl_interfaces::msg::SetParametersResult GravityCompensationController::on_parameters_set(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  const std::vector<double> * next_scales = nullptr;
  const std::vector<double> * next_biases = nullptr;
  for (const auto & parameter : parameters) {
    if (parameter.get_name() == "gravity_scales") {
      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY ||
        parameter.as_double_array().size() != joints_.size() || !finite_values(parameter.as_double_array()))
      {
        result.successful = false;
        result.reason = "gravity_scales must be a finite double array matching joints";
        return result;
      }
      next_scales = &parameter.as_double_array();
    } else if (parameter.get_name() == "torque_biases") {
      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY ||
        parameter.as_double_array().size() != joints_.size() || !finite_values(parameter.as_double_array()))
      {
        result.successful = false;
        result.reason = "torque_biases must be a finite double array matching joints";
        return result;
      }
      next_biases = &parameter.as_double_array();
    }
  }
  if (next_scales || next_biases) {
    {
      std::lock_guard<std::mutex> lock(gains_mutex_);
      if (next_scales) {
        std::copy(next_scales->begin(), next_scales->end(), gravity_scales_.begin());
      }
      if (next_biases) {
        std::copy(next_biases->begin(), next_biases->end(), torque_biases_.begin());
      }
    }
    RCLCPP_INFO(get_node()->get_logger(), "Hot-reloaded gravity_scales / torque_biases");
  }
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
  return configuration;
}

controller_interface::CallbackReturn GravityCompensationController::on_activate(
  const rclcpp_lifecycle::State &)
{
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
    std::copy(gravity_scales_.begin(), gravity_scales_.end(), scales_.begin());
    std::copy(torque_biases_.begin(), torque_biases_.end(), biases_.begin());
  }
  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const double demand = gravity_effort_[i] * scales_[i] + biases_[i];
    if (!std::isfinite(demand)) {return controller_interface::return_type::ERROR;}
    gravity_effort_[i] = std::clamp(demand, -effort_limits_[i], effort_limits_[i]);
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
