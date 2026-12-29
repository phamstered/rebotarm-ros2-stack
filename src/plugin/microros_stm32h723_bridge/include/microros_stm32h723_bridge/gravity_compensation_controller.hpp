#ifndef MICROROS_STM32H723_BRIDGE__GRAVITY_COMPENSATION_CONTROLLER_HPP_
#define MICROROS_STM32H723_BRIDGE__GRAVITY_COMPENSATION_CONTROLLER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "microros_stm32h723_bridge/gravity_compensation.hpp"
#include "microros_stm32h723_bridge/identification_compensation.hpp"
#include "rclcpp/node_interfaces/node_parameters_interface.hpp"

namespace microros_stm32h723_bridge
{

class GravityCompensationController : public controller_interface::ControllerInterface
{
public:
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

private:
  rcl_interfaces::msg::SetParametersResult on_parameters_set(
    const std::vector<rclcpp::Parameter> & parameters);

  GravityCompensation gravity_;
  std::vector<std::string> joints_;
  std::mutex gains_mutex_;
  CompensationGains gains_;
  std::vector<double> effort_limits_;
  // Sized at configuration. Only update() writes these buffers.
  CompensationGains snapshot_;
  std::vector<double> positions_, gravity_effort_;
  gravity_identification::ArmValues correction_{};
  bool compatible_basis_{};
  std::string model_urdf_path_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
};

}  // namespace microros_stm32h723_bridge

#endif  // MICROROS_STM32H723_BRIDGE__GRAVITY_COMPENSATION_CONTROLLER_HPP_
