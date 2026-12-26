// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <array>
#include <limits>

#include "microros_stm32h723_bridge/gravity_compensation_controller.hpp"

TEST(IdentificationController, CommitsGuardedUpdatesAndUsesMeasuredVelocity)
{
  using controller_interface::return_type;
  using hardware_interface::CommandInterface;
  using hardware_interface::StateInterface;
  using rclcpp::Parameter;
  using Values = std::vector<double>;

  rclcpp::init(0, nullptr);
  const auto context = rclcpp::contexts::get_global_default_context();
  std::array<double, 6> q{}, v{}, effort{};
  std::vector<CommandInterface> commands;
  std::vector<StateInterface> states;
  std::vector<hardware_interface::LoanedCommandInterface> command_handles;
  std::vector<hardware_interface::LoanedStateInterface> state_handles;
  microros_stm32h723_bridge::GravityCompensationController controller;
  ASSERT_EQ(controller.init("test_identification_controller"), return_type::OK);
  auto node = controller.get_node();
  ASSERT_TRUE(node->set_parameter(Parameter("model_urdf_path", TEST_URDF)).successful);
  ASSERT_EQ(controller.configure().label(), "inactive");
  const auto names = node->get_parameter("joints").as_string_array();
  ASSERT_EQ(names.size(), 6u);
  for (std::size_t i = 0; i < names.size(); ++i) {
    commands.emplace_back(names[i], "effort", &effort[i]);
    states.emplace_back(names[i], "position", &q[i]);
  }
  for (std::size_t i = 0; i < names.size(); ++i) {
    states.emplace_back(names[i], "velocity", &v[i]);
  }
  for (auto & cmd : commands) {command_handles.emplace_back(cmd);}
  for (auto & state : states) {state_handles.emplace_back(state);}
  const auto required = controller.state_interface_configuration().names;
  ASSERT_EQ(required.size(), states.size());
  for (std::size_t i = 0; i < states.size(); ++i) {
    ASSERT_EQ(required[i], states[i].get_name());
  }
  controller.assign_interfaces(std::move(command_handles), std::move(state_handles));
  ASSERT_EQ(controller.on_activate(node->get_current_state()), controller_interface::CallbackReturn::SUCCESS);
  auto tick = [&] {return controller.update(node->now(), rclcpp::Duration(0, 4000000));};
  v[0] = .1;
  ASSERT_EQ(tick(), return_type::OK);
  const auto baseline = effort;
  EXPECT_EQ(node->get_parameter("friction_enabled").as_bool_array(), std::vector<bool>(6, false));
  EXPECT_EQ(node->get_parameter("friction_coulomb_nm").as_double_array(), Values(6, 0.));
  EXPECT_EQ(node->get_parameter("friction_viscous_nm_s_rad").as_double_array(), Values(6, 0.));
  EXPECT_EQ(node->get_parameter("expected_gravity_params").get_type(),
    rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY);
  EXPECT_NEAR(effort[0], 0., 1e-9);  // Joint 1 rotates around gravity.
  std::vector<bool> enabled(6, false);
  enabled[0] = true;
  const Parameter enable("friction_enabled", enabled);
  const Parameter coulomb("friction_coulomb_nm", Values(6, .1));
  const Parameter viscous("friction_viscous_nm_s_rad", Values(6, .5));
  const Parameter guard("expected_friction_params", Values(18, 0.));
  EXPECT_FALSE(node->set_parameter(enable).successful);
  EXPECT_FALSE(node->set_parameters_atomically({
      enable, coulomb, Parameter("friction_viscous_nm_s_rad", Values(6, -.5)), guard}).successful);
  ASSERT_EQ(tick(), return_type::OK);
  EXPECT_EQ(effort, baseline);
  EXPECT_TRUE(node->set_parameters_atomically({enable, coulomb, viscous, guard}).successful);
  EXPECT_FALSE(node->set_parameters_atomically({enable, coulomb, viscous, guard}).successful);
  ASSERT_EQ(tick(), return_type::OK);
  EXPECT_NEAR(effort[0], .15, 1e-9);
  EXPECT_EQ(effort[1], baseline[1]);
  EXPECT_TRUE(node->set_parameter(Parameter("gravity_scales", Values(6, .9))).successful);
  ASSERT_EQ(tick(), return_type::OK);
  EXPECT_NEAR(effort[0], .15, 1e-9);
  EXPECT_NEAR(effort[2], .9 * baseline[2], 1e-9);
  EXPECT_TRUE(node->set_parameter(Parameter("gravity_scales", Values(6, 1.))).successful);
  v[0] = -.1;
  ASSERT_EQ(tick(), return_type::OK);
  EXPECT_NEAR(effort[0], -.15, 1e-9);
  auto expected = Values(6, 1.);
  expected.resize(12, 0.);
  const Parameter gravity_guard("expected_gravity_params", expected);
  const Parameter scales("gravity_scales", Values(6, .9));
  const Parameter biases("torque_biases", Values(6, .1));
  EXPECT_TRUE(node->set_parameters_atomically({scales, biases, gravity_guard}).successful);
  EXPECT_FALSE(node->set_parameters_atomically({scales, biases, gravity_guard}).successful);
  ASSERT_EQ(tick(), return_type::OK);
  EXPECT_NEAR(effort[0], -.05, 1e-9);
  v[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(tick(), return_type::ERROR);
  EXPECT_EQ(controller.on_deactivate(node->get_current_state()), controller_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(effort, decltype(effort){});
  controller.release_interfaces();
  rclcpp::shutdown(context);
}
