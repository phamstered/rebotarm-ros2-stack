// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include "microros_stm32h723_bridge/identification_state.hpp"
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
  EXPECT_FALSE(node->get_parameter("gravity_enabled").as_bool());
  EXPECT_EQ(node->get_parameter("gravity_model_id").as_string().find("b601-z-xy-j2-j6-v1/"), 0u);
  const Values beta{-.91, -.004, .57, -.149, .142, -.024, .079, 0., .0025, -.0007};
  const Parameter gravity_guard("expected_gravity_params", Values(11, 0.));
  const Parameter parameters("gravity_beta", beta);
  const Parameter learned("gravity_enabled", true);
  EXPECT_FALSE(node->set_parameter(parameters).successful);
  EXPECT_FALSE(node->set_parameters_atomically({learned, gravity_guard}).successful);
  EXPECT_FALSE(node->set_parameters_atomically(
      {Parameter("gravity_beta", Values(9, 1.)), learned, gravity_guard}).successful);
  EXPECT_TRUE(node->set_parameters_atomically({parameters, learned, gravity_guard}).successful);
  EXPECT_FALSE(node->set_parameters_atomically({parameters, learned, gravity_guard}).successful);
  v[0] = -.1;
  ASSERT_EQ(tick(), return_type::OK);
  EXPECT_NEAR(effort[0], -.15, 1e-9);
  EXPECT_LE(std::abs(effort[2] - baseline[2]), .008001);
  for (int k = 0; k < 100; ++k) {ASSERT_EQ(tick(), return_type::OK);}
  namespace gi = microros_stm32h723_bridge::gravity_identification;
  gi::Parameters p{};
  std::copy(beta.begin(), beta.end(), p.begin());
  EXPECT_NEAR(effort[2], gi::predict(gi::regressor(q), p)[2], 1.e-10);
  namespace id = microros_stm32h723_bridge::identification;
  auto & task_context = id::compensation_state();
  EXPECT_EQ(task_context.model_id, node->get_parameter("gravity_model_id").as_string());
  EXPECT_TRUE(task_context.learned);
  EXPECT_EQ(task_context.beta, p);
  task_context.limit.store(10.);
  task_context.tested_mask.store(1u);
  task_context.task.store(id::Task::Friction);
  ASSERT_EQ(tick(), return_type::OK);
  EXPECT_NEAR(effort[0], 0., 1e-9);
  EXPECT_NEAR(effort[2], gi::predict(gi::regressor(q), p)[2], 1.e-10);
  task_context.tested_mask.store(2u);
  ASSERT_EQ(tick(), return_type::OK);
  EXPECT_NEAR(effort[0], -.15, 1.e-9);
  task_context.task.store(id::Task::Gravity);
  for (int k = 0; k < 100; ++k) {ASSERT_EQ(tick(), return_type::OK);}
  EXPECT_NEAR(effort[0], 0., 1e-9);
  EXPECT_NEAR(effort[2], baseline[2], 1e-9);
  auto old = beta;
  old.insert(old.begin(), 1.);
  const Parameter original("expected_gravity_params", old);
  const Parameter reset("gravity_enabled", false);
  EXPECT_FALSE(node->set_parameters_atomically({parameters, reset, original}).successful);
  task_context.task.store(id::Task::Idle);
  EXPECT_TRUE(node->set_parameters_atomically({parameters, reset, original}).successful);
  EXPECT_FALSE(task_context.learned);
  ASSERT_EQ(tick(), return_type::OK);
  EXPECT_NEAR(effort[0], -.15, 1.e-9);
  v[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(tick(), return_type::ERROR);
  EXPECT_EQ(controller.on_deactivate(node->get_current_state()), controller_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(effort, decltype(effort){});
  controller.release_interfaces();
  rclcpp::shutdown(context);
}
