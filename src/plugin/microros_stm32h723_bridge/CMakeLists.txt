cmake_minimum_required(VERSION 3.8)
project(microros_stm32h723_bridge)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Humble collects generated Python extension sources from the previous
# build. An orphaned Action then breaks imports even after a successful link.
set(legacy_id "${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/action/GravityIdentification.action")
if(EXISTS "${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_py/${PROJECT_NAME}/action/_gravity_identification.py"
    OR EXISTS "${legacy_id}" OR IS_SYMLINK "${legacy_id}")
  message(FATAL_ERROR "Legacy identification Action in overlay. Stop controllers, then run "
    "python3 src/plugin/${PROJECT_NAME}/scripts/prepare_identification_build.py --archive "
    "from the workspace root or use clean build and install bases.")
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(srdfdom REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
# Pinocchio 4 uses modern FindPython3, while Humble's rosidl_generator_py still
# consumes the legacy variable through python_cmake_module.
set(PYTHON_EXECUTABLE "${Python3_EXECUTABLE}" CACHE FILEPATH "Python interpreter" FORCE)
find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)
# Pinocchio 4 may leave PYTHON_SOABI with a leading dot. Humble's
# FindPythonExtra prepends another dot, producing an unimportable `..cpython`
# rosidl typesupport module. Recompute it from the selected system Python.
unset(PYTHON_SOABI)
unset(PYTHON_SOABI CACHE)
unset(PythonExtra_EXTENSION_SUFFIX CACHE)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(urdf REQUIRED)
find_package(OpenSSL REQUIRED COMPONENTS Crypto)
find_package(Threads REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/JointCommand.msg"
  "msg/JointCommandMasked.msg"
  "msg/HardwareStatus.msg"
  "msg/CompactJointState.msg"
  "msg/JointCommandV2.msg"
  "msg/MotorControlStatus.msg"
  "srv/MotorControl.srv"
  "srv/ReadMotorParameters.srv"
  "srv/PrepareTrajectoryDrive.srv"
  "srv/PrepareGravityRelease.srv"
  "msg/VlaJointChunk.msg"
  "action/Identification.action"
  "srv/IdentificationControl.srv"
  DEPENDENCIES std_msgs action_msgs builtin_interfaces
)

# Both pluginlib DSOs must see the same bounded command mailbox.
set(TRACE_LIBRARY ${PROJECT_NAME}_gravity_trace)
add_library(${TRACE_LIBRARY} SHARED src/gravity_trace.cpp src/gravity_regressor.cpp)
target_include_directories(${TRACE_LIBRARY} PRIVATE include)
target_link_libraries(${TRACE_LIBRARY} PRIVATE OpenSSL::Crypto Threads::Threads Eigen3::Eigen)

set(IDENTIFICATION_LIBRARY ${PROJECT_NAME}_identification)
add_library(${IDENTIFICATION_LIBRARY} SHARED
  src/friction_regression.cpp
  src/identification_task.cpp
  src/identification_manager.cpp
  src/identification_planner.cpp
  src/gravity_table.cpp
  src/gravity_compensation.cpp
)
target_include_directories(${IDENTIFICATION_LIBRARY} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${IDENTIFICATION_LIBRARY}
  ament_index_cpp controller_manager_msgs rclcpp rclcpp_action action_msgs
  control_msgs moveit_core moveit_msgs trajectory_msgs urdf srdfdom)
target_link_libraries(${IDENTIFICATION_LIBRARY}
  pinocchio::pinocchio nlohmann_json::nlohmann_json ${TRACE_LIBRARY})

set(HARDWARE_LIBRARY ${PROJECT_NAME}_hardware)
add_library(${HARDWARE_LIBRARY} SHARED
  src/micro_ros_system.cpp
  src/drive_activation.cpp
  src/gravity_release.cpp
  src/plugin_export.cpp
)
target_include_directories(${HARDWARE_LIBRARY} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${HARDWARE_LIBRARY}
  lifecycle_msgs
  rcl_interfaces
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
  std_msgs
  std_srvs
)
target_link_libraries(${HARDWARE_LIBRARY} yaml-cpp)
target_link_libraries(${HARDWARE_LIBRARY} ${TRACE_LIBRARY})
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(${IDENTIFICATION_LIBRARY} "${cpp_typesupport_target}")
target_link_libraries(${HARDWARE_LIBRARY} ${IDENTIFICATION_LIBRARY})
target_link_libraries(${HARDWARE_LIBRARY} "${cpp_typesupport_target}")

pluginlib_export_plugin_description_file(hardware_interface microros_stm32h723_bridge.xml)

set(GRAVITY_CONTROLLER_LIBRARY ${PROJECT_NAME}_gravity_controller)
add_library(${GRAVITY_CONTROLLER_LIBRARY} SHARED
  src/gravity_compensation_controller.cpp
  src/joint4_calibration_controller.cpp
  src/vla_position_controller.cpp
)
target_include_directories(${GRAVITY_CONTROLLER_LIBRARY} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${GRAVITY_CONTROLLER_LIBRARY}
  urdf
  action_msgs
  control_msgs
  trajectory_msgs
  rclcpp_action
  ament_index_cpp
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  std_msgs
  std_srvs
)
target_link_libraries(${GRAVITY_CONTROLLER_LIBRARY} pinocchio::pinocchio ${TRACE_LIBRARY} ${IDENTIFICATION_LIBRARY})
target_link_libraries(${GRAVITY_CONTROLLER_LIBRARY} "${cpp_typesupport_target}")
pluginlib_export_plugin_description_file(
  controller_interface gravity_compensation_controller.xml)

add_executable(compact_joint_state_bridge src/compact_joint_state_bridge.cpp)
target_include_directories(compact_joint_state_bridge PRIVATE include)
ament_target_dependencies(compact_joint_state_bridge rclcpp sensor_msgs)
target_link_libraries(compact_joint_state_bridge "${cpp_typesupport_target}")

# Preserve the Python process/entry point used by the desktop manager.
find_package(Python3 REQUIRED COMPONENTS Interpreter Development.Module)
find_package(pybind11 REQUIRED)
pybind11_add_module(_stm32_feedback NO_EXTRAS src/stm32_feedback.cpp)
ament_target_dependencies(_stm32_feedback PUBLIC rclcpp sensor_msgs std_msgs)
install(TARGETS _stm32_feedback LIBRARY DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})
install(FILES
  microros_stm32h723_bridge.xml
  gravity_compensation_controller.xml
  DESTINATION share/${PROJECT_NAME})
install(TARGETS ${TRACE_LIBRARY} ${IDENTIFICATION_LIBRARY} ${HARDWARE_LIBRARY} ${GRAVITY_CONTROLLER_LIBRARY}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS compact_joint_state_bridge
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/apply_identification.py
  scripts/teaching_gripper.py
  scripts/mock_stm32_node.py
  scripts/mock_motor_control_v2.py
  scripts/mock_vla_chunk_publisher.py
  scripts/single_motor_smoke_test.py
  scripts/activate_pos_vel.py
  scripts/trajectory_drive_guard.py
  scripts/trajectory_home.py
  scripts/trajectory_session.py
  scripts/trajectory_shutdown.py
  scripts/trajectory_switch.py
  scripts/verify_jtc_joint1_joint7.py
  scripts/stm32_state_republisher.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES scripts/trajectory_services.py scripts/feedback_clock.py scripts/teaching_core.py scripts/motor_control_sim.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  add_executable(test_control_hot_paths test/test_control_hot_paths.cpp)
  target_include_directories(test_control_hot_paths PRIVATE include)
  target_link_libraries(test_control_hot_paths ${HARDWARE_LIBRARY} ${GRAVITY_CONTROLLER_LIBRARY} "${cpp_typesupport_target}")
  target_compile_definitions(test_control_hot_paths PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../rebotarm_gazebo/urdf/rebotarm.urdf")
  target_compile_options(test_control_hot_paths PRIVATE -UNDEBUG)
  ament_target_dependencies(test_control_hot_paths hardware_interface rclcpp rclcpp_lifecycle sensor_msgs std_srvs)
  add_test(NAME control_hot_paths COMMAND test_control_hot_paths)
  add_executable(test_control_timing test/test_control_timing.cpp)
  target_include_directories(test_control_timing PRIVATE include)
  target_compile_options(test_control_timing PRIVATE -UNDEBUG)
  add_test(NAME control_timing COMMAND test_control_timing)
  add_executable(test_trajectory_drive test/test_trajectory_drive.cpp)
  target_include_directories(test_trajectory_drive PRIVATE include)
  target_compile_options(test_trajectory_drive PRIVATE -UNDEBUG)
  add_test(NAME trajectory_drive COMMAND test_trajectory_drive)
  add_executable(test_motor_mode_gate test/test_motor_mode_gate.cpp)
  target_include_directories(test_motor_mode_gate PRIVATE include)
  target_compile_options(test_motor_mode_gate PRIVATE -UNDEBUG)
  add_test(NAME motor_mode_gate COMMAND test_motor_mode_gate)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_compact_feedback test/test_compact_feedback.cpp)
  target_include_directories(test_compact_feedback PRIVATE include)
  target_link_libraries(test_compact_feedback "${cpp_typesupport_target}")
  ament_target_dependencies(test_compact_feedback sensor_msgs)
  ament_add_pytest_test(test_compact_feedback_ros test/test_compact_feedback_ros.py
    ENV ROS_DOMAIN_ID=216 ROS_LOCALHOST_ONLY=1 TIMEOUT 35)
  ament_add_pytest_test(test_teaching test/test_teaching.py)
  ament_add_pytest_test(test_config test/test_config.py)
  add_test(NAME jtc_endpoint_tolerance
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/smoke_jtc_endpoint_tolerance.py)
  set_tests_properties(jtc_endpoint_tolerance PROPERTIES TIMEOUT 120
    ENVIRONMENT "ROS_DOMAIN_ID=232;ROS_LOCALHOST_ONLY=1;FASTRTPS_DEFAULT_PROFILES_FILE=${CMAKE_CURRENT_SOURCE_DIR}/../../joint_state_relay/config/fastdds_udp.xml"
    RUN_SERIAL TRUE)
  ament_add_pytest_test(test_motor_parameters test/test_motor_parameters.py)
  ament_add_pytest_test(test_motor_control_sim test/test_motor_control_sim.py)
  ament_add_pytest_test(test_motor_control_v2_ros test/test_motor_control_v2_ros.py
    ENV ROS_DOMAIN_ID=219 ROS_LOCALHOST_ONLY=1 TIMEOUT 40)
  ament_add_pytest_test(test_feedback_clock test/test_feedback_clock.py)
  ament_add_pytest_test(test_feedback_clock_ros test/test_feedback_clock_ros.py
    ENV ROS_DOMAIN_ID=218 ROS_LOCALHOST_ONLY=1 TIMEOUT 40)
  ament_add_pytest_test(test_gripper_trajectory test/test_gripper_trajectory.py)
  ament_add_pytest_test(test_teleop_checks test/test_teleop_checks.py)
  ament_add_pytest_test(test_activate_pos_vel test/test_activate_pos_vel.py)
  ament_add_pytest_test(test_trajectory_drive_guard test/test_trajectory_drive_guard.py)
  ament_add_pytest_test(test_trajectory_home test/test_trajectory_home.py)
  ament_add_pytest_test(test_trajectory_services test/test_trajectory_services.py)
  ament_add_pytest_test(test_trajectory_session test/test_trajectory_session.py)
  ament_add_pytest_test(test_trajectory_shutdown test/test_trajectory_shutdown.py)
  ament_add_pytest_test(test_trajectory_switch test/test_trajectory_switch.py)
  ament_add_pytest_test(test_jtc_bench_finish test/test_jtc_bench_finish.py)
  add_test(NAME jtc_bench_installed_cli
    COMMAND ros2 run ${PROJECT_NAME} verify_jtc_joint1_joint7.py --help)
  set_tests_properties(jtc_bench_installed_cli PROPERTIES TIMEOUT 10
    PASS_REGULAR_EXPRESSION "--inject-command-loss")
  add_test(NAME trajectory_drive_guard_installed_cli
    COMMAND ros2 run ${PROJECT_NAME} trajectory_drive_guard.py --help)
  set_tests_properties(trajectory_drive_guard_installed_cli PROPERTIES
    TIMEOUT 10 PASS_REGULAR_EXPRESSION "--drive")
  ament_add_gtest(test_stop_lifecycle test/test_stop_lifecycle.cpp)
  target_include_directories(test_stop_lifecycle PRIVATE include)
  target_link_libraries(test_stop_lifecycle ${HARDWARE_LIBRARY} "${cpp_typesupport_target}" yaml-cpp)
  target_compile_definitions(test_stop_lifecycle PRIVATE
    MIT_GAINS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config/")
  ament_target_dependencies(test_stop_lifecycle hardware_interface rclcpp rclcpp_lifecycle sensor_msgs std_srvs)
  ament_add_gtest(test_drive_activation test/test_drive_activation.cpp
    ENV ROS_DOMAIN_ID=217 ROS_LOCALHOST_ONLY=1 TIMEOUT 30)
  target_include_directories(test_drive_activation PRIVATE include)
  target_link_libraries(test_drive_activation ${HARDWARE_LIBRARY} "${cpp_typesupport_target}")
  ament_target_dependencies(test_drive_activation hardware_interface rclcpp rclcpp_lifecycle sensor_msgs std_srvs)
  ament_add_pytest_test(test_identification_upgrade test/test_identification_upgrade.py)
  ament_add_pytest_test(test_apply_identification test/test_apply_identification.py)
  ament_add_gtest(test_friction_sweep test/test_friction_sweep.cpp)
  target_include_directories(test_friction_sweep PRIVATE include)
  ament_add_gtest(test_identification_compensation test/test_identification_compensation.cpp)
  target_include_directories(test_identification_compensation PRIVATE include)
  ament_add_gtest(test_identification_controller test/test_identification_controller.cpp
    ENV ROS_DOMAIN_ID=201 ROS_LOCALHOST_ONLY=1 TIMEOUT 30)
  target_include_directories(test_identification_controller PRIVATE include)
  target_link_libraries(test_identification_controller ${GRAVITY_CONTROLLER_LIBRARY} ${TRACE_LIBRARY})
  target_compile_definitions(test_identification_controller PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../rebotarm_gazebo/urdf/rebotarm.urdf")
  ament_target_dependencies(test_identification_controller controller_interface hardware_interface rclcpp rclcpp_lifecycle)
  ament_add_gtest(test_managed_gravity test/test_managed_gravity.cpp)
  target_include_directories(test_managed_gravity PRIVATE include)
  target_link_libraries(test_managed_gravity "${cpp_typesupport_target}")
  ament_add_gtest(test_gravity_trace test/test_gravity_trace.cpp)
  target_include_directories(test_gravity_trace PRIVATE include)
  target_link_libraries(test_gravity_trace ${TRACE_LIBRARY})
  ament_add_pytest_test(test_gravity_geometry test/test_gravity_geometry.py)
  ament_add_gtest(test_identification_planner test/test_identification_planner.cpp)
  target_include_directories(test_identification_planner PRIVATE include)
  target_compile_definitions(test_identification_planner PRIVATE
    B601_MODEL="${CMAKE_CURRENT_SOURCE_DIR}/../../rebotarm_gazebo/urdf/rebotarm.urdf"
    B601_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../../rebotarm_moveit_config/config")
  target_link_libraries(test_identification_planner ${IDENTIFICATION_LIBRARY})
  ament_target_dependencies(test_identification_planner moveit_msgs)
  ament_add_gtest(test_gravity_regressor test/test_gravity_regressor.cpp)
  target_include_directories(test_gravity_regressor PRIVATE include)
  target_compile_definitions(test_gravity_regressor PRIVATE
    B601_MODEL="${CMAKE_CURRENT_SOURCE_DIR}/../../rebotarm_gazebo/urdf/rebotarm.urdf")
  target_link_libraries(test_gravity_regressor ${TRACE_LIBRARY} ${GRAVITY_CONTROLLER_LIBRARY})
  ament_add_gtest(test_gravity_table test/test_gravity_table.cpp src/gravity_table.cpp)
  target_include_directories(test_gravity_table PRIVATE include)
  target_compile_definitions(test_gravity_table PRIVATE
    GAZEBO_SHARE="${CMAKE_CURRENT_SOURCE_DIR}/../../rebotarm_gazebo")
  ament_target_dependencies(test_gravity_table urdf)
  target_link_libraries(test_gravity_table ${TRACE_LIBRARY})
  add_test(NAME managed_gravity_table
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/smoke_gravity_table.py)
  add_test(NAME managed_gravity_pos_vel_table
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/smoke_gravity_table.py --preset gravity_pos_vel)
  add_test(NAME managed_gravity_capture_table
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/smoke_gravity_table.py)
  add_test(NAME managed_gravity_pos_vel_capture_table
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/smoke_gravity_table.py --preset gravity_pos_vel)
  add_test(NAME managed_gravity_trace
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/smoke_gravity_trace.py)
  add_test(NAME managed_gravity_measured_window
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/smoke_gravity_window.py)
  add_test(NAME managed_gravity_measured_j123_window
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/smoke_gravity_window.py)
  add_test(NAME managed_gravity_pos_vel_window
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/smoke_gravity_window.py --preset gravity_pos_vel)
  add_test(NAME managed_gravity_lifecycle
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/smoke_gravity_controller.py)
  add_test(NAME managed_gravity_home_lifecycle
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/smoke_gravity_controller.py --home-start)
  add_test(NAME managed_gravity_reset_lifecycle
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/smoke_gravity_controller.py --reset)
  add_test(NAME managed_gravity_return_lifecycle
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/smoke_gravity_controller.py --return-after-timeout)
  add_test(NAME managed_gravity_pos_vel_return
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/smoke_gravity_controller.py
      --preset gravity_pos_vel --return-after-timeout)
  add_test(NAME managed_gravity_pos_vel_reset
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/smoke_gravity_controller.py
      --preset gravity_pos_vel --reset)
  add_test(NAME managed_friction_lifecycle
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/smoke_gravity_controller.py --preset friction)
  set_tests_properties(managed_gravity_lifecycle managed_gravity_home_lifecycle managed_friction_lifecycle
    managed_gravity_reset_lifecycle managed_gravity_return_lifecycle managed_gravity_trace
    managed_gravity_pos_vel_return managed_gravity_pos_vel_reset
    managed_gravity_measured_window managed_gravity_measured_j123_window managed_gravity_pos_vel_window
    managed_gravity_table managed_gravity_pos_vel_table
    managed_gravity_capture_table managed_gravity_pos_vel_capture_table
    PROPERTIES TIMEOUT 100 RUN_SERIAL TRUE
    ENVIRONMENT "ROS_DOMAIN_ID=203;ROS_LOCALHOST_ONLY=1;FASTRTPS_DEFAULT_PROFILES_FILE=${CMAKE_CURRENT_SOURCE_DIR}/../../joint_state_relay/config/fastdds_udp.xml")
  set_property(TEST managed_gravity_measured_j123_window
    APPEND PROPERTY ENVIRONMENT "TEST_MEASURED_J123=1")
  set_property(TEST managed_gravity_table managed_gravity_pos_vel_table
    APPEND PROPERTY ENVIRONMENT "TEST_GRAVITY_PHASE=3")
  set_property(TEST managed_gravity_capture_table managed_gravity_pos_vel_capture_table
    APPEND PROPERTY ENVIRONMENT "TEST_GRAVITY_PHASE=5")
  ament_add_gtest(test_gravity_identification_fit test/test_gravity_identification_fit.cpp)
  target_include_directories(test_gravity_identification_fit PRIVATE include)
endif()

ament_export_include_directories(include)
ament_export_dependencies(rosidl_default_runtime)
ament_export_libraries(${HARDWARE_LIBRARY} ${GRAVITY_CONTROLLER_LIBRARY})
ament_package()
