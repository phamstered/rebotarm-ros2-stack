cmake_minimum_required(VERSION 3.16)
project(rebotarm_perception)

find_package(ament_cmake REQUIRED)
find_package(nlohmann_json REQUIRED)
set(dependencies ament_index_cpp builtin_interfaces geometry_msgs rclcpp rclcpp_components
  rebotarm_interfaces rebotarm_native_core sensor_msgs std_msgs tf2 tf2_ros)
foreach(dep IN LISTS dependencies)
  find_package(${dep} REQUIRED)
endforeach()

add_library(perception_component SHARED src/capture.cpp src/perception_node.cpp)
target_compile_features(perception_component PUBLIC cxx_std_17)
target_compile_options(perception_component PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(perception_component ${dependencies})
target_link_libraries(perception_component nlohmann_json::nlohmann_json)
rclcpp_components_register_node(perception_component
  PLUGIN "rebotarm_perception::PerceptionNode"
  EXECUTABLE perception_node
  EXECUTOR MultiThreadedExecutor)
install(TARGETS perception_component LIBRARY DESTINATION lib)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  install(FILES test/synthetic_table.py DESTINATION share/${PROJECT_NAME}/test)
  ament_add_gtest(test_capture test/test_capture.cpp)
  target_include_directories(test_capture PRIVATE src)
  target_link_libraries(test_capture perception_component)
  ament_add_pytest_test(test_headless test/test_headless.py TIMEOUT 75)
endif()
ament_package()
