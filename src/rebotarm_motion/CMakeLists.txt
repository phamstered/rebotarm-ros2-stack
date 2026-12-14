cmake_minimum_required(VERSION 3.16)
project(rebotarm_motion)
find_package(ament_cmake REQUIRED)
set(deps rclcpp ament_index_cpp rebotarm_interfaces rebotarm_native_core
         sensor_msgs std_msgs geometry_msgs tf2 tf2_ros)
foreach(dep IN LISTS deps)
  find_package(${dep} REQUIRED)
endforeach()
find_package(Boost REQUIRED)
add_library(${PROJECT_NAME} SHARED src/backend.cpp src/observations.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>" PRIVATE ${Boost_INCLUDE_DIRS})
ament_target_dependencies(${PROJECT_NAME} ${deps})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${deps})

if(BUILD_TESTING)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_executable(test_evidence test/test_evidence.cpp)
  target_compile_features(test_evidence PRIVATE cxx_std_17)
  target_include_directories(test_evidence PRIVATE include src ${Boost_INCLUDE_DIRS})
  add_test(NAME motion_evidence COMMAND test_evidence)
  add_executable(test_backend test/test_backend.cpp)
  target_link_libraries(test_backend ${PROJECT_NAME})
  add_test(NAME motion_mock_ros
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/mock_robot.py $<TARGET_FILE:test_backend>)
  set_tests_properties(motion_mock_ros PROPERTIES
    ENVIRONMENT "ROS_DOMAIN_ID=186;ROS_LOCALHOST_ONLY=1;PYTHONDONTWRITEBYTECODE=1"
    TIMEOUT 75 RUN_SERIAL TRUE)
endif()
ament_package()
