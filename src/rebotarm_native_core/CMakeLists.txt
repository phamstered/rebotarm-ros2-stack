cmake_minimum_required(VERSION 3.16)
project(rebotarm_native_core)
find_package(ament_cmake REQUIRED)
set(dependencies rclcpp rclcpp_action rcl_interfaces sensor_msgs geometry_msgs trajectory_msgs std_msgs std_srvs shape_msgs control_msgs controller_manager_msgs moveit_msgs microros_stm32h723_bridge tf2 tf2_ros)
foreach(dep IN LISTS dependencies)
  find_package(${dep} REQUIRED)
endforeach()
find_package(Threads REQUIRED)
find_package(Boost REQUIRED COMPONENTS system thread)
find_package(ZLIB REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters segmentation search sample_consensus)
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d)
add_library(${PROJECT_NAME} SHARED
  upstream/src/controller_registry.cpp upstream/src/trajectory_drive_registry.cpp
  upstream/src/position_motion.cpp upstream/src/motor_control.cpp
  upstream/src/object_detection.cpp upstream/src/rgb_target.cpp upstream/src/visual_pick.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_compile_definitions(${PROJECT_NAME} PRIVATE
  EASY_DEBUG_HAS_CONTROLLER_MANAGER=1 EASY_DEBUG_HAS_PCL=1 EASY_DEBUG_HAS_OPENCV=1)
target_include_directories(${PROJECT_NAME} PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/upstream/include>"
  "$<INSTALL_INTERFACE:include>")
target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(${PROJECT_NAME} PUBLIC ${dependencies})
target_link_libraries(${PROJECT_NAME} PRIVATE Threads::Threads ZLIB::ZLIB Boost::system Boost::thread
  ${PCL_LIBRARIES} ${OpenCV_LIBS})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME} LIBRARY DESTINATION lib)
install(DIRECTORY upstream/include/ DESTINATION include)
install(DIRECTORY upstream/config DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${dependencies})
if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  enable_testing()
  add_test(NAME pinned_sources COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/sync.py --verify)
  foreach(suite object_detection object_detection_core rgb_target visual_pick)
    add_executable(test_${suite} upstream/test/test_${suite}.cpp)
    target_compile_options(test_${suite} PRIVATE -UNDEBUG)
    target_link_libraries(test_${suite} ${PROJECT_NAME} Threads::Threads)
    add_test(NAME native_${suite} COMMAND test_${suite}
      ${CMAKE_CURRENT_SOURCE_DIR}/upstream/config/object_detection.json)
  endforeach()
endif()
ament_package()
