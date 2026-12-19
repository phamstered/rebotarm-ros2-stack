cmake_minimum_required(VERSION 3.8)
project(rebotarm_gazebo)

find_package(ament_cmake REQUIRED)
find_package(image_transport REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(rebotarm_wrist_preview SHARED src/wrist_preview.cpp)
target_compile_features(rebotarm_wrist_preview PRIVATE cxx_std_17)
target_compile_options(rebotarm_wrist_preview PRIVATE -O3)
ament_target_dependencies(rebotarm_wrist_preview image_transport pluginlib rclcpp sensor_msgs)
pluginlib_export_plugin_description_file(image_transport wrist_preview.xml)
install(TARGETS rebotarm_wrist_preview LIBRARY DESTINATION lib)

install(DIRECTORY urdf meshes config launch rviz models
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  rebotarm_gazebo/d435i_preview.py
  rebotarm_gazebo/follower_visualizer.py
  rebotarm_gazebo/gz_joint_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  enable_testing()
  add_executable(test_wrist_preview test/test_wrist_preview.cpp)
  target_include_directories(test_wrist_preview PRIVATE src)
  ament_target_dependencies(test_wrist_preview sensor_msgs)
  add_test(NAME wrist_preview COMMAND test_wrist_preview)
  add_executable(test_wrist_transport test/test_wrist_transport.cpp)
  target_include_directories(test_wrist_transport PRIVATE src)
  ament_target_dependencies(test_wrist_transport image_transport rclcpp sensor_msgs)
  add_test(NAME wrist_transport COMMAND test_wrist_transport)
  set_tests_properties(wrist_transport PROPERTIES
    ENVIRONMENT "REBOTARM_GEMINI_PREVIEW=1;ROS_DOMAIN_ID=146;ROS_LOCALHOST_ONLY=1"
    TIMEOUT 20)
  add_test(
    NAME left_wrist_camera_launch
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_left_wrist_camera_launch.py
  )
  add_test(
    NAME d435i_preview
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_d435i_preview.py
  )
  add_test(
    NAME external_d435i_launch
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_external_d435i_launch.py
  )
  add_test(
    NAME gemini_handeye
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/test_gemini_handeye.py
  )
endif()

ament_package()
