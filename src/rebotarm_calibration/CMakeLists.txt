cmake_minimum_required(VERSION 3.16)
project(rebotarm_calibration)
find_package(ament_cmake REQUIRED)
# Use the same runner and independent HOLD owner as the CLI. Do not fork the algorithm.
set(handeye "${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/handeye")
install(PROGRAMS "${handeye}/posvel_owner.py" "${handeye}/run.py" DESTINATION lib/${PROJECT_NAME})
install(FILES "${handeye}/capture.py" "${handeye}/geometry.py" "${handeye}/external.py"
  DESTINATION lib/${PROJECT_NAME})
install(FILES "${handeye}/d435i.json" DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(external_runner "${handeye}/test_external.py" TIMEOUT 90)
  ament_add_pytest_test(external_capture "${handeye}/test_external_ros.py"
    ENV ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=218 TIMEOUT 45)
endif()
ament_package()
