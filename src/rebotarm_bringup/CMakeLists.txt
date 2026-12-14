cmake_minimum_required(VERSION 3.16)
project(rebotarm_bringup)
find_package(ament_cmake REQUIRED)

install(DIRECTORY launch systemd DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(headless_startup test/test_edge.py
    ENV "ROS_DOMAIN_ID=193" "ROS_LOCALHOST_ONLY=1" "PYTHONDONTWRITEBYTECODE=1"
    TIMEOUT 90)
  set_tests_properties(headless_startup PROPERTIES RUN_SERIAL TRUE)
endif()
ament_package()
