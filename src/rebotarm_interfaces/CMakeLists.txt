cmake_minimum_required(VERSION 3.16)
project(rebotarm_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ObjectBox.msg" "msg/ObjectArray.msg" "msg/TrackedTarget.msg"
  "msg/TaskState.msg" "srv/SelectTarget.srv" "srv/ManageTask.srv"
  "action/RunTask.action"
  DEPENDENCIES action_msgs builtin_interfaces geometry_msgs std_msgs)
ament_export_dependencies(rosidl_default_runtime)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_include_directories(include/${PROJECT_NAME})
ament_package()
