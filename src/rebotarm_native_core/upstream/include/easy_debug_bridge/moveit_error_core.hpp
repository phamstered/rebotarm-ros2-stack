#pragma once
#include <string>

namespace easy_debug_bridge {
// ROS 2 Humble moveit_msgs/MoveItErrorCodes; do not apply to action status,
// FollowJointTrajectory result codes, or firmware errors (different domains).
inline const char *moveit_error_name(int code) {
  switch (code) {
    case 1: return "SUCCESS";
    case 99999: return "FAILURE";
    case -1: return "PLANNING_FAILED";
    case -2: return "INVALID_MOTION_PLAN";
    case -3: return "MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE";
    case -4: return "CONTROL_FAILED";
    case -5: return "UNABLE_TO_AQUIRE_SENSOR_DATA";
    case -6: return "TIMED_OUT";
    case -7: return "PREEMPTED";
    case -10: return "START_STATE_IN_COLLISION";
    case -11: return "START_STATE_VIOLATES_PATH_CONSTRAINTS";
    case -26: return "START_STATE_INVALID";
    case -12: return "GOAL_IN_COLLISION";
    case -13: return "GOAL_VIOLATES_PATH_CONSTRAINTS";
    case -14: return "GOAL_CONSTRAINTS_VIOLATED";
    case -27: return "GOAL_STATE_INVALID";
    case -28: return "UNRECOGNIZED_GOAL_TYPE";
    case -15: return "INVALID_GROUP_NAME";
    case -16: return "INVALID_GOAL_CONSTRAINTS";
    case -17: return "INVALID_ROBOT_STATE";
    case -18: return "INVALID_LINK_NAME";
    case -19: return "INVALID_OBJECT_NAME";
    case -21: return "FRAME_TRANSFORM_FAILURE";
    case -22: return "COLLISION_CHECKING_UNAVAILABLE";
    case -23: return "ROBOT_STATE_STALE";
    case -24: return "SENSOR_INFO_STALE";
    case -25: return "COMMUNICATION_FAILURE";
    case -29: return "CRASH";
    case -30: return "ABORT";
    case -31: return "NO_IK_SOLUTION";
    default: return "UNKNOWN";
  }
}
inline std::string moveit_error_label(int code) {
  return std::to_string(code) + " (" + moveit_error_name(code) + ")";
}
}  // namespace easy_debug_bridge
