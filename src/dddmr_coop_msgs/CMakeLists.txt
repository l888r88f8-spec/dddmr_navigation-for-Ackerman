cmake_minimum_required(VERSION 3.8)
project(dddmr_coop_msgs)
find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RobotHealthStatus.msg"
  "msg/CoopRoleCommand.msg"
  "msg/MppiSafetyScale.msg"
  "msg/SemanticTarget.msg"
  "msg/SemanticTargetArray.msg"
  "msg/MissionTask.msg"
  "msg/RobotSummary.msg"
  "msg/MissionState.msg"
  "msg/MotionState.msg"
  "msg/ProcessTargetState.msg"
  "msg/ProcessStatus.msg"
  "srv/SetMission.srv"
  "srv/MissionControl.srv"
  "srv/ProcessControl.srv"
  "srv/GetProcessLogs.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
