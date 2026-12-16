cmake_minimum_required(VERSION 3.8)
project(openarmx_interfaces)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/FollowCartesianTrajectory.action"
  "msg/JointReference7.msg"
  "msg/MitFullCommand7.msg"
  "msg/JointTrajectoryPoint7.msg"
  "msg/MitJointCommand7.msg"
  "msg/MitJointReference7.msg"
  "msg/TorqueGuardStatus.msg"
  "srv/TorqueGuardControl.srv"
  "srv/Watchdog.srv"
  "srv/MotorFilterParameter.srv"
  "srv/MotorParameterDirectory.srv"
  "srv/RecoverMotor.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs trajectory_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_export_dependencies(builtin_interfaces)
install(FILES README.md README_CN.md REFERENCE.md REFERENCE_CN.md DESTINATION share/${PROJECT_NAME})
ament_package()
