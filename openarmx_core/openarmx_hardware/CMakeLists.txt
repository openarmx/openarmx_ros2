# Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
#
# Copyright (c) 2026 Tianjin Oribot Intelligent Robot Co., Ltd.
# https://www.openarmx.com
#
# This work is licensed under the Creative Commons Attribution-NonCommercial-ShareAlike
# 4.0 International License (CC BY-NC-SA 4.0).
#
# To view a copy of this license, visit:
# http://creativecommons.org/licenses/by-nc-sa/4.0/
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND.


cmake_minimum_required(VERSION 3.22)
project(openarmx_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(openarmx_interfaces REQUIRED)
find_package(openarmx_control_core REQUIRED)
find_package(controller_manager_msgs REQUIRED)

# Find openarmx_can library
find_package(openarmx_can REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/can_bus_scheduler.cpp
  src/arm_hardware.cpp
  src/gripper_hardware.cpp
  src/motor_fault_hold.cpp
  src/torque_guard_runtime.cpp
  src/torque_guard_test_system.cpp
)

add_executable(openarmx_motor_parameter_service src/motor_parameter_service.cpp)
target_link_libraries(openarmx_motor_parameter_service openarmx_can::openarmx_can)
ament_target_dependencies(openarmx_motor_parameter_service rclcpp openarmx_interfaces)
install(TARGETS openarmx_motor_parameter_service DESTINATION lib/${PROJECT_NAME})

target_include_directories(
  ${PROJECT_NAME}
  PRIVATE
  include
)

target_link_libraries(${PROJECT_NAME}
  openarmx_can::openarmx_can
  openarmx_control_core::openarmx_control_core
)

ament_target_dependencies(${PROJECT_NAME}
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  std_msgs
  openarmx_interfaces
  openarmx_control_core
  controller_manager_msgs
)

pluginlib_export_plugin_description_file(hardware_interface openarmx_hardware.xml)

install(
  TARGETS ${PROJECT_NAME}
  DESTINATION lib
  )

install(DIRECTORY include/
DESTINATION include
)

install(FILES README.md README_CN.md REFERENCE.md REFERENCE_CN.md docs/WRITE_TRACE_FORMAT.md docs/CAN_FEEDBACK_EPOCH.md docs/CAN_TRANSMIT_AUDIT.md
DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(
  include
)

ament_export_libraries(
  ${PROJECT_NAME}
)
ament_export_dependencies(
  hardware_interface
  openarmx_can
  openarmx_control_core
  pluginlib
  rclcpp
  std_msgs
  openarmx_interfaces
  controller_manager_msgs
)

ament_package()
