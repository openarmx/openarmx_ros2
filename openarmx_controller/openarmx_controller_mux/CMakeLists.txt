cmake_minimum_required(VERSION 3.16)
project(openarmx_controller_mux)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(openarmx_interfaces REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(openarmx_controller_mux_lib STATIC
  src/controller_mux_node.cpp
)
target_compile_features(openarmx_controller_mux_lib PUBLIC cxx_std_17)
target_include_directories(openarmx_controller_mux_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(openarmx_controller_mux_lib PUBLIC
  rclcpp
  rclcpp_action
  controller_manager_msgs
  control_msgs
  geometry_msgs
  std_msgs
  trajectory_msgs
  openarmx_interfaces
  tf2_ros
)

add_executable(controller_mux_node
  src/main.cpp
)
target_link_libraries(controller_mux_node openarmx_controller_mux_lib)

install(DIRECTORY include/
  DESTINATION include
)
install(TARGETS controller_mux_node
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES README.md README_CN.md REFERENCE.md REFERENCE_CN.md
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_package()
