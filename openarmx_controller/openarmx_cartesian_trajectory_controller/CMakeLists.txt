cmake_minimum_required(VERSION 3.16)
project(openarmx_cartesian_trajectory_controller)


set(THIS_PACKAGE_INCLUDE_DEPENDS
  controller_interface
  generate_parameter_library
  geometry_msgs
  hardware_interface
  joint_trajectory_controller
  kinematics_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  sensor_msgs
  std_msgs
  trajectory_msgs
  urdf
)

find_package(ament_cmake REQUIRED)
find_package(backward_ros REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()
find_package(Eigen3 REQUIRED NO_MODULE)

generate_parameter_library(openarmx_cartesian_trajectory_controller_parameters
  config/openarmx_cartesian_trajectory_controller_parameters.yaml
)

add_library(openarmx_cartesian_trajectory_controller SHARED
  src/cartesian_trajectory_controller.cpp
  src/cartesian_trajectory.cpp
)
target_include_directories(openarmx_cartesian_trajectory_controller PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/openarmx_cartesian_trajectory_controller>
)
target_link_libraries(openarmx_cartesian_trajectory_controller PUBLIC
  openarmx_cartesian_trajectory_controller_parameters
  Eigen3::Eigen
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  joint_trajectory_controller::joint_trajectory_controller
  kinematics_interface::kinematics_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  realtime_tools::realtime_tools
  urdf::urdf
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${trajectory_msgs_TARGETS}
)

pluginlib_export_plugin_description_file(controller_interface openarmx_cartesian_trajectory_controller.xml)

install(
  DIRECTORY include/
  DESTINATION include/openarmx_cartesian_trajectory_controller
)

install(TARGETS openarmx_cartesian_trajectory_controller openarmx_cartesian_trajectory_controller_parameters
  EXPORT export_openarmx_cartesian_trajectory_controller
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)
install(FILES README.md README_CN.md REFERENCE.md REFERENCE_CN.md
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(export_openarmx_cartesian_trajectory_controller HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
