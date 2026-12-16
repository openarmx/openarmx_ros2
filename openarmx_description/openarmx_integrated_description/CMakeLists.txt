cmake_minimum_required(VERSION 3.8)
project(openarmx_integrated_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch meshes rviz urdf
        DESTINATION share/${PROJECT_NAME})
install(FILES README.md README_CN.md REFERENCE.md REFERENCE_CN.md
        DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/static_joint_state_publisher.py
        DESTINATION lib/${PROJECT_NAME})

ament_package()
