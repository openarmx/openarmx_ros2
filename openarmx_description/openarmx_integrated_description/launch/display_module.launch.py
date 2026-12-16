"""Unified RViz2 visualization launcher for modular OpenArmX URDF units across packages.

Examples:
  ros2 launch openarmx_integrated_description display_module.launch.py module:=left_arm
  ros2 launch openarmx_integrated_description display_module.launch.py module:=right_arm
  ros2 launch openarmx_integrated_description display_module.launch.py module:=left_gripper
  ros2 launch openarmx_integrated_description display_module.launch.py module:=right_gripper
  ros2 launch openarmx_integrated_description display_module.launch.py module:=bimanual
  ros2 launch openarmx_integrated_description display_module.launch.py module:=bimanual left_ee_type:=none right_ee_type:=openarmx_hand
"""
import os
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


MODULE_XACRO_MAP = {
    "left_arm": ("openarmx_arm_description", "urdf", "standalone", "left_arm.urdf.xacro"),
    "right_arm": ("openarmx_arm_description", "urdf", "standalone", "right_arm.urdf.xacro"),
    "left_gripper": ("openarmx_gripper_description", "urdf", "standalone", "left_gripper.urdf.xacro"),
    "right_gripper": ("openarmx_gripper_description", "urdf", "standalone", "right_gripper.urdf.xacro"),
    "bimanual": ("openarmx_integrated_description", "urdf", "assemblies", "bimanual.urdf.xacro"),
}


def _launch_setup(context: LaunchContext):
    module = LaunchConfiguration("module").perform(context).strip()
    if module not in MODULE_XACRO_MAP:
        raise ValueError(
            f"Unsupported module '{module}'. Choose from: {', '.join(MODULE_XACRO_MAP)}"
        )

    pkg_name, *rel_parts = MODULE_XACRO_MAP[module]
    xacro_path = os.path.join(get_package_share_directory(pkg_name), *rel_parts)

    mappings = {"ros2_control": "false"}
    if module == "bimanual":
        mappings.update({
            "enable_left_arm": LaunchConfiguration("enable_left_arm").perform(context),
            "enable_right_arm": LaunchConfiguration("enable_right_arm").perform(context),
            "left_ee_type": LaunchConfiguration("left_ee_type").perform(context),
            "right_ee_type": LaunchConfiguration("right_ee_type").perform(context),
        })

    robot_description = xacro.process_file(xacro_path, mappings=mappings).toprettyxml(indent="  ")
    rviz_config = os.path.join(
        get_package_share_directory("openarmx_integrated_description"), "rviz", "module_display.rviz"
    )

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            name="joint_state_publisher_gui",
            output="screen",
        ),
    ]
    if LaunchConfiguration("launch_rviz").perform(context).lower() == "true":
        nodes.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["--display-config", rviz_config],
                output="screen",
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "module",
            default_value="bimanual",
            description="Modular URDF target: left_arm, right_arm, left_gripper, right_gripper, or bimanual",
        ),
        DeclareLaunchArgument("enable_left_arm", default_value="true"),
        DeclareLaunchArgument("enable_right_arm", default_value="true"),
        DeclareLaunchArgument("left_ee_type", default_value="openarmx_hand"),
        DeclareLaunchArgument("right_ee_type", default_value="openarmx_hand"),
        DeclareLaunchArgument("launch_rviz", default_value="true"),
        OpaqueFunction(function=_launch_setup),
    ])
