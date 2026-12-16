"""Standalone RViz2 visualization launcher for OpenArmX J8 gripper URDFs.

Examples:
  ros2 launch openarmx_gripper_description display_gripper.launch.py gripper:=left_gripper
  ros2 launch openarmx_gripper_description display_gripper.launch.py gripper:=right_gripper
"""
import os
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


GRIPPER_XACRO_MAP = {
    "left_gripper": ("urdf", "standalone", "left_gripper.urdf.xacro"),
    "right_gripper": ("urdf", "standalone", "right_gripper.urdf.xacro"),
}


def _launch_setup(context: LaunchContext):
    gripper = LaunchConfiguration("gripper").perform(context).strip()
    if gripper not in GRIPPER_XACRO_MAP:
        raise ValueError(
            f"Unsupported gripper '{gripper}'. Choose from: {', '.join(GRIPPER_XACRO_MAP)}"
        )

    share_dir = get_package_share_directory("openarmx_gripper_description")
    xacro_path = os.path.join(share_dir, *GRIPPER_XACRO_MAP[gripper])
    robot_description = xacro.process_file(
        xacro_path, mappings={"ros2_control": "false"}
    ).toprettyxml(indent="  ")
    rviz_config = os.path.join(share_dir, "rviz", "gripper_display.rviz")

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
            "gripper",
            default_value="left_gripper",
            description="Standalone gripper URDF target: left_gripper or right_gripper",
        ),
        DeclareLaunchArgument("launch_rviz", default_value="true"),
        OpaqueFunction(function=_launch_setup),
    ])
