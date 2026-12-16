"""Standalone RViz2 visualization launcher for pure 7-DOF OpenArmX arm URDFs.

Examples:
  ros2 launch openarmx_arm_description display_arm.launch.py arm:=left_arm
  ros2 launch openarmx_arm_description display_arm.launch.py arm:=right_arm
"""
import os
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ARM_XACRO_MAP = {
    "left_arm": ("urdf", "standalone", "left_arm.urdf.xacro"),
    "right_arm": ("urdf", "standalone", "right_arm.urdf.xacro"),
}


def _launch_setup(context: LaunchContext):
    arm = LaunchConfiguration("arm").perform(context).strip()
    if arm not in ARM_XACRO_MAP:
        raise ValueError(f"Unsupported arm '{arm}'. Choose from: {', '.join(ARM_XACRO_MAP)}")

    share_dir = get_package_share_directory("openarmx_arm_description")
    xacro_path = os.path.join(share_dir, *ARM_XACRO_MAP[arm])
    robot_description = xacro.process_file(
        xacro_path, mappings={"ros2_control": "false"}
    ).toprettyxml(indent="  ")
    rviz_config = os.path.join(share_dir, "rviz", "arm_display.rviz")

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
            "arm",
            default_value="left_arm",
            description="Standalone arm URDF target: left_arm or right_arm",
        ),
        DeclareLaunchArgument("launch_rviz", default_value="true"),
        OpaqueFunction(function=_launch_setup),
    ])
