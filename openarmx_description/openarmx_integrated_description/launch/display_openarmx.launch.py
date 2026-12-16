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

import os
import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def robot_state_publisher_spawner(context: LaunchContext, arm_type, ee_type, bimanual, hand):
    arm_type_str = context.perform_substitution(arm_type)
    ee_type_str = context.perform_substitution(ee_type)
    bimanual_str = context.perform_substitution(bimanual)
    hand_str = context.perform_substitution(hand)

    xacro_path = os.path.join(
        get_package_share_directory("openarmx_integrated_description"),
        "urdf", "robot", f"{arm_type_str}.urdf.xacro"
    )

    robot_description = xacro.process_file(
        xacro_path,
        mappings={
            "arm_type": arm_type_str,
            "ee_type": ee_type_str,
            "bimanual": bimanual_str,
            "hand": hand_str,
        }
    ).toprettyxml(indent="  ")

    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="openarmx_integrated_description",
            executable="static_joint_state_publisher.py",
            name="static_joint_state_publisher",
            output="screen",
            parameters=[{
                "bimanual": bimanual_str,
                "hand": hand_str,
            }],
        ),
    ]


def rviz_spawner(context: LaunchContext, bimanual):
    bimanual_str = context.perform_substitution(bimanual)

    rviz_config_file = "bimanual.rviz" if bimanual_str.lower() == "true" else "module_display.rviz"
    rviz_config_path = os.path.join(
        get_package_share_directory("openarmx_integrated_description"),
        "rviz", rviz_config_file
    )

    return [
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["--display-config", rviz_config_path],
            output="screen"
        ),
    ]


def generate_launch_description():
    arm_type_arg = DeclareLaunchArgument(
        "arm_type",
        description="Arm selector to visualize (e.g., openarmx)"
    )

    ee_type_arg = DeclareLaunchArgument(
        "ee_type",
        default_value="openarmx_hand",
        description="Type of end-effector to attach (e.g., openarmx_hand or none)"
    )

    bimanual_arg = DeclareLaunchArgument(
        "bimanual",
        default_value="true",
        description="Whether to use the same dual-arm configuration as the bringup (set false for a single arm)"
    )

    hand_arg = DeclareLaunchArgument(
        "hand",
        default_value="true",
        description="Whether to include the J8 gripper links and joints",
    )

    arm_type = LaunchConfiguration("arm_type")
    ee_type = LaunchConfiguration("ee_type")
    bimanual = LaunchConfiguration("bimanual")
    hand = LaunchConfiguration("hand")

    robot_state_publisher_loader = OpaqueFunction(
        function=robot_state_publisher_spawner,
        args=[arm_type, ee_type, bimanual, hand]
    )

    rviz_loader = OpaqueFunction(
        function=rviz_spawner,
        args=[bimanual]
    )

    return LaunchDescription([
        arm_type_arg,
        ee_type_arg,
        bimanual_arg,
        hand_arg,
        robot_state_publisher_loader,
        # Keep this display launch usable on deployments that do not install
        # joint_state_publisher_gui (the package is optional in this workspace).
        # RViz can still render the complete fixed hand subtree from TF.  The
        # real bringup publishes joint_states from ros2_control when motion is
        # required, so a missing optional slider must not abort RViz startup.
        rviz_loader,
    ])
