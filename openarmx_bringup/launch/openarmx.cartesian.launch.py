"""Convenience launch for the Cartesian trajectory controller on CSP hardware."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("arm_selection", default_value="both"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('openarmx_bringup'), 'launch', 'openarmx.control_v2.launch.py'])),
            launch_arguments={
                'arm_selection': LaunchConfiguration('arm_selection'),
                'control_mode': 'csp',
                'execution': 'cartesian',
            }.items(),
        )
    ])
