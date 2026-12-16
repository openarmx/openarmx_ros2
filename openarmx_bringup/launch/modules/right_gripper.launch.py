"""Standalone Atomic Launch: Right Gripper ONLY (Joint 8, zero arm coupling)."""
import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _load_common():
    path = os.path.join(
        get_package_share_directory("openarmx_bringup"),
        "launch", "_internal", "modular_launch_common.py",
    )
    spec = importlib.util.spec_from_file_location("openarmx_modular_launch_common", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _launch_setup(context):
    val = lambda k: LaunchConfiguration(k).perform(context)
    common = _load_common()

    ctrl_name = (
        "right_gripper_forward_position_controller"
        if val("gripper_controller_mode") == "topic"
        else "right_gripper_controller"
    )

    resolved_mode = common.resolve_gripper_control_mode(val("control_mode"))
    robot_description = common.expand_description_xacro(
        "urdf/standalone/right_gripper.urdf.xacro",
        mappings={
            "ros2_control": "true",
            "transport": val("transport"),
            "can_interface": val("can_interface"),
            "motor_id": val("motor_id"),
            "can_fd": val("can_fd"),
            "bus_divider": val("bus_divider"),
            "control_mode": resolved_mode,
            "csp_speed_limit": val("csp_speed_limit"),
            "use_fake_hardware": val("use_fake_hardware"),
            "fake_sensor_commands": val("fake_sensor_commands"),
            "node_namespace": val("namespace").strip("/"),
        },
        package="openarmx_gripper_description",
    )

    rviz_cfg = os.path.join(
        get_package_share_directory("openarmx_gripper_description"),
        "rviz", "gripper_display.rviz",
    )
    return common.build_modular_control_nodes(
        robot_description=robot_description,
        module_yaml_names=["right_gripper_controllers.yaml"],
        controllers_to_spawn=[ctrl_name],
        update_rate=int(val("update_rate")),
        namespace=val("namespace"),
        launch_rviz=(val("launch_rviz").lower() == "true"),
        rviz_config_path=rviz_cfg,
    )


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "transport", default_value="standalone_can", choices=["standalone_can", "shared_can"]
        ),
        DeclareLaunchArgument("can_interface", default_value="can0"),
        DeclareLaunchArgument("motor_id", default_value="8"),
        DeclareLaunchArgument("can_fd", default_value="false"),
        DeclareLaunchArgument("bus_divider", default_value="5"),
        DeclareLaunchArgument(
            "control_mode",
            default_value="mit",
            choices=["mit", "csp"],
            description="J8 gripper drive mode (default 'mit'; explicit optional 'csp').",
        ),
        DeclareLaunchArgument(
            "csp_speed_limit",
            default_value="1.0",
            description="Optional J8 CSP speed limit (rad/s, clamped to OB00 vMax).",
        ),
        DeclareLaunchArgument(
            "gripper_controller_mode", default_value="topic", choices=["topic", "action"]
        ),
        DeclareLaunchArgument("use_fake_hardware", default_value="false"),
        DeclareLaunchArgument("fake_sensor_commands", default_value="false"),
        DeclareLaunchArgument("update_rate", default_value="250"),
        DeclareLaunchArgument("namespace", default_value=""),
        DeclareLaunchArgument("launch_rviz", default_value="false"),
        OpaqueFunction(function=_launch_setup),
    ])
