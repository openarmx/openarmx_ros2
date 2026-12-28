"""
Standalone Atomic Launch: Right Arm ONLY (Joints 1..7, zero gripper/left arm).
Uses the unified per-arm OpenArmXForwardCommandController + Pinocchio RNEA
(automatically computed against bare-flange 7-DOF URDF inertia) and safety stack.
"""
import importlib.util
import os
import xml.etree.ElementTree as ET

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


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ("true", "1", "yes", "on")


def _launch_setup(context):
    val = lambda k: LaunchConfiguration(k).perform(context)
    common = _load_common()
    guard = common.load_torque_guard_module()

    control_mode = val("control_mode").strip().lower()
    execution = val("execution").strip().lower()
    robot_controller = val("robot_controller").strip()
    forward_controller_name = val("forward_controller_name").strip()
    explicit_jtc_override = False
    if robot_controller == "forward_velocity_controller":
        execution = "forward"
        forward_controller_name = "forward_velocity_controller"
    elif robot_controller == "forward_position_controller":
        execution = "forward"
        forward_controller_name = "forward_position_controller"
    elif robot_controller == "joint_trajectory_controller":
        explicit_jtc_override = True

    if execution == "cartesian" and guard.is_enabled(val):
        raise ValueError(
            "cartesian execution currently requires torque_guard_enable:=false; "
            "use trajectory execution for guarded CSP"
        )

    ns = val("namespace").strip("/")
    robot_description = common.expand_description_xacro(
        "urdf/standalone/right_arm.urdf.xacro",
        mappings={
            "ros2_control": "true",
            "node_namespace": ns,
            "can_interface": val("can_interface"),
            "can_fd": val("can_fd"),
            "control_mode": control_mode,
            "csp_speed_limit": val("csp_speed_limit"),
            "speed_mode_limit": val("speed_mode_limit"),
            "speed_velocity_law": val("speed_velocity_law"),
            "speed_kout": val("speed_kout"),
            "speed_acceleration": val("speed_acceleration"),
            "use_fake_hardware": val("use_fake_hardware"),
            "fake_sensor_commands": val("fake_sensor_commands"),
        },
        package="openarmx_arm_description",
    )
    robot_description = common.apply_active_calibration(robot_description)

    config = common.load_merged_module_yamls(
        ["right_arm_controllers.yaml"], update_rate=int(val("update_rate"))
    )
    root = ET.fromstring(robot_description)
    share = get_package_share_directory("openarmx_bringup")
    side_modes = {"right": control_mode}
    guard_enabled = guard.configure(
        root, val, share, ("right",), control_mode, config, side_modes=side_modes
    )

    xml, config, names, adapters, guard_startup = common.configure_arm_controllers_and_adapters(
        root=root,
        config=config,
        sides=("right",),
        side_modes=side_modes,
        side_has_gripper={"right": False},
        execution=execution,
        gripper_control="topic",
        enable_forward_effort=_as_bool(val("enable_forward_effort")),
        feedforward_scale=val("feedforward_scale"),
        guard_enabled=guard_enabled,
        guard_scope=val("torque_guard_scope"),
        update_rate=int(val("update_rate")),
        namespace=ns,
        speed_kout=val("speed_kout"),
        trajectory_retime_enable=_as_bool(val("trajectory_retime_enable")),
        forward_controller_name=forward_controller_name,
        explicit_jtc_override=explicit_jtc_override,
        cartesian_solver=val("cartesian_solver"),
        cartesian_response_mode=val("cartesian_response_mode"),
        cartesian_nonconverged_policy=val("cartesian_nonconverged_policy"),
        cartesian_validation_mode=val("cartesian_validation_mode"),
    )

    use_fake = _as_bool(val("use_fake_hardware"))
    desc_share = get_package_share_directory("openarmx_arm_description")
    rviz_cfg = os.path.join(desc_share, "rviz", "arm_display.rviz")
    return common.build_staged_control_stack(
        xml=xml,
        config=config,
        controller_names=names,
        adapters=adapters,
        guard_startup=guard_startup,
        guard_enabled=guard_enabled,
        namespace=ns,
        configuration_summary=f"right_arm mode={control_mode}, execution={execution}",
        launch_rviz=_as_bool(val("launch_rviz")),
        rviz_config_path=rviz_cfg,
        staged_hardware_activation=(not use_fake or guard_enabled),
    )


def generate_launch_description():
    common = _load_common()
    guard = common.load_torque_guard_module()
    return LaunchDescription(
        [
            DeclareLaunchArgument("can_interface", default_value="can0"),
            DeclareLaunchArgument("can_fd", default_value="false"),
            DeclareLaunchArgument("control_mode", default_value="mit", choices=["mit", "csp", "speed"]),
            DeclareLaunchArgument("execution", default_value="unified", choices=["unified", "forward", "trajectory", "cartesian", "cartesian_rt"]),
            DeclareLaunchArgument("cartesian_solver", default_value="qp", choices=["dls", "qp", "fd"]),
            DeclareLaunchArgument("cartesian_response_mode", default_value="precision", choices=["precision", "fast"]),
            DeclareLaunchArgument("cartesian_nonconverged_policy", default_value="best_effort", choices=["best_effort", "hold_last", "strict"]),
            DeclareLaunchArgument("cartesian_validation_mode", default_value="", choices=["", "strict", "best_effort"]),
            DeclareLaunchArgument("forward_controller_name", default_value="forward_position_controller"),
            DeclareLaunchArgument(
                "robot_controller",
                default_value="",
                choices=[
                    "",
                    "joint_trajectory_controller",
                    "forward_position_controller",
                    "forward_velocity_controller",
                ],
            ),
            DeclareLaunchArgument("enable_forward_effort", default_value="true"),
            DeclareLaunchArgument("feedforward_scale", default_value="0.8"),
            DeclareLaunchArgument("trajectory_retime_enable", default_value="false"),
            DeclareLaunchArgument("csp_speed_limit", default_value="1.0"),
            DeclareLaunchArgument("speed_mode_limit", default_value="0.5"),
            DeclareLaunchArgument("speed_velocity_law", default_value="2"),
            DeclareLaunchArgument("speed_kout", default_value=""),
            DeclareLaunchArgument("speed_acceleration", default_value="10.0"),
            DeclareLaunchArgument("use_fake_hardware", default_value="false"),
            DeclareLaunchArgument("fake_sensor_commands", default_value="false"),
            DeclareLaunchArgument("update_rate", default_value="250"),
            DeclareLaunchArgument("namespace", default_value=""),
            DeclareLaunchArgument("launch_rviz", default_value="false"),
        ]
        + guard.declarations()
        + [OpaqueFunction(function=_launch_setup)]
    )
