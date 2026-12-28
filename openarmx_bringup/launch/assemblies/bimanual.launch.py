"""
Single-Process Composable Assembly Launch: OpenArmX Bimanual Modular Stack.

Shares the unified per-arm controller & safety assembly engine with
openarmx.control_v2.launch.py so every enabled 7-DOF arm automatically receives
OpenArmXForwardCommandController (with dynamic-URDF Pinocchio RNEA gravity/dynamics
feedforward, safety limits, JointReference7), mit_trajectory_adapter, torque_guard,
CartesianTrajectoryController, legacy_gripper_relay, and staged activation.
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

    enable_left = _as_bool(val("enable_left_arm"))
    enable_right = _as_bool(val("enable_right_arm"))
    if not enable_left and not enable_right:
        raise ValueError("At least one of enable_left_arm or enable_right_arm must be true")

    sides = tuple(s for s, en in (("left", enable_left), ("right", enable_right)) if en)
    left_ee = val("left_ee_type").strip()
    right_ee = val("right_ee_type").strip()
    left_mode = val("left_control_mode").strip().lower()
    right_mode = val("right_control_mode").strip().lower()
    side_modes = {"left": left_mode, "right": right_mode}
    side_has_gripper = {
        "left": enable_left and left_ee == "openarmx_hand",
        "right": enable_right and right_ee == "openarmx_hand",
    }

    # Orthogonal gripper control mode: default ALWAYS 'mit'; arm mode NEVER alters J8.
    base_gripper_mode = common.resolve_gripper_control_mode(val("gripper_control_mode"))
    left_gripper_mode = common.resolve_gripper_control_mode(
        base_gripper_mode, val("left_gripper_control_mode")
    )
    right_gripper_mode = common.resolve_gripper_control_mode(
        base_gripper_mode, val("right_gripper_control_mode")
    )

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

    lower_body_slot = (val("lower_body_slot") or "none").strip().lower()
    if lower_body_slot not in ("none", "humanoid_stub"):
        raise ValueError("lower_body_slot must be 'none' or 'humanoid_stub'")
    xacro_rel = (
        "urdf/assemblies/humanoid_stub.urdf.xacro"
        if lower_body_slot == "humanoid_stub"
        else "urdf/assemblies/bimanual.urdf.xacro"
    )
    ns = val("namespace").strip("/")

    robot_description = common.expand_description_xacro(
        xacro_rel,
        mappings={
            "ros2_control": "true",
            "node_namespace": ns,
            "enable_left_arm": "true" if enable_left else "false",
            "enable_right_arm": "true" if enable_right else "false",
            "left_ee_type": left_ee,
            "right_ee_type": right_ee,
            "left_can_interface": val("left_can_interface"),
            "right_can_interface": val("right_can_interface"),
            "left_control_mode": left_mode,
            "right_control_mode": right_mode,
            "gripper_control_mode": base_gripper_mode,
            "left_gripper_control_mode": left_gripper_mode,
            "right_gripper_control_mode": right_gripper_mode,
            "gripper_csp_speed_limit": val("gripper_csp_speed_limit"),
            "left_gripper_transport": val("left_gripper_transport"),
            "right_gripper_transport": val("right_gripper_transport"),
            "left_gripper_can_interface": val("left_gripper_can_interface"),
            "right_gripper_can_interface": val("right_gripper_can_interface"),
            "left_gripper_bus_divider": val("left_gripper_bus_divider"),
            "right_gripper_bus_divider": val("right_gripper_bus_divider"),
            "can_fd": val("can_fd"),
            "csp_speed_limit": val("csp_speed_limit"),
            "speed_mode_limit": val("speed_mode_limit"),
            "speed_velocity_law": val("speed_velocity_law"),
            "speed_kout": val("speed_kout"),
            "speed_acceleration": val("speed_acceleration"),
            "use_fake_hardware": val("use_fake_hardware"),
            "fake_sensor_commands": val("fake_sensor_commands"),
        },
    )
    robot_description = common.apply_active_calibration(robot_description)

    yamls: list[str] = []
    if enable_left:
        yamls.append("left_arm_controllers.yaml")
        if left_ee == "openarmx_hand":
            yamls.append("left_gripper_controllers.yaml")
    if enable_right:
        yamls.append("right_arm_controllers.yaml")
        if right_ee == "openarmx_hand":
            yamls.append("right_gripper_controllers.yaml")

    config = common.load_merged_module_yamls(yamls, update_rate=int(val("update_rate")))
    root = ET.fromstring(robot_description)
    share = get_package_share_directory("openarmx_bringup")
    primary_mode = side_modes[sides[0]]
    guard_enabled = guard.configure(
        root, val, share, sides, primary_mode, config, side_modes=side_modes
    )

    xml, config, names, adapters, guard_startup = common.configure_arm_controllers_and_adapters(
        root=root,
        config=config,
        sides=sides,
        side_modes=side_modes,
        side_has_gripper=side_has_gripper,
        execution=execution,
        gripper_control=val("gripper_controller_mode").strip(),
        enable_forward_effort=_as_bool(val("enable_forward_effort")),
        feedforward_scale=val("feedforward_scale"),
        side_feedforward_scales={
            "left": val("left_feedforward_scale"),
            "right": val("right_feedforward_scale"),
        },
        guard_enabled=guard_enabled,
        guard_scope=val("torque_guard_scope"),
        update_rate=int(val("update_rate")),
        namespace=ns,
        speed_kout=val("speed_kout"),
        trajectory_retime_enable=_as_bool(val("trajectory_retime_enable")),
        forward_controller_name=forward_controller_name,
        gripper_topic_controller_suffix="gripper_forward_position_controller",
        explicit_jtc_override=explicit_jtc_override,
        cartesian_solver=val("cartesian_solver"),
        cartesian_response_mode=val("cartesian_response_mode"),
        cartesian_nonconverged_policy=val("cartesian_nonconverged_policy"),
        cartesian_validation_mode=val("cartesian_validation_mode"),
    )

    use_fake = _as_bool(val("use_fake_hardware"))
    desc_share = get_package_share_directory("openarmx_integrated_description")
    rviz_cfg = os.path.join(desc_share, "rviz", "bimanual.rviz")
    summary = (
        f"bimanual sides={sides}, modes={side_modes}, execution={execution}, "
        f"left_gripper_mode={left_gripper_mode}, right_gripper_mode={right_gripper_mode}, "
        f"lower_body_slot={lower_body_slot}"
    )
    return common.build_staged_control_stack(
        xml=xml,
        config=config,
        controller_names=names,
        adapters=adapters,
        guard_startup=guard_startup,
        guard_enabled=guard_enabled,
        namespace=ns,
        configuration_summary=summary,
        launch_rviz=_as_bool(val("launch_rviz")),
        rviz_config_path=rviz_cfg,
        staged_hardware_activation=(not use_fake or guard_enabled),
    )


def generate_launch_description():
    common = _load_common()
    guard = common.load_torque_guard_module()
    return LaunchDescription(
        [
            DeclareLaunchArgument("enable_left_arm", default_value="true"),
            DeclareLaunchArgument("enable_right_arm", default_value="true"),
            DeclareLaunchArgument("left_ee_type", default_value="openarmx_hand", choices=["openarmx_hand", "none"]),
            DeclareLaunchArgument("right_ee_type", default_value="openarmx_hand", choices=["openarmx_hand", "none"]),
            DeclareLaunchArgument("left_can_interface", default_value="can1"),
            DeclareLaunchArgument("right_can_interface", default_value="can0"),
            DeclareLaunchArgument("left_control_mode", default_value="mit", choices=["mit", "csp", "speed"]),
            DeclareLaunchArgument("right_control_mode", default_value="mit", choices=["mit", "csp", "speed"]),
            DeclareLaunchArgument("gripper_control_mode", default_value="mit", choices=["mit", "csp"]),
            DeclareLaunchArgument("left_gripper_control_mode", default_value=""),
            DeclareLaunchArgument("right_gripper_control_mode", default_value=""),
            DeclareLaunchArgument("gripper_csp_speed_limit", default_value="1.0"),
            DeclareLaunchArgument("left_gripper_transport", default_value="shared_can", choices=["shared_can", "standalone_can"]),
            DeclareLaunchArgument("right_gripper_transport", default_value="shared_can", choices=["shared_can", "standalone_can"]),
            DeclareLaunchArgument("left_gripper_can_interface", default_value="can1"),
            DeclareLaunchArgument("right_gripper_can_interface", default_value="can0"),
            DeclareLaunchArgument("left_gripper_bus_divider", default_value="5"),
            DeclareLaunchArgument("right_gripper_bus_divider", default_value="5"),
            DeclareLaunchArgument("lower_body_slot", default_value="none", choices=["none", "humanoid_stub"]),
            DeclareLaunchArgument("can_fd", default_value="false"),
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
            DeclareLaunchArgument("gripper_controller_mode", default_value="topic", choices=["topic", "action"]),
            DeclareLaunchArgument("enable_forward_effort", default_value="true"),
            DeclareLaunchArgument("feedforward_scale", default_value="0.8"),
            DeclareLaunchArgument("left_feedforward_scale", default_value=""),
            DeclareLaunchArgument("right_feedforward_scale", default_value=""),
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
