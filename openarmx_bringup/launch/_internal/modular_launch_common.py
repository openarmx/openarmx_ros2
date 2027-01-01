"""
Shared unified composer engine for ALL OpenArmX launches:
  - openarmx.control_v2.launch.py
  - launch/assemblies/bimanual.launch.py
  - launch/modules/{left,right}_arm.launch.py
  - launch/modules/{left,right}_gripper.launch.py

Every enabled 7-DOF arm module receives identical control capabilities
(OpenArmXForwardCommandController + Pinocchio RNEA dynamic URDF adaptation,
velocity/acceleration/effort/slew-rate limits, mit_trajectory_adapter,
torque_guard, CartesianTrajectoryController, legacy_gripper_relay, and
staged hardware activation).
"""
import codecs
from collections import deque
import copy
import importlib.util
import math
import os
import re
import tempfile
import xml.etree.ElementTree as ET
import yaml
import xacro

from ament_index_python.packages import get_package_share_directory
from launch.actions import EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit, OnProcessIO, OnShutdown
from launch.events import Shutdown
from launch.logging import get_logger
from launch_ros.actions import Node


class StartupDiagnostics:
    """Keep bounded child error output for the launch failure summary."""

    def __init__(self):
        self.errors = deque(maxlen=16)
        self.streams = {}

    def feed(self, source, channel, text):
        key = (source, channel)
        decoder, pending = self.streams.setdefault(
            key, (codecs.getincrementaldecoder("utf-8")(errors="replace"), "")
        )
        pending += decoder.decode(text)
        lines = pending.split("\n")
        for line in lines[:-1]:
            self._record(source, line)
        self.streams[key] = (decoder, lines[-1][-4096:])

    def _record(self, source, line):
        line = re.sub(r"\x1b\[[0-?]*[ -/]*[@-~]", "", line).strip()
        if not line:
            return
        if (
            re.search(r"\b(ERROR|FATAL)\b", line)
            or "what():" in line
            or "Traceback (most recent call last)" in line
            or re.match(r"[\w.]*?(?:Error|Exception):", line)
        ):
            entry = f"[{source}] {line[:2048]}"
            if entry not in self.errors:
                self.errors.append(entry)

    def summary(self, reason, configuration):
        for (source, _), (_, pending) in self.streams.items():
            self._record(source, pending)
        details = "\n".join("  " + error for error in self.errors)
        if not details:
            details = (
                "  子进程没有输出可提取的具体错误；请检查上方进程退出信息和本次 launch 日志。"
                "\n  No child ERROR/FATAL detail was captured; do not infer a motor fault."
            )
        return (
            "\n========== 启动/进程失败摘要 STARTUP FAILURE =========="
            + "\n阶段/原因: "
            + reason
            + "\n配置: "
            + configuration
            + "\n最近的具体错误（最多16条）:\n"
            + details
            + "\n该启动链已终止；尚未启动的后续控制器或 MoveIt 不会继续启动。"
            + "\n======================================================"
        )


def load_torque_guard_module():
    path = os.path.join(
        get_package_share_directory("openarmx_bringup"),
        "launch",
        "_internal",
        "torque_guard_config.py",
    )
    spec = importlib.util.spec_from_file_location("openarmx_torque_guard_config", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def load_calibration_fusion_module():
    local = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calibration_fusion.py")
    path = (
        local
        if os.path.isfile(local)
        else os.path.join(
            get_package_share_directory("openarmx_bringup"),
            "launch",
            "_internal",
            "calibration_fusion.py",
        )
    )
    spec = importlib.util.spec_from_file_location("openarmx_calibration_fusion", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def apply_active_calibration(
    xml_str: str,
    delta_path: str | None = None,
    description_package: str = "openarmx_integrated_description",
) -> str:
    """Apply non-null entries from calibration_delta.yaml before torque_guard & controllers."""
    fusion = load_calibration_fusion_module()
    merged_xml, summary = fusion.apply_calibration_to_urdf(
        xml_str,
        delta_path=delta_path,
        description_package=description_package,
    )
    joints = summary.get("applied_joints", [])
    cams = summary.get("applied_cameras", [])
    if joints or cams:
        print(
            f"[OpenArmX Calibration] Applied {len(joints)} joint delta(s) and {len(cams)} camera mount(s) "
            f"from {summary.get('path')}",
            flush=True,
        )
    return merged_xml


def deep_merge(dst: dict, src: dict) -> dict:
    for key, value in src.items():
        if isinstance(value, dict) and isinstance(dst.get(key), dict):
            deep_merge(dst[key], value)
        else:
            dst[key] = value
    return dst


def load_merged_module_yamls(module_yaml_names: list[str], update_rate: int = 250) -> dict:
    """Load and merge atomic controller YAMLs into a Python dict (not yet written)."""
    bringup_share = get_package_share_directory("openarmx_bringup")
    modules_dir = os.path.join(bringup_share, "config", "controllers", "modules")

    merged: dict = {}
    for filename in module_yaml_names:
        path = os.path.join(modules_dir, filename)
        with open(path, "r", encoding="utf-8") as fh:
            data = yaml.safe_load(fh) or {}
        deep_merge(merged, data)

    cm_params = merged.setdefault("controller_manager", {}).setdefault("ros__parameters", {})
    cm_params["update_rate"] = int(update_rate)
    return merged


def write_controller_param_yaml(config: dict, namespace: str = "", prefix: str = "openarmx_ctrl_") -> str:
    class _NoAliasDumper(yaml.SafeDumper):
        def ignore_aliases(self, _data):
            return True

    ns = namespace.strip("/")
    output_config = {f"/{ns}/{name}": item for name, item in config.items()} if ns else config
    with tempfile.NamedTemporaryFile(
        mode="w", encoding="utf-8", prefix=prefix, suffix=".yaml", delete=False
    ) as fh:
        yaml.dump(output_config, fh, Dumper=_NoAliasDumper, sort_keys=False)
        return fh.name


def load_and_merge_controller_yamls(
    module_yaml_names: list[str],
    update_rate: int = 250,
    namespace: str = "",
) -> tuple[str, dict]:
    """Merge selected atomic controller YAMLs into a temporary ROS 2 param file."""
    merged = load_merged_module_yamls(module_yaml_names, update_rate=update_rate)
    tmp_path = write_controller_param_yaml(merged, namespace=namespace, prefix="openarmx_modular_ctrl_")
    return tmp_path, merged


def resolve_description_package(package: str) -> str:
    """Map legacy monolithic 'openarmx_description' to 'openarmx_integrated_description'."""
    pkg = (package or "").strip()
    if not pkg or pkg == "openarmx_description":
        return "openarmx_integrated_description"
    return pkg


def expand_description_xacro(rel_xacro_path: str, mappings: dict[str, str], package: str = "openarmx_integrated_description") -> str:
    desc_share = get_package_share_directory(resolve_description_package(package))
    xacro_path = os.path.join(desc_share, rel_xacro_path)
    return xacro.process_file(xacro_path, mappings=mappings).toxml()


def resolve_gripper_control_mode(raw_mode: str, side_override: str = "") -> str:
    """Validate and resolve J8 gripper control mode: default ALWAYS 'mit', explicit optional 'csp'."""
    chosen = (side_override or "").strip().lower() or (raw_mode or "mit").strip().lower()
    if chosen == "same":
        # Legacy alias: arm mode NEVER silently forces gripper out of MIT.
        chosen = "mit"
    if chosen not in ("mit", "csp"):
        raise ValueError(f"Unsupported gripper_control_mode '{chosen}' (expected 'mit' or 'csp')")
    return chosen


def configure_arm_controllers_and_adapters(
    *,
    root: ET.Element,
    config: dict,
    sides: tuple[str, ...],
    side_modes: dict[str, str],
    side_has_gripper: dict[str, bool],
    execution: str = "forward",
    gripper_control: str = "topic",
    enable_forward_effort: bool = True,
    feedforward_scale: str = "",
    side_feedforward_scales: dict[str, str] | None = None,
    guard_enabled: bool = False,
    guard_scope: str = "per_arm",
    update_rate: int = 250,
    namespace: str = "",
    arm_limits: dict[str, float] | None = None,
    speed_kout: str = "",
    trajectory_retime_enable: bool = False,
    forward_controller_name: str = "forward_position_controller",
    gripper_topic_controller_suffix: str = "gripper_controller",
    explicit_jtc_override: bool = False,
    cartesian_solver: str = "qp",
    cartesian_response_mode: str = "precision",
    cartesian_nonconverged_policy: str = "best_effort",
    cartesian_validation_mode: str = "",
    node_factory=None,
) -> tuple[str, dict, list[str], list, list]:
    """
    Configure per-arm controllers, RNEA robot_description injection, torque guard,
    trajectory/cartesian adapters, and legacy_gripper_relay uniformly for ANY
    single-arm or bimanual launch.
    """
    make_node = node_factory or Node
    if execution not in ("unified", "forward", "trajectory", "cartesian", "cartesian_rt"):
        raise ValueError("execution must be unified, forward, trajectory, cartesian or cartesian_rt")
    cartesian_solver = (cartesian_solver or "qp").strip().lower()
    if cartesian_solver not in ("dls", "qp", "fd"):
        raise ValueError("cartesian_solver must be dls, qp or fd")
    cartesian_response_mode = (cartesian_response_mode or "precision").strip().lower()
    if cartesian_response_mode not in ("precision", "fast"):
        raise ValueError("cartesian_response_mode must be precision or fast")
    cartesian_nonconverged_policy = (cartesian_nonconverged_policy or "best_effort").strip().lower()
    if cartesian_nonconverged_policy not in ("best_effort", "hold_last", "strict"):
        raise ValueError("cartesian_nonconverged_policy must be best_effort, hold_last or strict")
    cartesian_validation_mode = (cartesian_validation_mode or "").strip().lower()
    if cartesian_validation_mode not in ("", "strict", "best_effort"):
        raise ValueError("cartesian_validation_mode must be '', 'strict', or 'best_effort'")
    if gripper_control not in ("topic", "action"):
        raise ValueError("gripper_control must be topic or action")

    arm_limits = arm_limits or {}
    side_feedforward_scales = side_feedforward_scales or {}
    xml = ET.tostring(root, encoding="unicode")
    urdf_links = {link.attrib.get("name", "") for link in root.findall("link")}
    cartesian_base_frame = "openarmx_body_link0" if "openarmx_body_link0" in urdf_links else "world"
    urdf_velocity = {
        j.attrib["name"]: float(j.find("limit").attrib["velocity"])
        for j in root.findall("joint")
        if j.find("limit") is not None and "velocity" in j.find("limit").attrib
    }

    if feedforward_scale and (
        not math.isfinite(float(feedforward_scale)) or not 0 <= float(feedforward_scale) <= 2
    ):
        raise ValueError("feedforward_scale must be finite in [0,2]")

    manager = config.setdefault("controller_manager", {}).setdefault("ros__parameters", {})
    for name in list(config):
        if any(name.startswith(side + "_") for side in ("left", "right") if side not in sides):
            config.pop(name)
    for name in list(manager):
        if any(name.startswith(side + "_") for side in ("left", "right") if side not in sides):
            manager.pop(name)
    manager["update_rate"] = int(update_rate)

    names: list[str] = ["joint_state_broadcaster"]
    inactive_names: list[str] = []
    side_jtc_backend: dict[str, str] = {}
    side_fpc_name: dict[str, str] = {}
    side_ctc_validation_mode: dict[str, str] = {}
    for side in sides:
        # Single unified validation_mode for BOTH MIT and CSP Cartesian Trajectory Controllers:
        # launch override cartesian_validation_mode > {side}_arm_controllers.yaml > "strict"
        yaml_vm = (
            config.get(f"{side}_cartesian_trajectory_controller", {})
            .get("ros__parameters", {})
            .get("validation_mode", "strict")
        )
        resolved_vm = (cartesian_validation_mode or str(yaml_vm or "strict")).strip().lower()
        if resolved_vm not in ("strict", "best_effort"):
            raise ValueError(
                f"{side}_cartesian_trajectory_controller.validation_mode must be strict or best_effort"
            )
        side_ctc_validation_mode[side] = resolved_vm
        side_mode = side_modes[side]
        if side_mode not in ("mit", "csp", "speed"):
            raise ValueError("control_mode must be mit, csp or speed")
        if (execution in ("trajectory", "cartesian") or explicit_jtc_override) and side_mode == "speed":
            raise ValueError("Speed is a realtime velocity interface; use forward execution.")
        if execution == "cartesian" and side_mode != "csp":
            raise ValueError("cartesian execution currently requires control_mode:=csp")

        fpc = f"{side}_forward_position_controller"
        vel_alias = f"{side}_forward_velocity_controller"
        if forward_controller_name != "forward_position_controller":
            if side_mode != "speed" or forward_controller_name != "forward_velocity_controller":
                raise ValueError("Only the Speed forward_velocity_controller legacy alias is supported")
            if vel_alias not in manager and fpc in manager:
                manager[vel_alias] = manager.pop(fpc)
            else:
                manager.pop(fpc, None)
            if vel_alias not in config and fpc in config:
                config[vel_alias] = config.pop(fpc)
            else:
                config.pop(fpc, None)
            fpc = vel_alias
        else:
            manager.pop(vel_alias, None)
            config.pop(vel_alias, None)

        manager.setdefault(fpc, {})["type"] = "openarmx_forward_controller/OpenArmXForwardCommandController"
        params = config.setdefault(fpc, {}).setdefault("ros__parameters", {})
        if "max_velocity" in arm_limits:
            params["max_velocity"] = [
                min(arm_limits["max_velocity"], urdf_velocity[j]) for j in params["joints"]
            ]
        if "max_acceleration" in arm_limits:
            params["max_acceleration"] = [arm_limits["max_acceleration"]] * len(params["joints"])
        params.update(
            robot_description=xml,
            control_mode=side_mode,
            torque_guard_enable=guard_enabled,
            rnea_enable=(side_mode == "mit" and bool(enable_forward_effort)),
            legacy_gripper_enable=(side_has_gripper.get(side, False) and side_mode != "speed"),
        )
        if speed_kout:
            params["speed_kout"] = float(speed_kout)
        if feedforward_scale:
            params["feedforward_scale"] = float(feedforward_scale)
        side_scale = side_feedforward_scales.get(side, "")
        if side_scale:
            if not math.isfinite(float(side_scale)) or not 0 <= float(side_scale) <= 2:
                raise ValueError(f"invalid {side} feedforward scale")
            params["feedforward_scale"] = float(side_scale)

        jtc = f"{side}_joint_trajectory_controller"
        if guard_enabled and jtc in config:
            config[jtc]["ros__parameters"]["set_last_command_interface_value_as_state_on_activation"] = False
        if guard_enabled and execution == "trajectory" and side_mode == "csp":
            backend = f"{side}_torque_guard_jtc"
            manager[backend] = manager.pop(jtc)
            config[backend] = config.pop(jtc)
            manager[backend]["type"] = "openarmx_torque_guard/GuardedJointTrajectoryController"
            config[backend]["ros__parameters"].setdefault("guard_backend_result_timeout_s", 2.0)
            jtc = backend
        if execution == "cartesian":
            manager[jtc]["type"] = "openarmx_cartesian_trajectory_controller/CartesianTrajectoryController"
            cartesian = config[jtc]["ros__parameters"]
            cartesian.update(
                robot_description=xml,
                validation_mode=side_ctc_validation_mode[side],
                **{
                    "kinematics.base": cartesian_base_frame,
                    "kinematics.tip": f"openarmx_{side}_link7_pico",
                    "kinematics.plugin_name": "kinematics_interface_kdl/KinematicsInterfaceKDL",
                    "kinematics.plugin_package": "kinematics_interface",
                    "kinematics.alpha": 0.01,
                    "max_cartesian_speed": 0.10,
                    "max_angular_speed": 0.50,
                    "resample_dt": 0.01,
                },
            )

        cart_rt = f"{side}_cartesian_controller"
        manager.setdefault(cart_rt, {})["type"] = (
            "openarmx_cartesian_controller/OpenArmXCartesianController"
        )
        cart_params = config.setdefault(cart_rt, {}).setdefault("ros__parameters", {})
        cart_params.setdefault("joints", [f"openarmx_{side}_joint{i}" for i in range(1, 8)])
        if cartesian_response_mode == "fast":
            cart_params.update(
                response_mode="fast",
                output_shaping_enable=True,
                shaping_frequency=26.0,
                shaping_damping=0.90,
                velocity_limit_enable=True,
                acceleration_limit_enable=True,
                jerk_limit_enable=False,
                max_velocity=[4.5, 4.5, 6.0, 6.0, 9.9, 9.9, 9.9],
                max_acceleration=[25.0, 25.0, 30.0, 30.0, 35.0, 35.0, 35.0],
                max_single_tick_step_rad=0.15,
                input_velocity_cutoff_hz=18.0,
                dls_damping=0.02,
                dls_iterations=10,
                dls_step=0.5,
                pose_kp_linear=18.0,
                pose_kp_angular=15.0,
                qp_smooth_weight=0.02,
                qp_damping=0.001,
                qp_max_iterations=40,
                max_cartesian_linear_speed=1.00,
                max_cartesian_angular_speed=3.00,
                fd_stiffness_linear=240.0,
                fd_stiffness_angular=180.0,
                fd_damping_250hz=0.94,
                fd_virtual_inertia=0.10,
                fd_velocity_tracking_gain=18.0,
                fd_velocity_reg=0.02,
            )
        else:
            cart_params.update(
                response_mode="precision",
                output_shaping_enable=True,
                shaping_frequency=8.0,
                shaping_damping=1.0,
                velocity_limit_enable=True,
                acceleration_limit_enable=True,
                jerk_limit_enable=False,
                max_velocity=[2.5, 2.5, 3.0, 3.0, 3.5, 3.5, 3.5],
                max_acceleration=[10.0, 10.0, 12.0, 12.0, 14.0, 14.0, 14.0],
                max_single_tick_step_rad=0.15,
                input_velocity_cutoff_hz=6.0,
                dls_damping=0.02,
                dls_iterations=6,
                dls_step=0.5,
                pose_kp_linear=8.0,
                pose_kp_angular=6.0,
                qp_smooth_weight=0.08,
                qp_damping=0.001,
                qp_max_iterations=40,
                max_cartesian_linear_speed=0.50,
                max_cartesian_angular_speed=1.50,
                fd_stiffness_linear=160.0,
                fd_stiffness_angular=120.0,
                fd_damping_250hz=0.96,
                fd_virtual_inertia=0.10,
                fd_velocity_tracking_gain=12.0,
                fd_velocity_reg=0.02,
            )
        if "max_velocity" in arm_limits:
            cart_params["max_velocity"] = [
                min(arm_limits["max_velocity"], urdf_velocity[j]) for j in cart_params["joints"]
            ]
        if "max_acceleration" in arm_limits:
            cart_params["max_acceleration"] = [arm_limits["max_acceleration"]] * len(
                cart_params["joints"]
            )
        cart_params.update(
            robot_description=xml,
            control_mode=side_mode,
            base_frame=cartesian_base_frame,
            tip_frame=f"openarmx_{side}_link7_pico",
            solver_type=cartesian_solver,
            nonconverged_policy=cartesian_nonconverged_policy,
            torque_guard_enable=guard_enabled,
            rnea_enable=(side_mode == "mit" and bool(enable_forward_effort)),
        )
        if speed_kout:
            cart_params["speed_kout"] = float(speed_kout)
        if feedforward_scale:
            cart_params["feedforward_scale"] = float(feedforward_scale)
        if side_scale:
            cart_params["feedforward_scale"] = float(side_scale)

        side_fpc_name[side] = fpc
        if explicit_jtc_override:
            names.append(jtc)
        elif execution == "unified":
            # Authentic 4-in-1 Preload + C++ Auto-Switch Mux:
            # Keep 100% untouched original controller plugins preloaded inside controller_manager.
            # ForwardController starts ACTIVE; standby original plugins preload INACTIVE.
            names.append(fpc)
            inactive_names.append(cart_rt)
            if side_mode == "csp":
                jtc_backend = f"{side}_torque_guard_jtc" if guard_enabled else f"{side}_jtc_backend"
                side_jtc_backend[side] = jtc_backend
                jtc_template = copy.deepcopy(config.get(jtc, {"ros__parameters": {}}))
                if guard_enabled:
                    jtc_template.setdefault("ros__parameters", {})[
                        "set_last_command_interface_value_as_state_on_activation"
                    ] = False
                    jtc_template["ros__parameters"].setdefault("guard_backend_result_timeout_s", 2.0)
                manager[jtc_backend] = {
                    "type": (
                        "openarmx_torque_guard/GuardedJointTrajectoryController"
                        if guard_enabled
                        else "joint_trajectory_controller/JointTrajectoryController"
                    )
                }
                config[jtc_backend] = jtc_template
                inactive_names.append(jtc_backend)

                if not guard_enabled:
                    ctc_ctrl = f"{side}_cartesian_trajectory_controller"
                    manager[ctc_ctrl] = {
                        "type": "openarmx_cartesian_trajectory_controller/CartesianTrajectoryController"
                    }
                    ctc_template = copy.deepcopy(
                        config.get(ctc_ctrl) or config.get(jtc, {"ros__parameters": {}})
                    )
                    ctc_params = ctc_template.setdefault("ros__parameters", {})
                    ctc_params.update(
                        robot_description=xml,
                        validation_mode=side_ctc_validation_mode[side],
                        **{
                            "kinematics.base": cartesian_base_frame,
                            "kinematics.tip": f"openarmx_{side}_link7_pico",
                            "kinematics.plugin_name": "kinematics_interface_kdl/KinematicsInterfaceKDL",
                            "kinematics.plugin_package": "kinematics_interface",
                            "kinematics.alpha": 0.01,
                            "max_cartesian_speed": 0.10,
                            "max_angular_speed": 0.50,
                            "resample_dt": 0.01,
                        },
                    )
                    config[ctc_ctrl] = ctc_template
                    inactive_names.append(ctc_ctrl)
            elif side_mode == "mit":
                # Isolate MIT Joint Trajectory and MIT Cartesian Trajectory into dedicated
                # OpenArmXForwardCommandController instances (zero overlap with Joint RT).
                mit_jtc_ctrl = f"{side}_mit_joint_trajectory_controller"
                mit_ctc_ctrl = f"{side}_mit_cartesian_trajectory_controller"
                side_jtc_backend[side] = mit_jtc_ctrl
                for dedicated_ctrl in (mit_jtc_ctrl, mit_ctc_ctrl):
                    manager[dedicated_ctrl] = {
                        "type": "openarmx_forward_controller/OpenArmXForwardCommandController"
                    }
                    dedicated_cfg = copy.deepcopy(config[fpc])
                    dedicated_cfg.setdefault("ros__parameters", {})["legacy_gripper_enable"] = False
                    config[dedicated_ctrl] = dedicated_cfg
                    inactive_names.append(dedicated_ctrl)
            else:
                side_jtc_backend[side] = fpc
        elif execution == "cartesian_rt":
            names.append(cart_rt)
        else:
            names.append(fpc if execution == "forward" or side_mode == "mit" else jtc)

        if side_has_gripper.get(side, False):
            if gripper_control == "action":
                g_name = f"{side}_gripper_controller"
                manager[g_name] = {"type": "position_controllers/GripperActionController"}
                config[g_name] = {
                    "ros__parameters": {
                        "joint": f"openarmx_{side}_finger_joint1",
                        "action_monitor_rate": 50.0,
                        "goal_tolerance": 0.001,
                        "max_effort": 0.0,
                        "allow_stalling": True,
                        "stall_velocity_threshold": 0.0001,
                        "stall_timeout": 1.0,
                    }
                }
                other_g = f"{side}_gripper_forward_position_controller"
                manager.pop(other_g, None)
                config.pop(other_g, None)
                names.append(g_name)
            else:
                g_name = f"{side}_{gripper_topic_controller_suffix}"
                manager[g_name] = {"type": "forward_command_controller/ForwardCommandController"}
                config[g_name] = {
                    "ros__parameters": {
                        "joints": [f"openarmx_{side}_finger_joint1"],
                        "interface_name": "position",
                    }
                }
                for candidate_g in (
                    f"{side}_gripper_controller",
                    f"{side}_gripper_forward_position_controller",
                ):
                    if candidate_g != g_name:
                        manager.pop(candidate_g, None)
                        config.pop(candidate_g, None)
                names.append(g_name)
        else:
            for stale_g in (f"{side}_gripper_controller", f"{side}_gripper_forward_position_controller"):
                manager.pop(stale_g, None)
                config.pop(stale_g, None)

    if inactive_names:
        config["_openarmx_inactive_controllers"] = inactive_names

    adapters: list = []
    if execution == "unified" and not explicit_jtc_override:
        for side in sides:
            side_mode = side_modes[side]
            fpc_name = side_fpc_name[side]
            cart_rt_name = f"{side}_cartesian_controller"
            jtc_backend = side_jtc_backend[side]
            ctc_ctrl = f"{side}_cartesian_trajectory_controller"

            if side_mode == "mit":
                fpc_params = config[fpc_name]["ros__parameters"]
                mit_jtc_ctrl = f"{side}_mit_joint_trajectory_controller"
                mit_ctc_ctrl = f"{side}_mit_cartesian_trajectory_controller"
                base_adapter_params = {
                    "arm": side,
                    "torque_guard_enable": guard_enabled,
                    "control_rate": float(update_rate),
                    "trajectory_retime_enable": bool(trajectory_retime_enable),
                    "max_velocity": fpc_params["max_velocity"],
                    "max_acceleration": fpc_params["max_acceleration"],
                    "acceleration_limit_enable": fpc_params["acceleration_limit_enable"],
                }
                # 1. Dedicated MIT Joint Trajectory adapter -> isolated mit_joint_trajectory_controller
                jtraj_adapter_params = dict(
                    base_adapter_params,
                    executor_controller=mit_jtc_ctrl,
                    action_name=f"{side}_mit_trajectory_backend/follow_joint_trajectory",
                )
                adapters.append(
                    make_node(
                        package="openarmx_forward_controller",
                        executable="mit_trajectory_adapter",
                        name=f"{side}_mit_trajectory_adapter",
                        namespace=namespace,
                        parameters=[jtraj_adapter_params],
                        output="screen",
                    )
                )
                adapters.append(
                    make_node(
                        package="openarmx_forward_controller",
                        executable="mit_trajectory_topic_adapter",
                        name=f"{side}_mit_trajectory_topic_adapter",
                        namespace=namespace,
                        parameters=[{"arm": side}],
                        output="screen",
                    )
                )
                # 2. Dedicated MIT Cartesian Trajectory chain -> isolated mit_cartesian_trajectory_controller
                ctraj_jtraj_params = dict(
                    base_adapter_params,
                    executor_controller=mit_ctc_ctrl,
                    action_name=f"{side}_mit_cart_jtraj_backend/follow_joint_trajectory",
                )
                adapters.append(
                    make_node(
                        package="openarmx_forward_controller",
                        executable="mit_trajectory_adapter",
                        name=f"{side}_mit_cartesian_jtraj_adapter",
                        namespace=namespace,
                        parameters=[ctraj_jtraj_params],
                        output="screen",
                    )
                )
                adapters.append(
                    make_node(
                        package="openarmx_cartesian_trajectory_adapter",
                        executable="cartesian_trajectory_node",
                        name=f"{side}_cartesian_trajectory_adapter",
                        namespace=namespace,
                        parameters=[
                            {
                                "arm": side,
                                "ik_backend": "kdl",
                                "execution_backend": "mit",
                                "joint_trajectory_controller_name": f"{side}_mit_cart_jtraj_backend",
                                "action_name": f"{side}_mit_ctc_backend/follow_cartesian_trajectory",
                                "base_frame": cartesian_base_frame,
                                "tool_frame": f"openarmx_{side}_link7_pico",
                                "robot_description": xml,
                                "validation_mode": side_ctc_validation_mode[side],
                            }
                        ],
                        output="screen",
                    )
                )
            elif side_mode == "csp":
                adapters.append(
                    make_node(
                        package="openarmx_forward_controller",
                        executable="mit_trajectory_topic_adapter",
                        name=f"{side}_joint_trajectory_topic_adapter",
                        namespace=namespace,
                        parameters=[{"arm": side}],
                        output="screen",
                    )
                )
                if not guard_enabled:
                    adapters.append(
                        make_node(
                            package="openarmx_cartesian_trajectory_action",
                            executable="cartesian_trajectory_action_node",
                            name=f"{side}_cartesian_trajectory_action",
                            namespace=namespace,
                            parameters=[
                                {
                                    "arm": side,
                                    "base_frame": cartesian_base_frame,
                                    "tool_frame": f"openarmx_{side}_link7_pico",
                                    "controller_name": ctc_ctrl,
                                    "action_name": f"{side}_ctc_action_backend/follow_cartesian_trajectory",
                                    "command_max_cartesian_speed": 0.10,
                                    "command_max_angular_speed": 0.50,
                                    "validation_mode": side_ctc_validation_mode[side],
                                }
                            ],
                            output="screen",
                        )
                    )

            has_real_arm_hw = any(
                (hw.findtext("plugin") or "").strip() == "openarmx_hardware/ArmHardware"
                for rc in root.findall("ros2_control")
                for hw in rc.findall("hardware")
            )
            mux_params = {
                "arm": side,
                "control_mode": side_mode,
                "controller_manager": "controller_manager",
                "base_frame": cartesian_base_frame,
                "tip_frame": f"openarmx_{side}_link7_pico",
                "forward_controller": fpc_name,
                "cartesian_controller": cart_rt_name,
                "initial_active_controller": fpc_name,
                "idle_release_s": 0.30,
                "switch_timeout_s": 1.0,
                "readiness_wait_ms": 40,
                "require_hardware_safety_gate": bool(has_real_arm_hw),
                "safety_alert_topic": f"openarmx_{side}_hardware_params/safety_alert",
            }
            if side_mode == "csp":
                mux_params.update(
                    {
                        "joint_trajectory_backend_controller": jtc_backend,
                        "cartesian_trajectory_backend_controller": "" if guard_enabled else ctc_ctrl,
                        "joint_trajectory_public_action": f"{side}_joint_trajectory_controller/follow_joint_trajectory",
                        "joint_trajectory_backend_action": (
                            f"{side}_jtc_guarded_backend/follow_joint_trajectory"
                            if guard_enabled
                            else f"{jtc_backend}/follow_joint_trajectory"
                        ),
                        "cartesian_trajectory_public_action": (
                            ""
                            if guard_enabled
                            else f"{side}_joint_trajectory_controller/follow_cartesian_trajectory"
                        ),
                        "cartesian_trajectory_backend_action": (
                            ""
                            if guard_enabled
                            else f"{side}_ctc_action_backend/follow_cartesian_trajectory"
                        ),
                        "enable_raw_ctc_topic_trigger": not guard_enabled,
                    }
                )
            elif side_mode == "mit":
                mux_params.update(
                    {
                        "joint_trajectory_backend_controller": f"{side}_mit_joint_trajectory_controller",
                        "cartesian_trajectory_backend_controller": f"{side}_mit_cartesian_trajectory_controller",
                        "joint_trajectory_public_action": f"{side}_joint_trajectory_controller/follow_joint_trajectory",
                        "joint_trajectory_backend_action": f"{side}_mit_trajectory_backend/follow_joint_trajectory",
                        "cartesian_trajectory_public_action": f"{side}_joint_trajectory_controller/follow_cartesian_trajectory",
                        "cartesian_trajectory_backend_action": f"{side}_mit_ctc_backend/follow_cartesian_trajectory",
                        "enable_raw_ctc_topic_trigger": False,
                    }
                )
            else:
                mux_params.update(
                    {
                        "joint_trajectory_backend_controller": "",
                        "cartesian_trajectory_backend_controller": "",
                        "joint_trajectory_public_action": "",
                        "joint_trajectory_backend_action": "",
                        "cartesian_trajectory_public_action": "",
                        "cartesian_trajectory_backend_action": "",
                        "enable_raw_ctc_topic_trigger": False,
                    }
                )

            adapters.append(
                make_node(
                    package="openarmx_controller_mux",
                    executable="controller_mux_node",
                    name=f"{side}_controller_mux",
                    namespace=namespace,
                    parameters=[mux_params],
                    output="screen",
                )
            )

    if execution == "trajectory" and not explicit_jtc_override:
        for side in sides:
            if side_modes[side] != "mit":
                continue
            fpc_params = config[f"{side}_forward_position_controller"]["ros__parameters"]
            adapter_params = {
                "arm": side,
                "torque_guard_enable": guard_enabled,
                "control_rate": float(update_rate),
                "trajectory_retime_enable": bool(trajectory_retime_enable),
                "max_velocity": fpc_params["max_velocity"],
                "max_acceleration": fpc_params["max_acceleration"],
                "acceleration_limit_enable": fpc_params["acceleration_limit_enable"],
            }
            adapters.append(
                make_node(
                    package="openarmx_forward_controller",
                    executable="mit_trajectory_adapter",
                    name=f"{side}_mit_trajectory_adapter",
                    namespace=namespace,
                    parameters=[adapter_params],
                    output="screen",
                )
            )
            adapters.append(
                make_node(
                    package="openarmx_forward_controller",
                    executable="mit_trajectory_topic_adapter",
                    name=f"{side}_mit_trajectory_topic_adapter",
                    namespace=namespace,
                    parameters=[{"arm": side}],
                    output="screen",
                )
            )

    if execution == "cartesian":
        for side in sides:
            adapters.append(
                make_node(
                    package="openarmx_cartesian_trajectory_action",
                    executable="cartesian_trajectory_action_node",
                    name=f"{side}_cartesian_trajectory_action",
                    namespace=namespace,
                    parameters=[
                        {
                            "arm": side,
                            "base_frame": cartesian_base_frame,
                            "tool_frame": f"openarmx_{side}_link7_pico",
                            "controller_name": f"{side}_joint_trajectory_controller",
                            "action_name": f"{side}_joint_trajectory_controller/follow_cartesian_trajectory",
                            "command_max_cartesian_speed": 0.10,
                            "command_max_angular_speed": 0.50,
                            "validation_mode": side_ctc_validation_mode[side],
                        }
                    ],
                    output="screen",
                )
            )

    active_gripper_sides = tuple(s for s in sides if side_has_gripper.get(s, False))
    if active_gripper_sides:
        relay_selection = "both" if len(active_gripper_sides) == 2 else active_gripper_sides[0]
        adapters.append(
            make_node(
                package="openarmx_forward_controller",
                executable="legacy_gripper_relay.py",
                namespace=namespace,
                parameters=[
                    {
                        "backend": gripper_control,
                        "arm_selection": relay_selection,
                        "target_topic_suffix": gripper_topic_controller_suffix,
                    }
                ],
                output="screen",
            )
        )

    guard_startup: list = []
    if guard_enabled:
        guard_params = {"arms": list(sides), "scope": guard_scope}
        for side in sides:
            side_mode = side_modes[side]
            if execution == "unified" and not explicit_jtc_override:
                fpc_name = side_fpc_name[side]
                candidates = [fpc_name, f"{side}_cartesian_controller"]
                if side_mode == "csp":
                    jtc_backend = side_jtc_backend[side]
                    candidates.append(jtc_backend)
                    gate_name = f"{side}_torque_guard_trajectory_gate"
                    guard_params[side + "_ingress"] = gate_name
                    guard_startup.append(
                        make_node(
                            package="openarmx_torque_guard",
                            executable="torque_guard_trajectory_gate",
                            name=gate_name,
                            namespace=namespace,
                            parameters=[
                                {
                                    "arm": side,
                                    "backend": jtc_backend,
                                    "external": f"{side}_jtc_guarded_backend",
                                }
                            ],
                            output="screen",
                        )
                    )
                elif side_mode == "mit":
                    candidates.extend(
                        [
                            f"{side}_mit_joint_trajectory_controller",
                            f"{side}_mit_cartesian_trajectory_controller",
                        ]
                    )
                guard_params[side + "_controller"] = fpc_name
                guard_params[side + "_controllers"] = candidates
            else:
                guard_params[side + "_controller"] = side + (
                    "_torque_guard_jtc"
                    if execution == "trajectory" and side_mode == "csp"
                    else (
                        "_cartesian_controller"
                        if execution == "cartesian_rt"
                        else "_forward_position_controller"
                    )
                )
                if execution == "trajectory" and side_mode == "csp":
                    gate_name = f"{side}_torque_guard_trajectory_gate"
                    guard_params[side + "_ingress"] = gate_name
                    guard_startup.append(
                        make_node(
                            package="openarmx_torque_guard",
                            executable="torque_guard_trajectory_gate",
                            name=gate_name,
                            namespace=namespace,
                            parameters=[{"arm": side, "backend": f"{side}_torque_guard_jtc"}],
                            output="screen",
                        )
                    )
        guard_startup.append(
            make_node(
                package="openarmx_torque_guard",
                executable="torque_guard_coordinator",
                namespace=namespace,
                parameters=[guard_params],
                output="screen",
            )
        )

    return xml, config, names, adapters, guard_startup


def build_staged_control_stack(
    *,
    xml: str,
    config: dict,
    controller_names: list[str],
    adapters: list,
    guard_startup: list,
    guard_enabled: bool,
    namespace: str,
    configuration_summary: str,
    launch_rviz: bool = False,
    rviz_config_path: str = "",
    staged_hardware_activation: bool = True,
    node_factory=None,
) -> list:
    """
    Launch robot_state_publisher + ros2_control_node + staged hardware activation
    (or direct spawner for lightweight fake standalone launches) with bounded
    StartupDiagnostics and clean shutdown handling.
    """
    make_node = node_factory or Node
    ns = namespace.strip("/")
    root = ET.fromstring(xml)
    hardware_names = [item.attrib["name"] for item in root.findall("ros2_control")]
    inactive_controllers = list(config.pop("_openarmx_inactive_controllers", []))
    manager = config.setdefault("controller_manager", {}).setdefault("ros__parameters", {})
    if staged_hardware_activation and hardware_names:
        manager["hardware_components_initial_state"] = {"unconfigured": hardware_names}

    yaml_path = write_controller_param_yaml(config, namespace=ns, prefix="openarmx_control_v2_")

    def cleanup(_context):
        if os.path.exists(yaml_path):
            os.unlink(yaml_path)
        return []

    critical_adapters = list(adapters)
    rviz_nodes = (
        [
            make_node(
                package="rviz2",
                executable="rviz2",
                namespace=ns,
                arguments=["-d", rviz_config_path],
                output="log",
            )
        ]
        if (launch_rviz and rviz_config_path)
        else []
    )
    all_adapters = critical_adapters + rviz_nodes

    publisher = make_node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=ns,
        parameters=[{"robot_description": xml}],
    )
    control = make_node(
        package="controller_manager",
        executable="ros2_control_node",
        namespace=ns,
        parameters=[{"robot_description": xml}, yaml_path],
        output="screen",
    )
    manager_path = (f"/{ns}" if ns else "") + "/controller_manager"

    if not staged_hardware_activation or not hardware_names:
        ordered = ["joint_state_broadcaster"] + [
            c for c in controller_names if c != "joint_state_broadcaster"
        ]
        spawner_node = make_node(
            package="controller_manager",
            executable="spawner",
            name="openarmx_controllers_ready",
            namespace=ns,
            arguments=[
                *ordered,
                "--controller-manager",
                manager_path,
                "--controller-manager-timeout",
                "60",
            ],
            output="screen",
        )
        actions: list = [
            RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
            publisher,
            control,
            spawner_node,
        ]
        if inactive_controllers:
            inactive_spawner = make_node(
                package="controller_manager",
                executable="spawner",
                name="openarmx_standby_controllers_preloaded",
                namespace=ns,
                arguments=[
                    *inactive_controllers,
                    "--inactive",
                    "--controller-manager",
                    manager_path,
                    "--controller-manager-timeout",
                    "60",
                ],
                output="screen",
            )
            actions.append(
                RegisterEventHandler(
                    OnProcessExit(
                        target_action=spawner_node,
                        on_exit=lambda ev, ctx: []
                        if ctx.is_shutdown or ev.returncode != 0
                        else [inactive_spawner],
                    )
                )
            )
            if all_adapters:
                actions.append(
                    RegisterEventHandler(
                        OnProcessExit(
                            target_action=inactive_spawner,
                            on_exit=lambda ev, ctx: []
                            if ctx.is_shutdown or ev.returncode != 0
                            else all_adapters,
                        )
                    )
                )
        elif all_adapters:
            actions.append(
                RegisterEventHandler(
                    OnProcessExit(
                        target_action=spawner_node,
                        on_exit=lambda ev, ctx: []
                        if ctx.is_shutdown or ev.returncode != 0
                        else all_adapters,
                    )
                )
            )
        return actions

    hardware_activation = make_node(
        package="openarmx_bringup",
        executable="activate_hardware.py",
        namespace=ns,
        arguments=hardware_names
        + ["--controller-manager", manager_path]
        + (
            [
                "--active-only",
                "--guard-coordinator",
                (f"/{ns}" if ns else "") + "/torque_guard_coordinator/startup_ready",
            ]
            if guard_enabled
            else []
        ),
        output="screen",
    )
    hardware_preflight = make_node(
        package="openarmx_bringup",
        executable="activate_hardware.py",
        namespace=ns,
        arguments=hardware_names + ["--controller-manager", manager_path, "--inactive-only"],
        output="screen",
    )
    controller_spawner = make_node(
        package="controller_manager",
        executable="spawner",
        name="openarmx_controllers_ready",
        namespace=ns,
        arguments=controller_names
        + ["--controller-manager", manager_path, "--controller-manager-timeout", "60"],
        output="screen",
    )
    standby_spawner = (
        make_node(
            package="controller_manager",
            executable="spawner",
            name="openarmx_standby_controllers_preloaded",
            namespace=ns,
            arguments=inactive_controllers
            + ["--inactive", "--controller-manager", manager_path, "--controller-manager-timeout", "60"],
            output="screen",
        )
        if inactive_controllers
        else None
    )
    controller_preloader = make_node(
        package="controller_manager",
        executable="spawner",
        name="openarmx_controllers_preloaded",
        namespace=ns,
        arguments=controller_names
        + inactive_controllers
        + ["--inactive", "--controller-manager", manager_path, "--controller-manager-timeout", "60"],
        output="screen",
    )
    controller_activation = make_node(
        package="openarmx_bringup",
        executable="activate_controllers.py",
        name="openarmx_controllers_ready",
        namespace=ns,
        arguments=controller_names + ["--controller-manager", manager_path],
        output="screen",
    )

    guarded_startup = guard_enabled
    ready = {"value": False}
    diagnostics = StartupDiagnostics()

    def failed(reason):
        def report(_context):
            get_logger("launch.user").error(diagnostics.summary(reason, configuration_summary))
            return []

        return [
            OpaqueFunction(function=report),
            LogInfo(msg="STARTUP ABORTED: " + reason),
            EmitEvent(event=Shutdown(reason=reason)),
        ]

    def critical_exit(event, context):
        if context.is_shutdown:
            return []
        return failed(f"Critical process {event.process_name} exited ({event.returncode})")

    def hardware_exit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return failed(f"Hardware initialization failed ({event.returncode}); controllers will not start")
        return [controller_spawner]

    def preflight_exit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return failed(f"Hardware preflight failed ({event.returncode}); controllers will not start")
        return [controller_preloader]

    def preload_exit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return failed(f"Controller preload failed ({event.returncode}); hardware will not be activated")
        return guard_startup + [hardware_activation]

    def active_hardware_exit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return failed(f"Hardware activation failed ({event.returncode}); controllers remain inactive")
        return [controller_activation]

    def spawner_exit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return failed(f"Controller activation failed ({event.returncode})")
        if standby_spawner is not None:
            return [standby_spawner]
        ready["value"] = True
        return [LogInfo(msg="OpenArmX controllers activated successfully")] + all_adapters

    def standby_exit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return failed(f"Standby controller preload failed ({event.returncode})")
        ready["value"] = True
        return [LogInfo(msg="OpenArmX controllers activated and standby plugins preloaded")] + all_adapters

    def controllers_exit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return failed(f"Controller activation failed ({event.returncode})")
        ready["value"] = True
        return [LogInfo(msg="OpenArmX controllers activated successfully")] + all_adapters

    def startup_timeout(context):
        if ready["value"] or context.is_shutdown:
            return []
        return failed("Control stack startup timed out (90 seconds)")

    handlers = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        RegisterEventHandler(
            OnProcessExit(
                target_action=hardware_activation,
                on_exit=active_hardware_exit if guarded_startup else hardware_exit,
            )
        ),
        RegisterEventHandler(OnProcessExit(target_action=controller_spawner, on_exit=spawner_exit)),
        RegisterEventHandler(OnProcessExit(target_action=hardware_preflight, on_exit=preflight_exit)),
        RegisterEventHandler(OnProcessExit(target_action=controller_preloader, on_exit=preload_exit)),
        RegisterEventHandler(OnProcessExit(target_action=controller_activation, on_exit=controllers_exit)),
    ]
    diagnostic_children = [
        (control, "hardware/controller_manager"),
        (hardware_preflight, "hardware_preflight"),
        (controller_preloader, "controller_preloader"),
        (hardware_activation, "hardware_activation"),
        (controller_spawner, "controller_spawner"),
        (controller_activation, "controller_activation"),
    ]
    if standby_spawner is not None:
        handlers.append(RegisterEventHandler(OnProcessExit(target_action=standby_spawner, on_exit=standby_exit)))
        diagnostic_children.append((standby_spawner, "standby_controller_preloader"))
    diagnostic_children += [(child, "torque_guard") for child in guard_startup]
    for child, label in diagnostic_children:
        handlers.append(
            RegisterEventHandler(
                OnProcessIO(
                    target_action=child,
                    on_stdout=lambda event, source=label: diagnostics.feed(source, "stdout", event.text),
                    on_stderr=lambda event, source=label: diagnostics.feed(source, "stderr", event.text),
                )
            )
        )
    for child in [publisher, control] + critical_adapters:
        handlers.append(RegisterEventHandler(OnProcessExit(target_action=child, on_exit=critical_exit)))

    startup_actions = [hardware_preflight] if guarded_startup else [hardware_activation]
    return (
        handlers
        + [publisher, control]
        + startup_actions
        + [TimerAction(period=90.0, actions=[OpaqueFunction(function=startup_timeout)])]
    )


def build_modular_control_nodes(
    robot_description: str,
    module_yaml_names: list[str],
    controllers_to_spawn: list[str],
    update_rate: int = 250,
    namespace: str = "",
    launch_rviz: bool = False,
    rviz_config_path: str = "",
) -> list:
    """Build lightweight robot_state_publisher + controller_manager + spawner (used by solo gripper)."""
    config = load_merged_module_yamls(module_yaml_names, update_rate=update_rate)
    if rviz_config_path:
        rviz_cfg = rviz_config_path
    else:
        desc_share = get_package_share_directory("openarmx_integrated_description")
        rviz_cfg = os.path.join(desc_share, "rviz", "module_display.rviz")
    return build_staged_control_stack(
        xml=robot_description,
        config=config,
        controller_names=controllers_to_spawn,
        adapters=[],
        guard_startup=[],
        guard_enabled=False,
        namespace=namespace,
        configuration_summary=f"modular={module_yaml_names}",
        launch_rviz=launch_rviz,
        rviz_config_path=rviz_cfg,
        staged_hardware_activation=False,
    )
