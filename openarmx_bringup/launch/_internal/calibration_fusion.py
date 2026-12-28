"""Self-contained URDF calibration delta fusion for OpenArmX bringup.

Zero dependency on openarmx_handeye_calibration: reads the canonical
`calibration_delta.yaml` from `openarmx_integrated_description` and applies
only the non-null joint and camera-mount corrections whose target frames exist
in the currently expanded URDF (bimanual, single-arm, with or without gripper).
"""
from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
import numpy as np
import yaml

SCHEMA = "openarmx.calibration_delta.v1"
CONVENTION = "nominal_right_multiply"
REL_DELTA_PATH = os.path.join("config", "calibration", "calibration_delta.yaml")


def resolve_default_delta_path(description_package: str = "openarmx_integrated_description") -> str:
    pkg = (description_package or "").strip() or "openarmx_integrated_description"
    if pkg == "openarmx_description":
        pkg = "openarmx_integrated_description"
    try:
        share = get_package_share_directory(pkg)
    except PackageNotFoundError:
        share = get_package_share_directory("openarmx_integrated_description")
    return os.path.join(share, REL_DELTA_PATH)


def _vec3(text: str | None, default: str = "0 0 0") -> np.ndarray:
    parts = (text if text is not None else default).split()
    if len(parts) != 3:
        raise ValueError(f"Expected 3D vector in URDF origin/axis, got {text!r}")
    arr = np.array([float(x) for x in parts], dtype=float)
    if not np.isfinite(arr).all():
        raise ValueError(f"Non-finite 3D vector in URDF: {text!r}")
    return arr


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=float,
    )


def matrix_to_rpy(rot: np.ndarray) -> tuple[float, float, float]:
    # Extrinsic XYZ (URDF roll-pitch-yaw): R = Rz(yaw) @ Ry(pitch) @ Rx(roll)
    sy = -float(rot[2, 0])
    if sy >= 1.0 - 1e-12:
        pitch = math.pi / 2.0
        yaw = 0.0
        roll = math.atan2(float(rot[0, 1]), float(rot[0, 2]))
    elif sy <= -1.0 + 1e-12:
        pitch = -math.pi / 2.0
        yaw = 0.0
        roll = math.atan2(-float(rot[0, 1]), -float(rot[0, 2]))
    else:
        pitch = math.asin(sy)
        roll = math.atan2(float(rot[2, 1]), float(rot[2, 2]))
        yaw = math.atan2(float(rot[1, 0]), float(rot[0, 0]))
    return roll, pitch, yaw


def origin_to_se3(joint_elem: ET.Element) -> np.ndarray:
    orig = joint_elem.find("origin")
    xyz = _vec3(orig.get("xyz") if orig is not None else None)
    rpy = _vec3(orig.get("rpy") if orig is not None else None)
    mat = np.eye(4, dtype=float)
    mat[:3, :3] = rpy_to_matrix(float(rpy[0]), float(rpy[1]), float(rpy[2]))
    mat[:3, 3] = xyz
    return mat


def _fmt_vec(values) -> str:
    cleaned = [0.0 if abs(float(v)) < 1e-15 else float(v) for v in values]
    return " ".join(f"{v:.12g}" for v in cleaned)


def set_joint_se3(joint_elem: ET.Element, mat: np.ndarray) -> None:
    orig = joint_elem.find("origin")
    if orig is None:
        orig = ET.SubElement(joint_elem, "origin")
    rpy = matrix_to_rpy(mat[:3, :3])
    orig.set("xyz", _fmt_vec(mat[:3, 3]))
    orig.set("rpy", _fmt_vec(rpy))


def validate_se3(raw, label: str) -> np.ndarray:
    arr = np.asarray(raw, dtype=float)
    if arr.shape != (4, 4) or not np.isfinite(arr).all():
        raise ValueError(f"{label}: expected finite 4x4 SE(3) matrix")
    if np.max(np.abs(arr[3] - np.array([0.0, 0.0, 0.0, 1.0]))) > 1e-9:
        raise ValueError(f"{label}: invalid homogeneous bottom row")
    rot = arr[:3, :3]
    if np.max(np.abs(rot.T @ rot - np.eye(3))) > 1e-6 or abs(float(np.linalg.det(rot)) - 1.0) > 1e-6:
        raise ValueError(f"{label}: rotation block is not proper SO(3)")
    return arr


def _collect_joint_patches(doc: dict) -> list[tuple[str, str, dict]]:
    """Return ordered (section, joint_name, spec) entries for non-null geometry."""
    patches: list[tuple[str, str, dict]] = []
    bases = doc.get("bases")
    if isinstance(bases, dict) and isinstance(bases.get("joints"), dict):
        for jname, spec in bases["joints"].items():
            if spec is not None:
                patches.append(("bases", jname, spec))
    arms = doc.get("arms")
    if isinstance(arms, dict):
        for side in ("left", "right"):
            arm_cfg = arms.get(side)
            if not isinstance(arm_cfg, dict):
                continue
            kin = arm_cfg.get("kinematics")
            if isinstance(kin, dict) and isinstance(kin.get("joints"), dict):
                for jname, spec in kin["joints"].items():
                    if spec is not None:
                        patches.append((f"arms.{side}.kinematics", jname, spec))
            tcp = arm_cfg.get("tcp")
            if isinstance(tcp, dict) and isinstance(tcp.get("joint"), dict):
                jspec = tcp["joint"]
                jname = jspec.get("name", f"openarmx_{side}_hand_tcp_joint")
                patches.append((f"arms.{side}.tcp", jname, jspec))
    return patches


def _collect_stored_non_geometry(doc: dict) -> list[str]:
    stored: list[str] = []
    arms = doc.get("arms")
    if isinstance(arms, dict):
        for side in ("left", "right"):
            arm_cfg = arms.get(side)
            if isinstance(arm_cfg, dict):
                for key in ("dynamics", "actuators", "payload", "freedrive"):
                    if arm_cfg.get(key) is not None:
                        stored.append(f"arms.{side}.{key}")
    cameras = doc.get("cameras")
    if isinstance(cameras, dict):
        for role in ("left", "right", "head"):
            cam_cfg = cameras.get(role)
            if isinstance(cam_cfg, dict):
                for key in ("intrinsics", "stereo", "rgbd", "depth"):
                    if cam_cfg.get(key) is not None:
                        stored.append(f"cameras.{role}.{key}")
    return stored


def apply_calibration_to_urdf(
    xml_str: str,
    delta_path: str | None = None,
    description_package: str = "openarmx_integrated_description",
) -> tuple[str, dict]:
    """Apply non-null geometry and camera mounts from calibration_delta.yaml in memory."""
    path = delta_path or resolve_default_delta_path(description_package)
    summary = {
        "path": path,
        "loaded": False,
        "applied_joints": [],
        "applied_cameras": [],
        "skipped": {},
        "stored_non_geometry": [],
    }
    if not path or not os.path.isfile(path):
        return xml_str, summary

    with open(path, "r", encoding="utf-8") as f:
        doc = yaml.safe_load(f)
    if doc is None:
        return xml_str, summary
    if not isinstance(doc, dict) or doc.get("schema") != SCHEMA or doc.get("convention") != CONVENTION:
        raise ValueError(
            f"Invalid calibration delta file {path}: expected schema={SCHEMA!r}, convention={CONVENTION!r}"
        )

    summary["loaded"] = True
    summary["stored_non_geometry"] = _collect_stored_non_geometry(doc)

    joint_patches = _collect_joint_patches(doc)
    cameras_cfg = doc.get("cameras") if isinstance(doc.get("cameras"), dict) else {}
    camera_mounts = [
        (role, cameras_cfg[role]["mount"])
        for role in ("left", "right", "head")
        if isinstance(cameras_cfg.get(role), dict) and cameras_cfg[role].get("mount") is not None
    ]
    if not joint_patches and not camera_mounts:
        return xml_str, summary

    root = ET.fromstring(xml_str)
    links = {el.get("name") for el in root.findall("link") if el.get("name")}
    joints = {el.get("name"): el for el in root.findall("joint") if el.get("name")}

    changed = False
    for section, jname, spec in joint_patches:
        if not isinstance(spec, dict) or "delta_T" not in spec:
            raise ValueError(f"{section}.{jname}: missing delta_T")
        joint_el = joints.get(jname)
        if joint_el is None:
            summary["skipped"][jname] = "joint_not_in_urdf"
            continue
        parent_el = joint_el.find("parent")
        child_el = joint_el.find("child")
        actual_parent = parent_el.get("link") if parent_el is not None else None
        actual_child = child_el.get("link") if child_el is not None else None
        if "parent" in spec and spec["parent"] != actual_parent:
            summary["skipped"][jname] = f"parent_mismatch({actual_parent}!={spec['parent']})"
            continue
        if "child" in spec and spec["child"] != actual_child:
            raise ValueError(f"{section}.{jname}: child link mismatch ({actual_child} != {spec['child']})")
        if "type" in spec and spec["type"] != joint_el.get("type"):
            raise ValueError(f"{section}.{jname}: joint type mismatch ({joint_el.get('type')} != {spec['type']})")
        if "axis" in spec and spec["axis"] is not None:
            axis_el = joint_el.find("axis")
            actual_axis = _vec3(axis_el.get("xyz") if axis_el is not None else None)
            expected_axis = np.asarray(spec["axis"], dtype=float)
            if expected_axis.shape != (3,) or not np.allclose(actual_axis, expected_axis, atol=1e-6):
                raise ValueError(f"{section}.{jname}: joint axis mismatch")

        current_T = origin_to_se3(joint_el)
        if spec.get("nominal") is not None:
            nominal_T = validate_se3(spec["nominal"], f"{section}.{jname}.nominal")
            if not np.allclose(current_T, nominal_T, atol=1e-5, rtol=0.0):
                raise ValueError(
                    f"{section}.{jname}: URDF origin does not match nominal baseline (possible duplicate application or model mismatch)"
                )
        delta_T = validate_se3(spec["delta_T"], f"{section}.{jname}.delta_T")
        if np.allclose(delta_T, np.eye(4), atol=1e-12, rtol=0.0):
            continue
        set_joint_se3(joint_el, current_T @ delta_T)
        summary["applied_joints"].append(jname)
        changed = True

    for role, mount in camera_mounts:
        if not isinstance(mount, dict):
            raise ValueError(f"cameras.{role}.mount must be a mapping or null")
        parent_link = mount.get("parent")
        child_link = mount.get("child", f"cam_{role}_link")
        joint_name = mount.get("joint_name", f"cam_{role}_joint")
        if not parent_link or parent_link not in links:
            summary["skipped"][child_link] = "parent_not_in_urdf"
            continue
        nominal_T = (
            validate_se3(mount["nominal"], f"cameras.{role}.mount.nominal")
            if mount.get("nominal") is not None
            else np.eye(4, dtype=float)
        )
        delta_T = validate_se3(mount["delta_T"], f"cameras.{role}.mount.delta_T")
        target_T = nominal_T @ delta_T

        if child_link in links:
            existing = joints.get(joint_name)
            if existing is None:
                raise ValueError(f"Camera link {child_link} already exists without joint {joint_name}")
            set_joint_se3(existing, target_T)
        else:
            if joint_name in joints:
                raise ValueError(f"Camera joint {joint_name} already exists in URDF")
            link_el = ET.SubElement(root, "link", {"name": child_link})
            _ = link_el
            joint_el = ET.SubElement(root, "joint", {"name": joint_name, "type": "fixed"})
            ET.SubElement(joint_el, "parent", {"link": parent_link})
            ET.SubElement(joint_el, "child", {"link": child_link})
            set_joint_se3(joint_el, target_T)
            links.add(child_link)
            joints[joint_name] = joint_el
        summary["applied_cameras"].append(role)
        changed = True

    if not changed:
        return xml_str, summary
    return ET.tostring(root, encoding="unicode"), summary
