#!/usr/bin/env python3
"""Run deterministic random-joint FK targets through the Cartesian action."""

import argparse
import json
import math
import os
import random
import sys
from typing import Dict, List, Sequence, Tuple

import pinocchio as pin
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, Transform
from openarmx_interfaces.action import FollowCartesianTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import MultiDOFJointTrajectoryPoint


JOINT_COUNT = 7
PEAK_SPEED_RATIO = 1.5
LINEAR_TEST_SPEED_M_S = 0.06
ANGULAR_TEST_SPEED_RAD_S = 0.20
MIN_SEGMENT_SECONDS = 0.50


def default_urdf() -> str:
    share = get_package_share_directory("openarmx_integrated_description")
    return os.path.join(share, "urdf", "robot", "openarmx.urdf.xacro")


def load_pinocchio_model(urdf_path: str) -> pin.Model:
    if urdf_path.endswith(".xacro"):
        import xacro
        xml = xacro.process_file(
            urdf_path, mappings={"bimanual": "true", "hand": "true"}
        ).toxml()
        return pin.buildModelFromXML(xml)
    return pin.buildModelFromUrdf(urdf_path)


def quaternion_xyzw(rotation) -> Tuple[float, float, float, float]:
    coefficients = pin.Quaternion(rotation).coeffs()
    return tuple(float(value) for value in coefficients)


def fk_pose(
    model: pin.Model,
    data: pin.Data,
    joint_indices: Sequence[int],
    base_frame_id: int,
    tool_frame_id: int,
    joint_values: Sequence[float],
) -> Pose:
    q = pin.neutral(model)
    for joint_index, value in zip(joint_indices, joint_values):
        q[joint_index] = value
    pin.forwardKinematics(model, data, q)
    pin.updateFramePlacements(model, data)
    base = data.oMf[base_frame_id]
    tool = data.oMf[tool_frame_id]
    relative = base.inverse() * tool
    pose = Pose()
    pose.position.x = float(relative.translation[0])
    pose.position.y = float(relative.translation[1])
    pose.position.z = float(relative.translation[2])
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = \
        quaternion_xyzw(relative.rotation)
    return pose


def position_distance(first: Pose, second: Pose) -> float:
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(
        (first.position.x, first.position.y, first.position.z),
        (second.position.x, second.position.y, second.position.z))))


def orientation_distance(first: Pose, second: Pose) -> float:
    qa = pin.Quaternion(first.orientation.w, first.orientation.x,
                        first.orientation.y, first.orientation.z)
    qb = pin.Quaternion(second.orientation.w, second.orientation.x,
                        second.orientation.y, second.orientation.z)
    return float(qa.angularDistance(qb))


def segment_seconds(first: Pose, second: Pose) -> float:
    return max(
        PEAK_SPEED_RATIO * position_distance(first, second) / LINEAR_TEST_SPEED_M_S,
        PEAK_SPEED_RATIO * orientation_distance(first, second) / ANGULAR_TEST_SPEED_RAD_S,
        MIN_SEGMENT_SECONDS,
    )


class RandomFkProbe(Node):
    def __init__(self, arm: str) -> None:
        super().__init__("random_fk_cartesian_probe")
        self.arm = arm
        self.joint_names = [f"openarmx_{arm}_joint{index}" for index in range(1, JOINT_COUNT + 1)]
        self.joint_state: Dict[str, float] = {}
        self.joint_state_subscriber = self.create_subscription(
            JointState, "joint_states", self._joint_state_callback, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.action_client = ActionClient(
            self,
            FollowCartesianTrajectory,
            f"/{arm}_joint_trajectory_controller/follow_cartesian_trajectory",
        )

    def _joint_state_callback(self, message: JointState) -> None:
        self.joint_state.update(dict(zip(message.name, message.position)))

    def wait_for_state(self, timeout_seconds: float) -> None:
        deadline = self.get_clock().now().nanoseconds + int(timeout_seconds * 1e9)
        while self.get_clock().now().nanoseconds < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if all(name in self.joint_state for name in self.joint_names):
                return
        missing = [name for name in self.joint_names if name not in self.joint_state]
        raise RuntimeError(f"joint_states timeout, missing {missing}")

    def wait_for_tf(self, timeout_seconds: float):
        base_frame = "openarmx_body_link0"
        tool_frame = f"openarmx_{self.arm}_link7_pico"
        deadline = self.get_clock().now().nanoseconds + int(timeout_seconds * 1e9)
        while self.get_clock().now().nanoseconds < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                return self.tf_buffer.lookup_transform(base_frame, tool_frame, Time())
            except Exception:
                pass
        raise RuntimeError(f"TF timeout for {base_frame} -> {tool_frame}")

    def send_pose(self, pose: Pose, duration_seconds: float):
        goal = FollowCartesianTrajectory.Goal()
        goal.arm = self.arm
        goal.base_frame = "openarmx_body_link0"
        goal.tool_frame = f"openarmx_{self.arm}_link7_pico"
        goal.trajectory.header.frame_id = goal.base_frame
        point = MultiDOFJointTrajectoryPoint()
        transform = Transform()
        transform.translation.x = pose.position.x
        transform.translation.y = pose.position.y
        transform.translation.z = pose.position.z
        transform.rotation = pose.orientation
        point.transforms.append(transform)
        point.time_from_start.sec = int(duration_seconds)
        point.time_from_start.nanosec = int(round(
            (duration_seconds - point.time_from_start.sec) * 1e9))
        if point.time_from_start.nanosec >= 1_000_000_000:
            point.time_from_start.sec += 1
            point.time_from_start.nanosec -= 1_000_000_000
        goal.trajectory.points.append(point)
        send_future = self.action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=8.0)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            return None
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=40.0)
        result = result_future.result()
        if result is None:
            raise RuntimeError("Cartesian action result timeout")
        return result.result


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm", choices=("left", "right"), default="left")
    parser.add_argument("--samples", type=int, default=4)
    parser.add_argument("--seed", type=int, default=14014)
    parser.add_argument("--urdf", default=None)
    parser.add_argument("--state-timeout", type=float, default=8.0)
    parser.add_argument(
        "--report",
        default=None,
        help="write sampled joints, FK poses, timing, errors, and result as JSON",
    )
    args = parser.parse_args()
    if args.samples < 1 or args.samples > 20:
        parser.error("--samples must be between 1 and 20")

    model = load_pinocchio_model(args.urdf or default_urdf())
    data = model.createData()
    base_frame_id = model.getFrameId("openarmx_body_link0")
    tool_frame_id = model.getFrameId(f"openarmx_{args.arm}_link7_pico")
    if base_frame_id >= len(model.frames) or tool_frame_id >= len(model.frames):
        raise RuntimeError("requested FK frames are absent from the URDF")
    joint_ids = [model.getJointId(f"openarmx_{args.arm}_joint{index}")
                 for index in range(1, JOINT_COUNT + 1)]
    if any(joint_id == 0 for joint_id in joint_ids):
        raise RuntimeError("requested arm joints are absent from the URDF")
    q_indices = [model.idx_qs[joint_id] for joint_id in joint_ids]

    rclpy.init()
    node = RandomFkProbe(args.arm)
    try:
        node.wait_for_state(args.state_timeout)
        node.wait_for_tf(args.state_timeout)
        if not node.action_client.wait_for_server(timeout_sec=args.state_timeout):
            raise RuntimeError("Cartesian action server unavailable")

        nominal = [node.joint_state[name] for name in node.joint_names]
        limits = []
        for joint_id, q_index in zip(joint_ids, q_indices):
            lower = float(model.lowerPositionLimit[q_index])
            upper = float(model.upperPositionLimit[q_index])
            if not math.isfinite(lower) or not math.isfinite(upper) or lower >= upper:
                raise RuntimeError(f"invalid URDF limits for joint {joint_id}")
            limits.append((lower, upper))

        rng = random.Random(args.seed)
        samples = [nominal]
        for _ in range(args.samples):
            values = []
            for value, (lower, upper) in zip(nominal, limits):
                span = upper - lower
                margin = 0.10 * span
                local_lower = max(lower + margin, value - 0.20 * span)
                local_upper = min(upper - margin, value + 0.20 * span)
                values.append(rng.uniform(local_lower, local_upper))
            samples.append(values)

        poses = [fk_pose(model, data, q_indices, base_frame_id, tool_frame_id, values)
                 for values in samples]
        previous = poses[0]
        records = []
        print(f"random_fk_probe arm={args.arm} seed={args.seed} samples={args.samples}")
        for index, (values, pose) in enumerate(zip(samples[1:], poses[1:]), start=1):
            duration = segment_seconds(previous, pose)
            result = node.send_pose(pose, duration)
            if result is None:
                raise RuntimeError(f"sample {index}: action goal rejected")
            position_error = position_distance(result.final_pose, pose)
            orientation_error = orientation_distance(result.final_pose, pose)
            records.append({
                "sample": index,
                "joint_values_rad": [float(value) for value in values],
                "fk_pose": {
                    "position_m": [
                        float(pose.position.x),
                        float(pose.position.y),
                        float(pose.position.z),
                    ],
                    "orientation_xyzw": [
                        float(pose.orientation.x),
                        float(pose.orientation.y),
                        float(pose.orientation.z),
                        float(pose.orientation.w),
                    ],
                },
                "duration_s": float(duration),
                "position_error_m": float(position_error),
                "orientation_error_rad": float(orientation_error),
                "error_code": int(result.error_code),
            })
            print(
                f"sample={index} duration={duration:.3f}s "
                f"position_error={position_error * 1000.0:.3f}mm "
                f"orientation_error={math.degrees(orientation_error):.3f}deg "
                f"error_code={result.error_code} joints=" +
                ",".join(f"{value:.4f}" for value in values))
            if result.error_code != 0 or position_error > 0.006 or orientation_error > 0.08:
                raise RuntimeError(f"sample {index}: Cartesian execution did not meet tolerance")
            previous = pose
        print("random_fk_probe result=PASS")
        if args.report:
            report_directory = os.path.dirname(os.path.abspath(args.report))
            os.makedirs(report_directory, exist_ok=True)
            report = {
                "format": "openarmx_random_fk_cartesian_probe",
                "version": 1,
                "arm": args.arm,
                "seed": args.seed,
                "requested_samples": args.samples,
                "joint_names": node.joint_names,
                "initial_joint_values_rad": [float(value) for value in nominal],
                "records": records,
                "result": "PASS",
            }
            with open(args.report, "w", encoding="utf-8") as report_file:
                json.dump(report, report_file, ensure_ascii=False, indent=2)
                report_file.write("\n")
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        print(f"random_fk_probe result=FAIL reason={exc}", file=sys.stderr)
        try:
            rclpy.shutdown()
        except Exception:
            pass
        sys.exit(1)
