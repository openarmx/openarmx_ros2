# openarmx_cartesian_trajectory_controller

English | [简体中文](README_CN.md)

**Version**: `V6.1`

> **Detailed Technical Reference**: For full cubic-Hermite + SLERP interpolation math, differential IK preview checks, `strict` vs `best_effort` prefix truncation, `~/validation_event` format, complete parameter table, and ROS 2 Humble build notes, see [REFERENCE.md](REFERENCE.md) ([中文详解](REFERENCE_CN.md)).

---

## 1. Package Overview

`openarmx_cartesian_trajectory_controller` is OpenArmX's **Cartesian trajectory `ros2_control` controller plugin** (`openarmx_cartesian_trajectory_controller/CartesianTrajectoryController`) for 7-DOF arms (**OB04** on J1–J2, **OB03** on J3–J4, **OB00** on J5–J7) in **CSP** mode.

It inherits from `joint_trajectory_controller::JointTrajectoryController`, converting incoming Cartesian waypoint trajectories (`trajectory_msgs/msg/MultiDOFJointTrajectory`) into validated, smooth joint trajectories before handing them to JTC's real-time 250 Hz `update()` loop.

---

## 2. Design Motivation & Key Capabilities

Standard Cartesian trajectory controllers either execute online step-by-step IK (risking mid-motion singularities or joint-limit hits) or lack structured feedback when a waypoint is unreachable.

`openarmx_cartesian_trajectory_controller` adds **pre-execution full-trajectory preview** with dual validation modes and machine-readable diagnostics:

- **`strict` mode (default)**: Previews the entire resampled trajectory before moving; if any point violates URDF joint position/velocity limits, hits a singularity jump, or fails FK convergence, the whole trajectory is rejected (`0` waypoints executed) with detailed English diagnostics.
- **`best_effort` mode**: If waypoint `k` fails validation, refits and re-validates the longest valid prefix `1..k-1`, executes it cleanly to a stop, and still reports the exact rejection reason for waypoint `k`.
- **Structured event feedback**: Publishes `ACCEPTED|...`, `PARTIAL|...`, or `REJECTED|...` on `~/validation_event` for programmatic secondary development.

---

## 3. Architecture & Operating Mechanism

1. **Receive Cartesian Waypoints**: Subscribes to `~/cartesian_reference` (`MultiDOFJointTrajectory`); JTC's raw joint-space inputs are disabled so Cartesian tracking owns the chain cleanly.
2. **Smooth Interpolation**: Prepends current TCP pose at `t = 0`, checks or synthesizes segment timing (`max_cartesian_speed`, `max_angular_speed`), and builds a cubic-Hermite translation + shortest-arc SLERP orientation spline.
3. **Full-Path Differential IK Preview**: Resamples at `resample_dt` (`0.01 s`), solves differential IK via `kinematics_interface` (`KDL` or `Pinocchio`), and checks every sample against singularity step jumps (`0.35 rad`), URDF joint limits, velocity limits, and FK tracking accuracy.
4. **Commit or Report**: Installs the verified `JointTrajectory` into JTC's RT execution loop (or truncates/rejects according to `validation_mode`) and emits `~/validation_event`.

---

## 4. Quick Start (Simulation & Real Robot)

### 4.1 Simulation (CSP Unified Stack)

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=csp execution:=unified \
  cartesian_validation_mode:=strict
```

### 4.2 Real Robot (CSP Unified Stack on SocketCAN)

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false can_fd:=false \
  left_can_interface:=can1 right_can_interface:=can0 \
  control_mode:=csp execution:=unified \
  cartesian_validation_mode:=best_effort
```

### 4.3 Monitor Validation Events

```bash
ros2 topic echo /right_cartesian_trajectory_controller/validation_event
```

> **ROS 2 Humble Build Note**: Build this package with `-DBUILD_TESTING=OFF` on ROS 2 Humble (its upstream-derived GMock tests target Jazzy/Rolling `ros2_control` test headers).

---

## 5. Key Parameters

| Parameter | Default | Description |
| --- | --- | --- |
| `validation_mode` | `"strict"` | `"strict"` (reject all on any failure) or `"best_effort"` (execute valid prefix) |
| `kinematics.plugin_name` | `"kinematics_interface_kdl/KinematicsInterfaceKDL"` | Kinematics plugin (`KDL` or `Pinocchio`) |
| `kinematics.base` / `kinematics.tip` | *(required)* | Kinematic chain base frame and TCP tip link |
| `kinematics.alpha` | `0.01` | DLS singularity damping |
| `max_cartesian_speed` / `max_angular_speed` | `0.1` m/s / `0.5` rad/s | Timing synthesis & 1.05× timed speed check |
| `resample_dt` | `0.01` s | Cartesian resampling & differential IK step |

For full validation thresholds, `validation_event` protocol, MIT vs CSP Action pairing, and CMake build details, see [REFERENCE.md](REFERENCE.md).

---

## 📞 Contact Us

### Chengdu Changshu Robotics Co., Ltd.
**成都长数机器人有限公司**

| Contact | Information |
|---------|-------------|
| 📧 Email | openarmrobot@gmail.com |
| 📱 Phone / WeChat | +86-17746530375 |
| 🌐 Website | https://openarmx.com/ |
| 🌐 Documentation | http://docs.openarmx.com/ |
| 📍 Address | Daochao Robotics Experience Base (Tomorrow City), Tianjin Humanoid Robot Center, Xiqing District, Tianjin, China |
| 👤 Contact | Mr. Wang |
