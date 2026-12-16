# openarmx_cartesian_trajectory_controller Technical Reference

English | [简体中文](REFERENCE_CN.md) | [Quick Start](README.md)

**Version**: `V6.1`

---

## 1. Package Overview & Directory Layout

- **Package**: `openarmx_cartesian_trajectory_controller` (`V6.1`, Apache-2.0)
- **Exported `ros2_control` Plugin**: `openarmx_cartesian_trajectory_controller/CartesianTrajectoryController` (C++ `openarmx_cartesian_trajectory_controller::CartesianTrajectoryController`, inherits `joint_trajectory_controller::JointTrajectoryController`)
- **Parameter Schema**: Generated via `generate_parameter_library` from `config/openarmx_cartesian_trajectory_controller_parameters.yaml`
- **Hardware Motors**: J1–J2 **OB04** (120 Nm peak), J3–J4 **OB03** (60 Nm peak), J5–J7 **OB00** (14 Nm peak)

```text
openarmx_cartesian_trajectory_controller/
├── CMakeLists.txt
├── package.xml
├── openarmx_cartesian_trajectory_controller.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── config/
│   └── openarmx_cartesian_trajectory_controller_parameters.yaml
├── doc/
│   └── userdoc.rst
├── include/openarmx_cartesian_trajectory_controller/
│   ├── cartesian_trajectory.hpp
│   └── cartesian_trajectory_controller.hpp
├── src/
│   ├── cartesian_trajectory.cpp
│   └── cartesian_trajectory_controller.cpp
└── test/
    ├── cartesian_trajectory_controller_params.yaml
    ├── test_cartesian_trajectory.cpp
    ├── test_cartesian_trajectory_controller.cpp
    └── test_load_cartesian_trajectory_controller.cpp
```

---

## 2. Core Principles & Mechanisms

### 2.1 JTC Inheritance & Non-RT Preprocessing

`CartesianTrajectoryController` inherits from `joint_trajectory_controller::JointTrajectoryController`:
- In `on_configure()`, it explicitly destroys JTC's joint-space command entrypoints (`joint_command_subscriber_.reset(); action_server_.reset();`) while keeping JTC's RT 250 Hz `update()` loop and `~/controller_state` publisher untouched.
- All spline fitting, differential IK, and limit/singularity preview run once per incoming `~/cartesian_reference` message inside the non-RT `reference_callback()`, preserving real-time determinism.

### 2.2 Kinematics Plugin & URDF Limit Extraction

- Dynamically loads `kinematics_interface::KinematicsInterface` via `pluginlib` using `kinematics.plugin_package` (`kinematics_interface`) and `kinematics.plugin_name` (`kinematics_interface_kdl/KinematicsInterfaceKDL` by default, or `kinematics_interface_pinocchio/KinematicsInterfacePinocchio`).
- Calls ROS 2 Humble's 2-argument `kinematics_->initialize(get_node()->get_node_parameters_interface(), ctc_params_.kinematics.tip)`.
- Parses `robot_description` URDF, verifies `params_.joints` matches the `base -> tip` chain in exact order, and extracts per-joint `joint_lower_`, `joint_upper_`, `joint_has_limits_`, and `joint_max_velocity_`.

### 2.3 Four-Stage Pre-Execution Trajectory Preview (`build_joint_trajectory`)

1. **Header & Seed Check**: Rejects empty waypoint lists, `frame_id` neither empty nor equal to `kinematics.base`, future `header.stamp`, non-finite `last_commanded_state_` seed `q_seed`, or FK failure at `q_seed`.
2. **Waypoint & Timing Check (`build_cartesian_waypoints`)**:
   - Prepends current TCP pose at `t = 0` and validates finite translations + non-zero quaternions.
   - **Timed trajectories**: Requires strictly increasing `time_from_start` (skipping `i == 0 && t == 0.0`) and checks every segment against `<= 1.05 * max_cartesian_speed` and `<= 1.05 * max_angular_speed`.
   - **Untimed trajectories**: Automatically synthesizes durations via `min_segment_duration()` (`peak_speed_ratio = 1.5`, floored at `resample_dt`).
3. **Cartesian Spline (`CartesianTrajectory`)**:
   - Uses a local Humble-compatible `fill_cubic_spline_velocities()` to construct a $C^1$ cubic-Hermite translation spline paired with shortest-arc quaternion SLERP sharing the exact same normalized time profile, initialized from current TCP velocity (`start_velocity`).
4. **Full-Path Differential IK Preview (`solve_ik_along_path`)**:
   - Resamples every `resample_dt` (pinning the final sample to `path.duration()`), calls `convert_cartesian_deltas_to_joint_deltas()`, and checks **every sample** against 5 hard gates:

| Gate | Threshold | Failure Meaning |
| --- | --- | --- |
| Singularity / step jump | `\|delta_q[i]\| <= 0.35 rad` (`kMaxStepJumpRad`) | Excessive single-step joint excursion near singularity |
| Joint velocity limit | `\|delta_q[i]\| / dt <= 1.25 * joint_max_velocity_[i]` | Violates URDF joint speed limit |
| Joint position limit | `[joint_lower_[i] - 1e-3, joint_upper_[i] + 1e-3]` (clamped to `[lo, hi]`) | Exceeds URDF joint travel limit |
| Mid-path FK reachability | `pos_err <= 0.05 m`, `rot_err <= 0.25 rad` | Path drifted outside workspace / IK failed |
| Final-sample FK convergence | `pos_err <= 0.015 m`, `rot_err <= 0.08 rad` | Terminal target pose not reached accurately |

### 2.4 Dual Validation Modes (`strict` vs `best_effort`) & Unified Action Pairing

- **All waypoints pass**: Installs the generated `JointTrajectory` into JTC and publishes `ACCEPTED|<total_points>|` on `~/validation_event`.
- **`validation_mode == "strict"` (default)**: Any failure rejects the entire trajectory (`0` waypoints executed), logs the specific failed waypoint/joint/metric in English, and publishes `REJECTED|0|<total_points>|<diagnostic>`.
- **`validation_mode == "best_effort"`**: Walks backward from `candidate = first_failed_wp - 1` down to `1`, refits the spline and re-runs full-path IK on `1..candidate`. If a valid prefix exists, executes `1..candidate` smoothly to a complete stop and publishes `PARTIAL|<candidate>|<total_points>|<diagnostic>`; otherwise rejects with `REJECTED|0|<total_points>|<diagnostic>`.
- **Relationship with `openarmx_cartesian_trajectory_adapter` (MIT & CSP Action Server)**:
  - In `execution:=unified`, the public `FollowCartesianTrajectory` action (`/{side}_joint_trajectory_controller/follow_cartesian_trajectory`) is served by `openarmx_cartesian_trajectory_action` (CSP) or `openarmx_cartesian_trajectory_adapter` (MIT) and controlled by the shared launch argument `cartesian_validation_mode` (`strict` | `best_effort`), ensuring consistent dual-mode behavior across both MIT and CSP.

---

## 3. Complete ROS 2 Parameter Table

Defined in `config/openarmx_cartesian_trajectory_controller_parameters.yaml`:

| Parameter | Type | Default | Constraints / Meaning |
| --- | --- | --- | --- |
| `kinematics.plugin_name` | `string` | `"kinematics_interface_kdl/KinematicsInterfaceKDL"` | Non-empty; `KDL` or `Pinocchio` plugin class |
| `kinematics.plugin_package` | `string` | `"kinematics_interface"` | Non-empty; package exporting base class |
| `kinematics.base` | `string` | *(required)* | Non-empty; chain root link / reference pose frame |
| `kinematics.tip` | `string` | *(required)* | Non-empty; TCP link |
| `kinematics.alpha` | `double` | `0.01` | `>= 0.0`; DLS damping factor |
| `max_cartesian_speed` | `double` | `0.1` | `> 0.0`; linear speed limit (m/s) |
| `max_angular_speed` | `double` | `0.5` | `> 0.0`; angular speed limit (rad/s) |
| `resample_dt` | `double` | `0.01` | `> 0.0`; resampling & differential IK period (s) |
| `validation_mode` | `string` | `"strict"` | `"strict"` \| `"best_effort"` |
| `robot_description` | `string` | *(required)* | URDF XML read from controller node |
| *(Inherited JTC params)* | — | — | `joints`, `command_interfaces`, `state_interfaces`, `state_publish_rate`, `constraints.*`, etc. |

---

## 4. ROS 2 Interfaces

| Interface | Kind | Type | Format / Notes |
| --- | --- | --- | --- |
| `~/cartesian_reference` | Sub | `trajectory_msgs/msg/MultiDOFJointTrajectory` | `SystemDefaultsQoS().keep_last(1)`; uses `header.frame_id`, `header.stamp`, `points[k].transforms[0]`, `points[k].time_from_start` |
| `~/validation_event` | Pub | `std_msgs/msg/String` | `ACCEPTED\|<total>\|`, `PARTIAL\|<prefix>\|<total>\|<diag>`, or `REJECTED\|0\|<total>\|<diag>` |
| `~/controller_state` | Pub | `control_msgs/msg/JointTrajectoryControllerState` | Inherited JTC runtime tracking state |

*(JTC's `~/joint_trajectory` subscriber and `~/follow_joint_trajectory` action server are intentionally disabled in `on_configure()`.)*

---

## 5. Build & Test Notes (ROS 2 Humble)

```bash
# Recommended build command on ROS 2 Humble
colcon build --packages-select openarmx_cartesian_trajectory_controller \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=OFF
```

**Why `-DBUILD_TESTING=OFF` on ROS 2 Humble**:
The controller library itself is fully adapted for Humble (local `fill_cubic_spline_velocities`, `#if RCLCPP_VERSION_GTE(29, 0, 0)` URDF guard, 2-arg `kinematics_->initialize`). The three upstream-derived GMock test targets (`test_load_cartesian_trajectory_controller`, `test_cartesian_trajectory`, `test_cartesian_trajectory_controller` — 36 total test cases) still reference Jazzy/Rolling `ros2_control` test headers (`controller_interface/test_utils.hpp`, `ControllerInterfaceParams`, 3-arg `kinematics_->initialize`). Use `openarmx_cartesian_trajectory_adapter` GTests + live CSP fake/real verification on Humble.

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
