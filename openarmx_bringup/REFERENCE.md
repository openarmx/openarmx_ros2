# openarmx_bringup — Detailed Technical Reference

English | [简体中文](REFERENCE_CN.md) | [Quick Start (README)](README.md)

**Version**: `V6.1`

---

## 1. Architecture & Operating Principles

### 1.1 Staged Hardware Activation & Startup Diagnostics

`openarmx.control_v2.launch.py`, `launch/assemblies/bimanual.launch.py`, and `launch/modules/{left,right}_arm.launch.py` all share the common staging engine in `launch/_internal/modular_launch_common.py`:

```text
1. Expand xacro (openarmx_integrated_description / arm / gripper) + merge atomic YAML modules
2. Start robot_state_publisher + ros2_control_node (250 Hz, hardware starts UNCONFIGURED)
3. Run scripts/activate_hardware.py
   ├── Configure ALL hardware components BEFORE activating ANY motor (prevents half-enabled bimanual state)
   └── Activate hardware components in deterministic order and verify every transition
4. Spawn core active controllers (joint_state_broadcaster, arm default controller, gripper controller)
   └── Spawner exits cleanly as node: openarmx_controllers_ready
5. In execution:=unified: preload standby controllers in INACTIVE state
   └── Spawner exits cleanly as node: openarmx_standby_controllers_preloaded
6. Start non-RT adapters (mit_trajectory_adapter, cartesian_trajectory_node/action,
   controller_mux_node, legacy_gripper_relay, optional torque_guard coordinator) + optional RViz2
```

- **Fail-fast Startup Diagnostics (`StartupDiagnostics`)**: Monitors critical processes (`robot_state_publisher`, `ros2_control_node`, hardware activation, controller spawners). If any critical process fails, launch prints a structured failure summary and aborts cleanly so downstream adapters or MoveIt never attach to a broken stack.
- **No Existing-Stack Adoption**: Checks for conflicting `ros2_control_node` / `controller_manager` instances in the same namespace before bringing up hardware.

### 1.2 4-in-1 Unified Control Architecture (`execution:=unified`)

In `execution:=unified` (default), each enabled arm preloads all required `ros2_control` controller plugins and starts an independent C++ `openarmx_controller_mux/controller_mux_node` (`<side>_controller_mux`).

| Arm `control_mode` | Channel 1: Joint RT | Channel 2: 250 Hz Cartesian RT | Channel 3: Joint Trajectory Action | Channel 4: Cartesian Trajectory Action |
| --- | --- | --- | --- | --- |
| **`mit`** | `<side>_forward_position_controller` (`OpenArmXForwardCommandController`) | `<side>_cartesian_controller` (`OpenArmXCartesianController`) | Isolated `<side>_mit_joint_trajectory_controller` (`OpenArmXForwardCommandController`) + `mit_trajectory_adapter` | Isolated `<side>_mit_cartesian_trajectory_controller` (`OpenArmXForwardCommandController`) + `mit_trajectory_adapter` + `cartesian_trajectory_node` (KDL CLIK) |
| **`csp`** | `<side>_forward_position_controller` (`OpenArmXForwardCommandController`) | `<side>_cartesian_controller` (`OpenArmXCartesianController`) | `<side>_jtc_backend` (`joint_trajectory_controller`) or `<side>_torque_guard_jtc` | `<side>_cartesian_trajectory_controller` (`openarmx_cartesian_trajectory_controller`) + `cartesian_trajectory_action_node` *(disabled if Torque Guard is enabled)* |
| **`speed`** | `<side>_forward_position_controller` (or `forward_velocity_controller`) | `<side>_cartesian_controller` (`OpenArmXCartesianController`) | *Unsupported (rejected)* | *Unsupported (rejected)* |

Key runtime properties:
- **Zero-proxy RT steady state**: Commands go directly to the active controller; `controller_mux_node` only triggers a `STRICT` controller switch when a different channel sends input after the previous channel is idle (`idle_release_s = 0.30 s`) and no trajectory action is executing.
- **Bumpless handoff (Plan A)**: Both `OpenArmXForwardCommandController` and `OpenArmXCartesianController` preserve held `position`, `effort`, `kp`, `kd` on deactivation (zeroing velocity only) and inherit `prev_cmd_q` / `prev_cmd_tau` on activation so switching channels produces `< 1 mm` drop even at `Hands Up`.
- **Unified Dual-Mode Cartesian Trajectory Validation**: A single parameter (`validation_mode: strict | best_effort`, overridden by `cartesian_validation_mode`) controls both MIT (`cartesian_trajectory_node`) and CSP (`openarmx_cartesian_trajectory_controller` + `~/validation_event`).

### 1.3 Execution Mode Matrix (`openarmx.control_v2.launch.py`)

| `execution` | `mit` | `csp` | `speed` | Description |
| --- | :---: | :---: | :---: | --- |
| `unified` *(default)* | Yes (4-in-1) | Yes (4-in-1) | Yes (2-in-1 RT) | Preloads all controllers + `controller_mux_node` |
| `forward` | Yes | Yes | Yes | Only `<side>_forward_position_controller` (or `forward_velocity_controller`) |
| `trajectory` | Yes (`mit_trajectory_adapter` + FPC) | Yes (`joint_trajectory_controller`) | Rejected | Joint trajectory execution (MoveIt compatible) |
| `cartesian` | Rejected *(use `unified`)* | Yes (`openarmx_cartesian_trajectory_controller` + action node) | Rejected | Standalone CSP Cartesian trajectory stack *(requires `torque_guard_enable:=false`)* |
| `cartesian_rt` | Yes | Yes | Yes | Standalone 250 Hz `OpenArmXCartesianController` (`~/target_pose`, `~/target_twist`, `~/target_wrench`) |

### 1.4 Orthogonal Gripper Mode & Plan B Bridge

- **Independent Motor Mode**: `gripper_control_mode` defaults to `mit` (or explicit `csp`) and **never** inherits arm `control_mode` (even when the arm runs `speed` or `csp`, J8 stays in its explicitly selected mode).
- **Plan B Gripper Bridge (`gripper_control:=auto`)**: Resolves to `topic` inside `ros2_control_node` (`<side>_gripper_controller` as lightweight `ForwardCommandController`, zero action-preemption overhead during high-rate VR/teleop), while `legacy_gripper_relay.py` simultaneously provides external `GripperCommand` action compatibility and legacy 8-element command extraction for MoveIt, Teach, and RViz panels. Explicit `gripper_control:=action` spawns `GripperActionController` directly.
- **Shared vs Standalone CAN**: `left/right_gripper_transport` supports `shared_can` (shares arm SocketCAN bus with `bus_divider:=5` → 50 Hz gripper scheduling) or `standalone_can` (dedicated CAN interface via `left/right_gripper_can_interface`).

---

## 2. Package Layout

```text
openarmx_bringup/
├── CMakeLists.txt
├── LICENSE
├── package.xml
├── README.md                                  # Quick start (EN)
├── README_CN.md                               # Quick start (CN)
├── REFERENCE.md                               # This document (EN)
├── REFERENCE_CN.md                            # Detailed reference (CN)
├── config/controllers/
│   ├── modules/
│   │   ├── left_arm_controllers.yaml          # Left arm 4-in-1 controllers & MIT gains (SSOT)
│   │   ├── right_arm_controllers.yaml         # Right arm 4-in-1 controllers & MIT gains (SSOT)
│   │   ├── left_gripper_controllers.yaml      # Left gripper topic/action controller config
│   │   └── right_gripper_controllers.yaml     # Right gripper topic/action controller config
│   ├── openarmx_control_v2.yaml               # Merged compatibility snapshot for external tools
│   └── torque_guard.yaml                      # Overload torque guard thresholds & stop/hold gains
├── launch/
│   ├── openarmx.control_v2.launch.py          # Canonical entry (4-in-1 unified & single-channel)
│   ├── openarmx.bimanual.launch.py            # Legacy compatibility wrapper (used by MoveIt demo)
│   ├── openarmx.cartesian.launch.py           # Convenience wrapper (CSP + execution:=cartesian)
│   ├── openarmx.cartesian_vr.launch.py        # CSP Cartesian + openarmx_cartesian_vr_adapter
│   ├── assemblies/
│   │   └── bimanual.launch.py                 # Modular composable bimanual/humanoid_stub launch
│   ├── modules/
│   │   ├── left_arm.launch.py                 # Standalone 7-DOF left arm only (no gripper)
│   │   ├── right_arm.launch.py                # Standalone 7-DOF right arm only (no gripper)
│   │   ├── left_gripper.launch.py             # Standalone J8 left gripper only
│   │   └── right_gripper.launch.py            # Standalone J8 right gripper only
│   └── _internal/
│       ├── modular_launch_common.py           # Shared YAML composer, controller & staging engine
│       └── torque_guard_config.py             # Shared Torque Guard validation & URDF injection
├── rviz/bimanual.rviz
├── scripts/
│   ├── activate_hardware.py                   # Two-phase configure-all -> activate-all helper
│   ├── activate_controllers.py                # Controller activation helper
│   ├── cartesian_demo.py                      # Single-step CSP Cartesian trajectory demo
│   ├── mit_trajectory_demo.py                 # FollowJointTrajectory demo for MIT adapter
│   └── random_fk_cartesian_probe.py           # Deterministic random-FK Cartesian action probe
└── test/
    ├── test_unified_4in1_bringup.py
    ├── test_cartesian_rt_bringup.py
    ├── test_modular_bringup.py
    ├── test_guarded_startup.py
    ├── test_startup_diagnostics.py
    └── test_torque_guard_launch.py
```

---

## 3. Complete Launch Parameter Reference

### 3.1 `openarmx.control_v2.launch.py` (All Arguments)

#### Core Stack & Hardware

| Parameter | Default | Allowed Values / Range | Description |
| --- | --- | --- | --- |
| `use_fake_hardware` | `true` | `true` \| `false` | `GenericSystem` simulation vs physical SocketCAN |
| `fake_sensor_commands` | `false` | `true` \| `false` | Mirror commands to sensor interfaces in fake mode |
| `arm_selection` | `both` | `both` \| `left` \| `right` | Active arms |
| `control_mode` | `mit` | `mit` \| `csp` \| `speed` | Default motor mode for enabled arms |
| `left_control_mode` | `''` | `''` \| `mit` \| `csp` \| `speed` | Per-arm override for left arm |
| `right_control_mode` | `''` | `''` \| `mit` \| `csp` \| `speed` | Per-arm override for right arm |
| `execution` | `unified` | `unified` \| `forward` \| `trajectory` \| `cartesian` \| `cartesian_rt` | Controller execution topology |
| `update_rate` | `250` | Positive int (Hz) | `controller_manager` RT loop frequency |
| `left_can_interface` | `can1` | SocketCAN device | Left arm CAN bus |
| `right_can_interface` | `can0` | SocketCAN device | Right arm CAN bus |
| `can_fd` | `false` | `false` \| `true` | CAN 2.0 (`false`) vs CAN-FD (`true`) |
| `namespace` | `''` | String | ROS 2 namespace prefix |
| `launch_rviz` | `true` | `true` \| `false` | Start RViz2 |
| `description_package` | `openarmx_integrated_description` | Package name | Robot description package |
| `description_file` | `openarmx.urdf.xacro` | Filename | Top-level xacro entry |
| `arm_type` | `openarmx` | `openarmx` | Arm variant |
| `lower_body_slot` | `none` | `none` \| `humanoid_stub` | Base mount (`world` vs `pelvis_upper_mount`) |
| `config_file` | `''` | YAML file path | Optional custom YAML deep-merged over module YAMLs |

#### End-Effector & Gripper

| Parameter | Default | Allowed Values | Description |
| --- | --- | --- | --- |
| `hand` | `true` | `true` \| `false` | Global gripper enable |
| `left_ee_type` / `right_ee_type` | `''` | `''` \| `openarmx_hand` \| `none` | Per-side end-effector override |
| `gripper_control` | `auto` | `auto` \| `topic` \| `action` | Controller type (`auto` → `topic` + `legacy_gripper_relay`) |
| `gripper_control_mode` | `mit` | `mit` \| `csp` | Independent J8 motor mode |
| `left_gripper_control_mode` / `right_gripper_control_mode` | `''` | `''` \| `mit` \| `csp` | Per-side J8 motor mode override |
| `gripper_csp_speed_limit` | `1.0` | `> 0` (rad/s) | J8 CSP speed limit |
| `left_gripper_transport` / `right_gripper_transport` | `shared_can` | `shared_can` \| `standalone_can` | Share arm CAN bus or use dedicated bus |
| `left_gripper_can_interface` / `right_gripper_can_interface` | `''` | SocketCAN device | Dedicated CAN bus when `standalone_can` |
| `gripper_bus_divider` | `5` | Positive int | Shared-bus divider (5 → 50 Hz at 250 Hz loop) |
| `left_gripper_bus_divider` / `right_gripper_bus_divider` | `''` | Positive int | Per-side divider override |

#### Dynamics, Speed & Cartesian Control

| Parameter | Default | Allowed Values / Range | Description |
| --- | --- | --- | --- |
| `enable_forward_effort` | `true` | `true` \| `false` | Enable MIT RNEA gravity/dynamics feedforward |
| `feedforward_scale` | `''` (YAML `0.8`) | `''` or `[0.0, 2.0]` | Global feedforward scale override |
| `left_feedforward_scale` / `right_feedforward_scale` | `''` | `''` or `[0.0, 2.0]` | Per-arm feedforward scale override |
| `csp_speed_limit` | `1.0` | `> 0` (rad/s) | CSP motor-side velocity cap |
| `speed_limit` | `0.5` | `> 0` (rad/s) | Speed-mode motor velocity cap |
| `speed_acceleration` | `10.0` | `> 0` (rad/s²) | Speed-mode motor acceleration ramp |
| `speed_kout` | `''` | `''` or `[0, 100]` | Speed outer position-error gain override |
| `max_velocity` | `''` | `''` or `(0, 1.5]` rad/s | Trajectory planning/adapter velocity cap |
| `max_acceleration` | `''` | `''` or `(0, 2.0]` rad/s² | Trajectory planning/adapter acceleration cap |
| `trajectory_retime_enable` | `false` | `true` \| `false` | Enable MIT trajectory adapter retiming |
| `forward_controller_name` | `forward_position_controller` | `forward_position_controller` \| `forward_velocity_controller` | Forward controller instance suffix |
| `cartesian_solver` | `qp` | `dls` \| `qp` \| `fd` | 250 Hz Cartesian RT solver |
| `cartesian_response_mode` | `precision` | `precision` \| `fast` | Cartesian RT shaper & gain preset |
| `cartesian_nonconverged_policy` | `best_effort` | `best_effort` \| `hold_last` \| `strict` | Behavior when RT IK solver does not converge |
| `cartesian_validation_mode` | `''` (YAML `strict`) | `''` \| `strict` \| `best_effort` | Unified MIT & CSP Cartesian trajectory validation policy |

#### Optional Torque Guard (`torque_guard_*`)

| Parameter | Default | Allowed Values | Description |
| --- | --- | --- | --- |
| `torque_guard_enable` | `false` | `true` \| `false` | Enable overload torque guard (`mit`/`csp` only; fake testing requires `OPENARMX_GUARD_TESTING=1` and nonzero `ROS_DOMAIN_ID`) |
| `torque_guard_config` | `''` | YAML file path | Override `config/controllers/torque_guard.yaml` |
| `torque_guard_trip_ratio` | `0.90` | `(0, 1]` | Overload trip fraction of peak torque |
| `torque_guard_release_ratio` | `0.85` | `(0, trip_ratio)` | Release fraction of peak torque |
| `torque_guard_trip_duration_s` | `0.10` | `> 0` (s) | Sustained overload duration to latch |
| `torque_guard_release_duration_s` | `1.0` | `> 0` (s) | Sustained safe duration before release |
| `torque_guard_scope` | `per_arm` | `per_arm` \| `both_arms` | Isolate single arm or stop both arms |

### 3.2 Startup Default MIT Gains (`config/controllers/modules/{left,right}_arm_controllers.yaml`)

| Joints | Motor Type | Default `kp` | Default `kd` | `max_effort` (Nm) | `feedforward_effort_limit` (Nm) |
| --- | --- | ---: | ---: | ---: | ---: |
| J1, J2 | OB04 | `150.0` | `15.0` | `120.0` | `20.0` |
| J3 | OB03 | `150.0` | `20.0` | `60.0` | `7.0` |
| J4 | OB03 | `150.0` | `15.0` | `60.0` | `7.0` |
| J5, J6, J7 | OB00 | `50.0` | `2.5` | `14.0` | `2.0` |
| J8 (Gripper) | OB00 | `50.0` | `2.5` | — | — |

---

## 4. ROS 2 Interfaces Exposed by `execution:=unified`

Replace `<side>` with `left` or `right` (prefix with `/<namespace>` when `namespace` is non-empty).

### 4.1 Command Topics

| Topic | Type | Channel / Target |
| --- | --- | --- |
| `/<side>_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | Joint RT (7 floats; or 8 floats with legacy gripper when enabled) |
| `/<side>_forward_position_controller/joint_reference` | `openarmx_interfaces/msg/JointReference7` | Timestamped position/velocity/acceleration reference |
| `/<side>_forward_position_controller/mit_full_commands` | `openarmx_interfaces/msg/MitFullCommand7` | Full 5-parameter MIT command (`q, dq, effort, kp, kd`) |
| `/<side>_cartesian_controller/target_pose` | `geometry_msgs/msg/PoseStamped` | 250 Hz Cartesian RT pose target |
| `/<side>_cartesian_controller/target_twist` | `geometry_msgs/msg/TwistStamped` | 250 Hz Cartesian RT velocity target |
| `/<side>_cartesian_controller/target_wrench` | `geometry_msgs/msg/WrenchStamped` | Cartesian RT admittance / wrench input |
| `/<side>_gripper_controller/commands` | `std_msgs/msg/Float64MultiArray` | Continuous gripper opening command (`[0.0..0.044]` m) |

### 4.2 Trajectory & Gripper Actions

| Action | Type | Description |
| --- | --- | --- |
| `/<side>_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | Joint trajectory execution (MoveIt & custom clients) |
| `/<side>_joint_trajectory_controller/follow_cartesian_trajectory` | `openarmx_interfaces/action/FollowCartesianTrajectory` | Multi-waypoint Cartesian trajectory (`strict` / `best_effort`) |
| `/<side>_gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | Action-style gripper command |

### 4.3 State, Diagnostics & Controller Management

| Topic / Service | Type | Description |
| --- | --- | --- |
| `/joint_states` | `sensor_msgs/msg/JointState` | Joint positions, velocities, efforts (250 Hz) |
| `/<side>_cartesian_controller/current_pose` | `geometry_msgs/msg/PoseStamped` | Live TCP pose (50 Hz; seamlessly backed by TF2 when Cartesian RT is inactive) |
| `/<side>_cartesian_controller/diagnostics` | `std_msgs/msg/Float64MultiArray` | 35-float RT diagnostics including live `control_mode` (`d[20]`) and `kp/kd` (`d[21..34]`) |
| `/<side>_forward_position_controller/state` | `std_msgs/msg/Float64MultiArray` | 96-float FPC diagnostics |
| `/<side>_controller_mux/status` | `std_msgs/msg/String` | Transient-local 10 Hz JSON status of 4-in-1 mux state |
| `/controller_manager/list_controllers` & `/controller_manager/switch_controller` | `controller_manager_msgs/srv/*` | Standard `ros2_control` inspection & switching |

---

## 5. Utility Scripts & CLI Examples

### 5.1 Bundled Demo & Probe Scripts

```bash
# Send a small FollowJointTrajectory goal to the MIT trajectory adapter
ros2 run openarmx_bringup mit_trajectory_demo.py --arm right

# Publish a small Cartesian step (use with CSP Cartesian launch)
ros2 run openarmx_bringup cartesian_demo.py --arm right

# Run deterministic random-FK Cartesian action probe
ros2 run openarmx_bringup random_fk_cartesian_probe --arm right --count 5
```

### 5.2 Quick CLI Commands on a Running `execution:=unified` Stack

```bash
# Inspect active & standby controllers
ros2 control list_controllers

# Check 4-in-1 mux status for right arm
ros2 topic echo /right_controller_mux/status --once

# Switch Cartesian RT response mode online (precision <-> fast)
ros2 param set /right_cartesian_controller response_mode fast

# Send a single-shot joint position command (7 arm joints, rad)
ros2 topic pub --once /right_forward_position_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 1.4, 0.0, 0.0, 0.0]}"
```

---

## 6. Automated Tests

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --packages-select openarmx_bringup
colcon test-result --verbose --test-result-base build/openarmx_bringup

# End-to-end 4-in-1 unified bringup contract test (MIT, CSP, Speed on fake hardware)
python3 -m pytest src/openarmx_ros2/openarmx_bringup/test/test_unified_4in1_bringup.py -v
```

---

## License

Licensed under [CC BY-NC-SA 4.0](LICENSE). Copyright (c) 2026 Chengdu Changshu Robotics Co., Ltd.

---

## 📞 Contact Us

### Chengdu Changshu Robotics Co., Ltd.
**成都长数机器人有限公司**

| Contact | Details |
|---------|---------|
| 📧 Email | openarmrobot@gmail.com |
| 📱 Phone / WeChat | +86-17746530375 |
| 🌐 Website | https://openarmx.com/ |
| 🌐 Docs | http://docs.openarmx.com/ |
| 📍 Address | Daochao Robotics Experience Base (Tomorrow City), Tianjin Humanoid Robot Center, Xiqing District, Tianjin, China |
| 👤 Contact Person | Mr. Wang |
