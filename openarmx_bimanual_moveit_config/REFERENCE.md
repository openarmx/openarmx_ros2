# openarmx_bimanual_moveit_config — Detailed Technical Reference

English | [简体中文](REFERENCE_CN.md) | [Quick Start (README)](README.md)

**Version**: `V6.1`

---

## 1. Architecture & Operating Principles

### 1.1 Launch Orchestration & Readiness Gating

`demo.launch.py` (real hardware default) and `demo_sim.launch.py` (fake hardware default) do **not** run a separate MoveIt-only `ros2_control` stack. Instead, both delegate hardware and controller bringup to `openarmx_bringup`:

```text
demo.launch.py / demo_sim.launch.py
 ├── 1. Strict parameter validation (robot_controller, velocity/accel, update_rate, start_tolerance)
 ├── 2. Include openarmx_bringup/launch/openarmx.bimanual.launch.py
 │      ├── Hardware (ArmHardware + GripperHardware on can0/can1, or GenericSystem fake)
 │      ├── 250 Hz controller_manager
 │      └── Spawner node: openarmx_controllers_ready
 └── 3. OnProcessExit(openarmx_controllers_ready)
        ├── returncode != 0  ──▶ Cancel MoveIt & Emit Shutdown (prevents MoveIt attaching to failed HW)
        └── returncode == 0  ──▶ Include launch/move_group_v2.launch.py
                                 ├── Fetch live /robot_description (TRANSIENT_LOCAL, 10 s timeout)
                                 ├── Apply runtime velocity/accel caps & MoveIt 2.5.10 LD_PRELOAD shim
                                 ├── Start moveit_ros_move_group/move_group
                                 └── Start rviz2 (-d config/moveit.rviz) if launch_rviz:=true
```

### 1.2 Live Model Synchronization (`move_group_v2.launch.py`)

When `move_group_v2.launch.py` starts (either standalone or via `demo*.launch.py`), it performs five deterministic setup steps:

1. **Exact URDF Synchronization**: Creates a temporary helper node (`move_group_v2_model_loader`) subscribing to `<namespace>/robot_description` with `TRANSIENT_LOCAL` QoS (10 s timeout). MoveGroup always plans against the **exact** URDF currently running on `ros2_control`, avoiding any xacro drift between bringup and MoveIt.
2. **External Controller Ownership (`moveit_manage_controllers = False`)**: MoveIt never loads, activates, or switches `ros2_control` controllers; controller lifecycle belongs exclusively to `openarmx_bringup` (and `openarmx_controller_mux` in `execution:=unified` mode).
3. **Runtime Planning Limit Clamping**: Overrides every non-finger joint in `robot_description_planning.joint_limits` with:
   - `has_velocity_limits = True`, `max_velocity = min(max_velocity_arg, urdf_joint_velocity_limit)`
   - `has_acceleration_limits = True`, `max_acceleration = max_acceleration_arg`
4. **Sub-millimeter Gripper Trajectory Preservation**: Sets `ompl.min_angle_change = 1e-5` so Time-Optimal Trajectory Generation (TOTG) does not discard small prismatic gripper motions near its `0.000 m` / `0.044 m` endpoints (TOTG's default `0.001` threshold equals 1 mm on prismatic joints).
5. **ROS 2 Humble `moveit_simple_controller_manager 2.5.10` Shutdown Shim**: On Linux when MoveIt `2.5.10` is detected, `controller_plugin_environment()` injects `LD_PRELOAD=<prefix>/lib/libmoveit_simple_controller_manager.so` into `move_group`. This prevents a known Humble 2.5.10 shutdown crash where the plugin loader destroys the DSO before callback-group destructors finish, without altering any system library.
6. **Critical Process Supervision**: If `move_group` exits unexpectedly, `OnProcessExit` emits a clean launch `Shutdown`.

### 1.3 Integration with CSP, MIT, and 4-in-1 `execution:=unified`

`config/moveit_controllers.yaml` always routes MoveIt execution to four standard action endpoints:
- `/left_joint_trajectory_controller/follow_joint_trajectory`
- `/right_joint_trajectory_controller/follow_joint_trajectory`
- `/left_gripper_controller/gripper_cmd`
- `/right_gripper_controller/gripper_cmd`

Depending on how the underlying control stack was launched, these action servers map transparently to:

| Control Stack Mode | Arm Trajectory Backend | Notes |
| --- | --- | --- |
| `demo.launch.py control_mode:=csp` | Official `joint_trajectory_controller` (`position` interface) | Default `csp_speed_limit` follows `max_velocity` (`1.0 rad/s`) |
| `demo.launch.py control_mode:=mit` | `mit_trajectory_adapter` → `openarmx_forward_controller` (`MIT` + RNEA gravity FF) | Optional trajectory retiming via `trajectory_retime_enable:=true` |
| `openarmx.control_v2.launch.py execution:=unified` + `move_group_v2.launch.py` | `openarmx_controller_mux` intercepts the same action names, switches atomically to the arm's trajectory backend (`mit_joint_trajectory_controller` in MIT or `jtc_backend` in CSP) with Plan A bumpless handoff, and releases ownership on completion | Allows co-existence of MoveIt, Joint RT, Cartesian RT, and Cartesian Trajectory without restarting |

### 1.4 Planning Pipelines & Kinematics

- **Planning Pipelines**: OMPL (default, RRTConnect/etc.), CHOMP, and Pilz Industrial Motion Planner (`PTP`, `LIN`, `CIRC`).
- **Kinematics Solver (`config/kinematics.yaml`)**: `kdl_kinematics_plugin/KDLKinematicsPlugin` for both `left_arm` and `right_arm` (`search_resolution = 0.005`, `timeout = 0.05 s`).
- **Start State Tolerance (`allowed_start_tolerance`)**: Passed directly to `trajectory_execution.allowed_start_tolerance` (default `0.02 rad ≈ 1.15°`, bounded to `(0, 5°]`; `0` is explicitly disallowed because zero disables MoveIt start validation).

---

## 2. Package Layout

```text
openarmx_bimanual_moveit_config/
├── CMakeLists.txt
├── package.xml
├── README.md                              # Quick-start guide (EN)
├── README_CN.md                           # Quick-start guide (CN)
├── REFERENCE.md                           # This document (EN)
├── REFERENCE_CN.md                        # Detailed reference (CN)
├── config/
│   ├── openarmx_bimanual.srdf             # Planning groups, end-effectors, named poses, ACM
│   ├── openarmx_bimanual.urdf.xacro       # Setup Assistant wrapper URDF
│   ├── kinematics.yaml                    # KDL IK plugin configuration
│   ├── joint_limits.yaml                  # Baseline velocity/acceleration limits & scaling
│   ├── moveit_controllers.yaml            # MoveItSimpleControllerManager action mapping
│   ├── pilz_cartesian_limits.yaml         # Pilz Cartesian velocity/acceleration limits
│   ├── initial_positions.yaml             # Default initial joint positions (0.0)
│   ├── sensors_3d.yaml                    # Optional 3D perception sensor config (empty by default)
│   ├── ros2_controllers.yaml              # Legacy Setup Assistant template (not used by demo*.launch.py)
│   └── moveit.rviz                        # MoveIt RViz layout
├── launch/
│   ├── demo.launch.py                     # One-command real robot bringup + MoveIt
│   ├── demo_sim.launch.py                 # One-command fake hardware bringup + MoveIt
│   ├── move_group_v2.launch.py            # Standalone MoveGroup + RViz attaching to live control stack
│   ├── move_group.launch.py               # Setup Assistant standard launcher (legacy)
│   ├── moveit_rviz.launch.py              # Setup Assistant RViz launcher (legacy)
│   ├── spawn_controllers.launch.py        # Setup Assistant controller spawner (legacy)
│   ├── static_virtual_joint_tfs.launch.py # Setup Assistant TF launcher (legacy)
│   └── setup_assistant.launch.py          # MoveIt Setup Assistant re-editing entry
├── test/
│   ├── test_launch_limits.py              # Validates parameter bounds in demo/demo_sim/move_group_v2
│   ├── test_controller_plugin_environment.py # Validates MoveIt 2.5.10 LD_PRELOAD shim
│   └── startup_failure_probe.py           # Verifies MoveIt cancels startup on controller failure
├── run_bimanual_moveit_sim.sh             # Convenience simulation wrapper script
└── run_bimanual_moveit_with_can2.0.sh     # Convenience CAN 2.0 wrapper script
```

---

## 3. Complete Launch Parameters

### 3.1 `demo.launch.py` & `demo_sim.launch.py` (All 26 Arguments)

| Argument | Default (`demo` / `demo_sim`) | Valid Range / Values | Purpose |
| --- | --- | --- | --- |
| `use_fake_hardware` | `false` / `true` | `true` \| `false` | Fake `GenericSystem` vs physical SocketCAN hardware |
| `control_mode` | `csp` | `csp` \| `mit` | Arm execution control mode |
| `robot_controller` | `joint_trajectory_controller` | `joint_trajectory_controller` only | Strictly enforced by launch validation |
| `update_rate` | `250` | Positive integer (Hz) | `ros2_control` update frequency |
| `description_package` | `openarmx_integrated_description` | Package name | Robot description package |
| `description_file` | `openarmx.urdf.xacro` | Xacro filename | Top-level URDF/xacro file |
| `arm_type` | `openarmx` | `openarmx` | Arm hardware variant |
| `right_can_interface` | `can0` | Linux CAN iface | Right arm CAN interface |
| `left_can_interface` | `can1` | Linux CAN iface | Left arm CAN interface |
| `can_fd` | `false` | `false` \| `true` | CAN 2.0 (`false`) vs CAN-FD (`true`) |
| `controllers_file` | `openarmx_bimanual_controllers.yaml` | YAML filename | Controller config passed to `openarmx_bringup` |
| `runtime_config_package` | `openarmx_bringup` | Package name | Package containing `controllers_file` |
| `allowed_start_tolerance` | `0.02` | `(0, 0.08727]` rad (`<= 5°`) | MoveIt start-state tolerance |
| `max_velocity` | `1.0` | `(0, 1.5]` rad/s | Arm planning & execution velocity ceiling |
| `max_acceleration` | `1.0` | `(0, 2.0]` rad/s² | Arm planning acceleration ceiling |
| `csp_speed_limit` | `''` (inherits `max_velocity`) | `''` or `(0, 15.0]` rad/s | Explicit CSP motor velocity limit override |
| `trajectory_retime_enable` | `true` | `true` \| `false` | Enable MIT trajectory adapter retiming |
| `enable_forward_effort` | `true` | `true` \| `false` | Enable MIT effort/RNEA feedforward |
| `feedforward_scale` | `''` (YAML default `0.8`) | `''` or `[0.0, 2.0]` | Override RNEA gravity feedforward scale |
| `arm_prefix` | `''` | String (namespace) | ROS 2 namespace prefix for multi-robot setups |
| `launch_rviz` | `true` | `true` \| `false` | Start RViz with `config/moveit.rviz` |
| `torque_guard_enable` | `false` | `true` \| `false` | Enable optional overload Torque Guard |
| `torque_guard_config` | `''` | File path | Custom `torque_guard.yaml` override |
| `torque_guard_trip_ratio` | `0.90` | `(0, 1]` | Torque overload trip threshold ratio |
| `torque_guard_release_ratio` | `0.85` | `(0, trip_ratio)` | Torque overload release threshold ratio |
| `torque_guard_trip_duration_s` | `0.10` | `> 0` (s) | Sustained trip duration before latching |
| `torque_guard_release_duration_s` | `1.0` | `> 0` (s) | Sustained release duration |
| `torque_guard_scope` | `per_arm` | `per_arm` \| `both_arms` | Fault isolation scope |

### 3.2 `move_group_v2.launch.py` (All 5 Arguments)

| Argument | Default | Valid Range | Purpose |
| --- | --- | --- | --- |
| `namespace` | `''` | String | Namespace of running control stack (`/robot_description` & controllers) |
| `launch_rviz` | `true` | `true` \| `false` | Launch RViz with `config/moveit.rviz` |
| `max_velocity` | `1.0` | `(0, 1.5]` rad/s | Arm planning velocity cap |
| `max_acceleration` | `1.0` | `(0, 2.0]` rad/s² | Arm planning acceleration cap |
| `allowed_start_tolerance` | `0.02` | `(0, 0.08727]` rad (`<= 5°`) | MoveIt start-state tolerance |

---

## 4. Configuration Reference

### 4.1 SRDF Planning Groups & End-Effectors (`config/openarmx_bimanual.srdf`)

| Group Name | Joints | End-Effector / Notes |
| --- | --- | --- |
| `left_arm` | `openarmx_left_joint1` .. `openarmx_left_joint7` | 7-DOF left arm chain |
| `right_arm` | `openarmx_right_joint1` .. `openarmx_right_joint7` | 7-DOF right arm chain |
| `left_gripper` | `openarmx_left_finger_joint1` | End-effector `left_ee` (`parent_link: openarmx_left_hand`); `openarmx_left_finger_joint2` is `passive_joint` (mimic) |
| `right_gripper` | `openarmx_right_finger_joint1` | End-effector `right_ee` (`parent_link: openarmx_right_hand`); `openarmx_right_finger_joint2` is `passive_joint` (mimic) |

### 4.2 Complete Pre-defined Named States (`config/openarmx_bimanual.srdf`)

| Group | State Name | Joint Values (rad for arms, m for grippers) | Description |
| --- | --- | --- | --- |
| `left_arm` / `right_arm` | `home` | `[0, 0, 0, 0, 0, 0, 0]` | Zero / neutral hang pose |
| `left_arm` / `right_arm` | `hands_up` | `[0, 0, 0, 1.8, 0, 0, 0]` | Elbow flexed to 1.8 rad |
| `left_gripper` / `right_gripper` | `closed` | `0.0` m | Fully closed |
| `left_gripper` | `half closed` | `0.022` m | Half open *(note space in name)* |
| `right_gripper` | `half_closed` | `0.022` m | Half open *(note underscore in name)* |
| `left_gripper` / `right_gripper` | `open` | `0.044` m | Fully open |
| `left_arm` / `right_arm` | `hands_up_low` | L: `[0, 0, 0, 1.6581, 0, 0, 0]` / R: `[0, 0, 0, 1.6581, 0, 0, 0]` | Lower hands-up (J4 = +95°) |
| `left_arm` / `right_arm` | `forward_raise` | L: `[-1.6581, 0, 0, 0, 0, 0, 0]` / R: `[1.6581, 0, 0, 0, 0, 0, 0]` | Forward raise (J1 = ∓95°) |
| `left_arm` / `right_arm` | `forward_overhead_raise` | L: `[-2.1817, 0, 0, 0, 0, 0, 0]` / R: `[2.1817, 0, 0, 0, 0, 0, 0]` | Forward overhead raise (J1 = ∓125°) |
| `left_arm` / `right_arm` | `lateral_raise` | L: `[-1.6581, -1.5708, 0, 0, 0, 0, 0]` / R: `[1.6581, 1.5708, 0, 0, 0, 0, 0]` | Lateral raise (J1 = ∓95°, J2 = ∓90°) |
| `left_arm` / `right_arm` | `diagonal_raise` | L: `[-2.5307, -0.5411, 0, 0, 0, 0, 0]` / R: `[2.5307, 0.5411, 0, 0, 0, 0, 0]` | Diagonal raise (J1 = ∓145°, J2 = ∓31°) |
| `left_arm` / `right_arm` | `forward_curl` | L: `[-1.0472, 0, 0, 1.1345, 0, 0, 0]` / R: `[1.0472, 0, 0, 1.1345, 0, 0, 0]` | Forward curl (J1 = ∓60°, J4 = +65°) |
| `left_arm` / `right_arm` | `diagonal_curl` | L: `[-0.7854, -0.4363, -0.4363, 1.2217, -0.1745, 0, 0]` / R: `[0.7854, 0.4363, 0.4363, 1.2217, 0.1745, 0, 0]` | Diagonal curl (mirrored) |
| `left_arm` / `right_arm` | `lateral_curl` | L: `[0, -0.8727, -1.3963, 1.2217, 0, 0, 0]` / R: `[0, 0.8727, 1.3963, 1.2217, 0, 0, 0]` | Lateral curl (mirrored) |

### 4.3 Pilz Cartesian Limits & Joint Scaling

- **`config/pilz_cartesian_limits.yaml`**: `max_trans_vel = 1.0 m/s`, `max_trans_acc = 2.25 m/s²`, `max_trans_dec = -5.0 m/s²`, `max_rot_vel = 1.57 rad/s`.
- **`config/joint_limits.yaml`**: `default_velocity_scaling_factor = 0.1`, `default_acceleration_scaling_factor = 0.1` (can be scaled up to `1.0` per motion request; runtime `max_velocity`/`max_acceleration` launch args cap the per-joint ceilings).

---

## 5. ROS 2 Interfaces

### 5.1 Exposed MoveIt Actions & Services (`move_group`)

| Kind | Name | Type | Description |
| --- | --- | --- | --- |
| Action | `/move_action` | `moveit_msgs/action/MoveGroup` | Plan & execute motion goals (named, joint, pose, constraints) |
| Action | `/execute_trajectory` | `moveit_msgs/action/ExecuteTrajectory` | Execute a pre-computed `RobotTrajectory` |
| Service | `/plan_kinematic_path` | `moveit_msgs/srv/GetMotionPlan` | Plan only (no execution) |
| Service | `/compute_cartesian_path` | `moveit_msgs/srv/GetCartesianPath` | Linear Cartesian waypoint path planning |
| Service | `/compute_ik` | `moveit_msgs/srv/GetPositionIK` | Inverse kinematics query |
| Service | `/compute_fk` | `moveit_msgs/srv/GetPositionFK` | Forward kinematics query |
| Service | `/apply_planning_scene` | `moveit_msgs/srv/ApplyPlanningScene` | Add/remove collision objects synchronously |
| Service | `/get_planning_scene` | `moveit_msgs/srv/GetPlanningScene` | Query current planning scene |
| Service | `/check_state_validity` | `moveit_msgs/srv/GetStateValidity` | Check joint limits & collision validity |

### 5.2 Downstream Controller Actions Consumed by MoveIt

| Action Name | Type | Joints |
| --- | --- | --- |
| `/left_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | `openarmx_left_joint1..7` |
| `/right_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | `openarmx_right_joint1..7` |
| `/left_gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | `openarmx_left_finger_joint1` |
| `/right_gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | `openarmx_right_finger_joint1` |

### 5.3 Key Topics

| Topic | Direction (from `move_group`) | Type | Purpose |
| --- | --- | --- | --- |
| `/robot_description` | Subscribed (`TRANSIENT_LOCAL`) | `std_msgs/msg/String` | Live URDF model from control stack |
| `/joint_states` | Subscribed | `sensor_msgs/msg/JointState` | Live joint feedback |
| `/planning_scene` | Subscribed | `moveit_msgs/msg/PlanningScene` | Incremental scene updates |
| `/monitored_planning_scene` | Published | `moveit_msgs/msg/PlanningScene` | Authoritative scene state for RViz/clients |
| `/display_planned_path` | Published | `moveit_msgs/msg/DisplayTrajectory` | Planned path visualization in RViz |

---

## 6. API Usage Examples

### 6.1 C++ (`MoveGroupInterface` — Named Pose, Joint Target & Pose Target)

```cpp
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("openarmx_moveit_example");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  moveit::planning_interface::MoveGroupInterface left_arm(node, "left_arm");
  left_arm.setMaxVelocityScalingFactor(0.3);
  left_arm.setMaxAccelerationScalingFactor(0.3);

  // 1) Move to SRDF named pose "hands_up"
  left_arm.setNamedTarget("hands_up");
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  if (left_arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
    left_arm.execute(plan);
  }

  // 2) Move to a joint-space target (7 joints in rad)
  left_arm.setJointValueTarget({0.0, -0.2, 0.0, 1.2, 0.0, 0.0, 0.0});
  left_arm.move();

  // 3) Return to "home"
  left_arm.setNamedTarget("home");
  left_arm.move();

  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return 0;
}
```

### 6.2 Python (`rclpy` — Direct `MoveGroup` / `GripperCommand` Action Client)

```python
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from control_msgs.action import GripperCommand

def main():
    rclpy.init()
    node = Node('openarmx_gripper_demo')
    client = ActionClient(node, GripperCommand, '/right_gripper_controller/gripper_cmd')
    client.wait_for_server(timeout_sec=5.0)

    goal = GripperCommand.Goal()
    goal.command.position = 0.044  # open (m); 0.0 = closed
    goal.command.max_effort = 0.0
    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future)
    handle = future.result()
    if handle and handle.accepted:
        res_future = handle.get_result_async()
        rclpy.spin_until_future_complete(node, res_future)
    node.destroy_node()
    rclpy.shutdown()
```

### 6.3 ROS 2 CLI Verification & Direct Action Calls

```bash
# Inspect active MoveIt & controller action servers
ros2 action list

# Open left gripper to 44 mm
ros2 action send_goal /left_gripper_controller/gripper_cmd \
  control_msgs/action/GripperCommand "{command: {position: 0.044, max_effort: 0.0}}"

# Query live start tolerance parameter on move_group
ros2 param get /move_group trajectory_execution.allowed_start_tolerance
```

---

## 7. Automated Tests

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --packages-select openarmx_bimanual_moveit_config
colcon test-result --verbose --test-result-base build/openarmx_bimanual_moveit_config
```

Included tests:
- `test/test_launch_limits.py`: verifies parameter bounds for `max_velocity`, `max_acceleration`, `csp_speed_limit`, `update_rate`, `allowed_start_tolerance`, and strict `robot_controller` validation.
- `test/test_controller_plugin_environment.py`: verifies the Humble MoveIt `2.5.10` `LD_PRELOAD` shim behavior.
- `test/startup_failure_probe.py`: verifies MoveIt startup cancels cleanly when `openarmx_controllers_ready` exits non-zero.

---

## License

Licensed under [CC BY-NC-SA 4.0](../LICENSE). Copyright (c) 2026 Chengdu Changshu Robotics Co., Ltd.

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
