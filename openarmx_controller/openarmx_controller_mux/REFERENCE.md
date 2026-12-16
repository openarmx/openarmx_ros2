# openarmx_controller_mux Technical Reference

English | [简体中文](REFERENCE_CN.md) | [Quick Start](README.md)

**Version**: `V6.1`

---

## 1. Package Overview & Directory Layout

- **Package**: `openarmx_controller_mux` (`V6.1`, Apache-2.0)
- **Executable**: `controller_mux_node` (installed to `lib/openarmx_controller_mux/controller_mux_node`; ROS node name `"openarmx_controller_mux"`, 4-thread `MultiThreadedExecutor`)
- **Internal Library**: `openarmx_controller_mux_lib` (`STATIC`, links `rclcpp`, `rclcpp_action`, `controller_manager_msgs`, `control_msgs`, `openarmx_interfaces`, `tf2_ros`)

```text
openarmx_controller_mux/
├── CMakeLists.txt
├── package.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── include/openarmx_controller_mux/
│   ├── controller_mux_node.hpp   # ROS 2 node, 4 callback groups, observer/replay/action relays
│   └── mux_state_machine.hpp     # Pure C++ arbitration state machine
├── src/
│   ├── controller_mux_node.cpp   # Switch worker, desync resync, readiness barrier, TF2 standby pose
│   └── main.cpp                  # 4-thread MultiThreadedExecutor entrypoint
└── test/
    └── test_mux_state_machine.cpp  # 3 GTest suites
```

---

## 2. Core Principles & Mechanisms

### 2.1 Four-Channel Per-Arm Mapping Across Hardware Modes

`MuxStateMachine` manages four logical channels per arm (`FORWARD_RT`, `CARTESIAN_RT`, `JOINT_TRAJ`, `CARTESIAN_TRAJ`):

| Logical Channel | `mit` Backend Controller | `csp` Backend Controller | `speed` Backend Controller |
| --- | --- | --- | --- |
| `FORWARD_RT` | `<arm>_forward_position_controller` | `<arm>_forward_position_controller` | `<arm>_forward_position_controller` |
| `CARTESIAN_RT` | `<arm>_cartesian_controller` | `<arm>_cartesian_controller` | `<arm>_cartesian_controller` |
| `JOINT_TRAJ` | `<arm>_mit_joint_trajectory_controller` (isolated FPC) | `<arm>_jtc_backend` (JTC / Guarded JTC) | *(unsupported → `REJECT_UNSUPPORTED`)* |
| `CARTESIAN_TRAJ` | `<arm>_mit_cartesian_trajectory_controller` (isolated FPC) | `<arm>_cartesian_trajectory_controller` | *(unsupported → `REJECT_UNSUPPORTED`)* |

> Why MIT uses two isolated FPC instances for `JOINT_TRAJ` and `CARTESIAN_TRAJ`: separating trajectory channels from `forward_position_controller` guarantees that stray RT `~/commands` or VR streams can never bleed into an active trajectory execution, and allows clean `controller_manager` lifecycle transitions.

### 2.2 Zero-Proxy RT Fast Path & Strict Non-Preemption

- **Zero-Proxy Fast Path**: Passive observer subscriptions use `BEST_EFFORT` QoS (hearing both `BEST_EFFORT` and `RELIABLE` publishers) with `ignore_local_publications = true`. When the target RT controller is already active (`READY_DIRECT`), the observer updates `last_activity_` and returns immediately — messages travel directly from the sender to the active RT controller with **zero proxy latency**.
- **Strict Non-Preemption**:
  - While an Action goal is executing (`action_busy_ == true`), **all** competing RT triggers and Action goals are rejected (`REJECT_BUSY`) until the Action exits (guaranteed on every exit path via RAII `ScopeExit`).
  - While another RT stream was active within `idle_release_s` (default `0.30 s`), competing channels are rejected (`REJECT_BUSY`).
  - Same-channel RT messages arriving mid-switch (`ALREADY_SWITCHING_SAME`) refresh the cached replay message without incrementing `rejected_count`.

### 2.3 Atomic `STRICT` Switch, Desync Self-Healing, Readiness Barrier & Replay

To prevent executor deadlocks, the node isolates callbacks into 4 mutually exclusive/reentrant callback groups (`service_cb_group_`, `monitor_cb_group_`, `observer_cb_group_`, `action_cb_group_`) and executes switches on a managed worker thread:

1. **Atomic Switch**: Calls `<controller_manager>/switch_controller` with `strictness = STRICT`, `activate_asap = true`, `timeout = switch_timeout_s`.
2. **Desync Self-Healing**: If `switch_controller` returns `ok == false` (for instance, after a `TorqueGuard` deactivation or manual CLI `ros2 control switch_controllers`), queries `<controller_manager>/list_controllers`, filters active managed controllers for this arm, synchronizes `deactivate_controllers` / `activate_controllers`, and retries once.
3. **Readiness Barrier**: Waits on `ready_cv_` (bounded by `readiness_wait_ms = 40 ms`, with non-fatal `8 ms` fallback) for fresh telemetry ticks from the newly activated controller (`1` tick for RT triggers & CSP JTC; `2` ticks for MIT JTC, CSP/MIT CTC actions, and raw CTC topic trigger).
4. **Single-Shot Replay**: Once ready, publishes the latest cached RT trigger message once on a `RELIABLE` replay publisher (`ignore_local_publications = true` prevents self-retriggering), guaranteeing single-shot commands are never lost across a switch.

### 2.4 Plan A Zero-Drop Bumpless Handoff

Zero-drop switching is achieved jointly by `controller_mux_node` and the controller plugins (`OpenArmXForwardCommandController` & `OpenArmXCartesianController`):
- The atomic `STRICT` switch swaps outgoing and incoming controllers within a single 250 Hz RT cycle.
- Outgoing controller's `on_deactivate()` zeros velocity only while preserving held `position`, `effort`, `kp`, and `kd` in `command_interfaces_`.
- Incoming controller's `on_activate()` inherits `prev_cmd_q` (within `±0.15 rad` of measured `q`) and `prev_cmd_tau`, resulting in `< 1 mm` end-effector drop even in high-gravity postures like `Hands Up` across MIT, CSP, and Speed.

### 2.5 Standby TF2 `current_pose` Publisher

While `cartesian_controller` is inactive and not switching, a 50 Hz (20 ms) timer looks up TF2 `base_frame -> tip_frame` and publishes `<cartesian_controller>/current_pose` (`PoseStamped`). VR / teleop clients that wait for an initial pose before streaming `target_pose` therefore never deadlock.

---

## 3. Complete ROS 2 Parameter Table

| Parameter | Type | Default | Meaning |
| --- | --- | --- | --- |
| `arm` | `string` | `"left"` | `"left"` or `"right"` |
| `control_mode` | `string` | `"mit"` | `"mit"` (`mit_pos`/`mit_full`), `"csp"`, `"speed"` (`vel`) |
| `controller_manager` | `string` | `"controller_manager"` | Controller manager node prefix |
| `base_frame` | `string` | `"openarmx_body_link0"` | TF2 base frame for standby pose |
| `tip_frame` | `string` | `"openarmx_<arm>_link7_pico"` | TF2 tip frame for standby pose |
| `forward_controller` | `string` | `"<arm>_forward_position_controller"` | Channel 1 (Joint RT) controller |
| `cartesian_controller` | `string` | `"<arm>_cartesian_controller"` | Channel 2 (Cartesian RT) controller |
| `joint_trajectory_backend_controller` | `string` | CSP: `"<arm>_jtc_backend"`; MIT: `"<arm>_mit_joint_trajectory_controller"`; Speed: `""` | Channel 3 (Joint Trajectory) controller |
| `cartesian_trajectory_backend_controller` | `string` | CSP: `"<arm>_cartesian_trajectory_controller"`; MIT: `"<arm>_mit_cartesian_trajectory_controller"`; Speed: `""` | Channel 4 (Cartesian Trajectory) controller |
| `initial_active_controller` | `string` | `<forward_controller>` | Assumed initial active controller |
| `joint_trajectory_public_action` | `string` | Speed: `""`; else `"<arm>_joint_trajectory_controller/follow_joint_trajectory"` | Public relayed `FollowJointTrajectory` action |
| `joint_trajectory_backend_action` | `string` | CSP: `"<jtc_backend>/follow_joint_trajectory"`; MIT: `"<arm>_mit_trajectory_backend/follow_joint_trajectory"`; Speed: `""` | Backend `FollowJointTrajectory` action |
| `cartesian_trajectory_public_action` | `string` | Speed: `""`; else `"<arm>_joint_trajectory_controller/follow_cartesian_trajectory"` | Public relayed `FollowCartesianTrajectory` action |
| `cartesian_trajectory_backend_action` | `string` | CSP: `"<arm>_ctc_action_backend/follow_cartesian_trajectory"`; MIT: `"<arm>_mit_ctc_backend/follow_cartesian_trajectory"`; Speed: `""` | Backend `FollowCartesianTrajectory` action |
| `idle_release_s` | `double` | `0.30` | RT idle ownership release timeout (s, `[0.02, 10.0]`) |
| `switch_timeout_s` | `double` | `1.0` | `switch_controller` RPC timeout (s, `[0.05, 10.0]`) |
| `readiness_wait_ms` | `int` | `40` | Max readiness barrier wait (ms, `[4, 500]`) |
| `enable_raw_ctc_topic_trigger` | `bool` | `true` in CSP, `false` otherwise | Observe & replay raw `<ctc_backend>/cartesian_reference` |

---

## 4. Complete ROS 2 Interfaces & Status JSON Schema

### 4.1 Services & Actions

| Interface | Kind | Type |
| --- | --- | --- |
| `<controller_manager>/switch_controller` | Service Client | `controller_manager_msgs/srv/SwitchController` |
| `<controller_manager>/list_controllers` | Service Client | `controller_manager_msgs/srv/ListControllers` |
| `<joint_trajectory_public_action>` ↔ `<joint_trajectory_backend_action>` | Action Server ↔ Client | `control_msgs/action/FollowJointTrajectory` |
| `<cartesian_trajectory_public_action>` ↔ `<cartesian_trajectory_backend_action>` | Action Server ↔ Client | `openarmx_interfaces/action/FollowCartesianTrajectory` |

### 4.2 Topics (Observers, Replay, Monitors & Telemetry)

| Topic | Kind | Type | Purpose |
| --- | --- | --- | --- |
| `<forward_controller>/{commands, joint_reference, mit_full_commands}` | Sub (`BEST_EFFORT`) + Pub (`RELIABLE`) | `Float64MultiArray` / `JointReference7` / `MitFullCommand7` | Channel 1 RT observer & single-shot replay |
| `<cartesian_controller>/{target_pose, target_twist, target_wrench}` | Sub (`BEST_EFFORT`) + Pub (`RELIABLE`) | `PoseStamped` / `TwistStamped` / `WrenchStamped` | Channel 2 RT observer & single-shot replay |
| `<ctc_backend>/cartesian_reference` | Sub + Pub *(when `enable_raw_ctc_topic_trigger`)* | `trajectory_msgs/msg/MultiDOFJointTrajectory` | Raw CSP Cartesian trajectory trigger & replay |
| `<forward_controller>/state`, `<cartesian_controller>/diagnostics`, `<jtc/ctc_backend>/{state,controller_state}` | Sub (`BEST_EFFORT`) | `Float64MultiArray` / `JointTrajectoryControllerState` | Readiness barrier monitors |
| `<cartesian_controller>/current_pose` | Pub (50 Hz when standby) | `geometry_msgs/msg/PoseStamped` | Standby TF2 TCP pose feed |
| `<arm>_controller_mux/status` | Pub (10 Hz + transitions, `TRANSIENT_LOCAL`) | `std_msgs/msg/String` | JSON telemetry (schema below) |

**Status JSON Schema (`<arm>_controller_mux/status`)**:

```json
{
  "arm": "left",
  "control_mode": "mit",
  "active_controller": "left_forward_position_controller",
  "owner_channel": "idle",
  "busy": false,
  "action_busy": false,
  "switching": false,
  "switch_count": 0,
  "last_switch_ms": 0.00,
  "max_switch_ms": 0.00,
  "rejected_count": 0,
  "last_reject_reason": ""
}
```

`owner_channel` takes values `"idle"`, `"forward_rt"`, `"cartesian_rt"`, `"joint_trajectory"`, or `"cartesian_trajectory"`.

---

## 5. Build & Automated Tests

```bash
colcon build --packages-select openarmx_controller_mux \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarmx_controller_mux --output-on-failure
```

`test/test_mux_state_machine.cpp` verifies CSP 4-channel switching & strict non-preemption, MIT isolated trajectory controller switching, and Speed mode rejection of trajectory channels.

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
