# openarmx_forward_controller Technical Reference

English | [简体中文](REFERENCE_CN.md) | [Quick Start](README.md)

**Version**: `V6.1`

---

## 1. Package Overview & Directory Layout

- **Package**: `openarmx_forward_controller` (`V6.1`, Apache-2.0)
- **Exported `ros2_control` Plugin**: `openarmx_forward_controller/OpenArmXForwardCommandController` (`openarmx_forward_controller::ForwardController`, `libopenarmx_forward_controller.so`)
- **Executables**: `mit_trajectory_adapter`, `mit_trajectory_topic_adapter`, `legacy_position_splitter`, `legacy_gripper_relay.py`
- **Hardware Motors**: J1–J2 **OB04** (120 Nm peak), J3–J4 **OB03** (60 Nm peak), J5–J7 & J8 gripper **OB00** (14 Nm peak)

```text
openarmx_forward_controller/
├── CMakeLists.txt
├── package.xml
├── plugin.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── include/openarmx_forward_controller/
│   ├── command.hpp          # DOF=7, Input enum, Command struct, valid(), StreamOrder, fresh()
│   ├── controller.hpp       # ForwardController class & Settings struct
│   ├── dynamics.hpp         # ABI-compatible pImpl facade over openarmx_control_core::Dynamics
│   ├── feedforward.hpp      # FeedforwardLimiter (hard cap + slew rate + max_effort)
│   └── spline_limits.hpp    # Bernstein convex-hull bounds & boundary-derivative clamping
├── scripts/
│   └── legacy_gripper_relay.py
├── src/
│   ├── controller.cpp       # RT plugin implementation
│   ├── dynamics.cpp         # Delegates to openarmx_control_core::Dynamics (Pinocchio RNEA)
│   ├── legacy_adapter.cpp   # legacy_position_splitter
│   ├── trajectory_adapter.cpp       # mit_trajectory_adapter
│   └── trajectory_topic_adapter.cpp # mit_trajectory_topic_adapter
└── test/                    # CTest gtests, pytests, RT allocation probes, fake contract suites
```

---

## 2. Core Principles & Internal Mechanisms

### 2.1 Mode-Aware Hardware Interface Ownership

`ForwardController` accepts `control_mode` values `mit` (aliases `mit_pos`, `mit_full`), `csp`, and `speed` (alias `vel`):

| `control_mode` | Claimed Command Interfaces | Claimed State Interfaces |
| --- | --- | --- |
| `mit` | 35 total: `{joint}/{position, velocity, effort, kp, kd}` × 7 | `{joint}/position` × 7 (+ `torque_guard_{state,event}` on J1 if enabled) |
| `csp` | 7 total: `{joint}/position` × 7 | Same as above |
| `speed` | 7 total: `{joint}/velocity` × 7 | Same as above |

### 2.2 Bumpless Activation & Deactivation

- **On `on_activate()`**: Reads measured joint positions `q_meas`. In `mit`/`csp`, inspects the hardware's previous command interface value `prev_cmd_q`. If `prev_cmd_q` is finite, within `±0.15 rad` (`kMaxBumplessPosDeltaRad`) of `q_meas`, and inside URDF `[lower - 1e-3, upper + 1e-3]`, the controller seeds `q_` from clamped `prev_cmd_q` (preserving the gravity-sag holding offset). In `mit`, it also seeds `FeedforwardLimiter` from clamped `prev_cmd_tau`, zeros velocity, and writes configured `kp`/`kd`.
- **On `on_deactivate()`**: In `speed`, writes `0.0` velocity. In `mit`, zeros only the velocity command interface while leaving held `position`, `effort`, `kp`, and `kd` intact so the next controller (or hardware hold) takes over with zero end-effector drop.

### 2.3 Three-Channel Input Validation, `StreamOrder` & Watchdog

All three command subscriptions use `QoS(1).best_effort()` and write into a lock-free `realtime_tools::RealtimeBuffer<Command>`:

1. **`~/commands` (`Input::Simple`, `Float64MultiArray`)**:
   - 7 elements (`q` in MIT/CSP, `dq` in Speed), or 8 elements `[q1..q7, gripper_m]` when `legacy_gripper_enable == true` (MIT/CSP only; gripper clamped to `[0, 0.044]` m and forwarded non-RT on `~/legacy_gripper_command`).
   - Arm positions are clamped per-axis to URDF bounds; if `velocity_limit_enable`, step deltas are rate-limited by `±vmax[i] * dt`. When `q_only_derivatives == "difference"`, finite-difference `v` and `a` are derived (with `±amax[i] * dt` clamping if `acceleration_limit_enable`); default `"zero"` outputs `v = 0, a = 0` so MIT RNEA provides pure gravity compensation.
2. **`~/joint_reference` (`Input::Reference`, `JointReference7`)**:
   - Atomic `{position[7], velocity[7], acceleration[7]}` with `joint_names`, `source_stamp`, `sequence`, `active`, and `validity_timeout_s`.
   - Any out-of-range joint position or velocity/acceleration limit violation rejects the entire packet (checked on arrival AND re-checked every RT `update()` cycle so dynamic limit tightening takes effect immediately).
3. **`~/mit_full_commands` (`Input::Full`, `MitFullCommand7`)**:
   - Accepted in `mit` mode only. Supplies direct `{position, velocity, kp, kd, effort}`, **bypassing internal RNEA and `FeedforwardLimiter`** (still clamped by hardware `max_effort` and per-motor gain bounds: OB04/OB03 `kp ∈ [0, 5000]`, `kd ∈ [0, 100]`; OB00 `kp ∈ [0, 500]`, `kd ∈ [0, 5]`).

- **Per-Publisher Ordering (`StreamOrder`)**: Tracked per `(stream_id, RMW publisher_gid)` (capped at 64 entries, pruning stale entries `> 1.0 s`). Out-of-order `sequence <= last` or backward `stamp < last` packets are rejected unless the previous stream timed out (`arrival - last_arrival > last_timeout`) AND `stamp > last_stamp`.
- **Command Watchdog (`fresh()`)**: Effective TTL is `min(command_timeout_s, c.validity_timeout_s)`. Requires `active == true`, `arrival >= activation_`, `0 <= now - arrival <= ttl`, and for `Reference`/`Full` also `stamp > 0` and `-0.01 <= ros_now - stamp <= ttl`. On expiry, MIT/CSP hold the last `q_` with `v = 0, a = 0` (MIT reverts to configured `kp`/`kd` + gravity compensation); Speed outputs `0.0`.

### 2.4 Pinocchio RNEA & `FeedforwardLimiter` Chain (MIT Mode)

`openarmx_control_core::Dynamics` parses `robot_description` with Pinocchio (`buildModelFromXML`), validates finite non-negative link masses and positive semi-definite inertia tensors (`min_eigenvalue >= -1e-10`), preallocates `pinocchio::Data`, and warms RNEA during `on_configure()` so `update()` executes with **zero heap allocations**.

Per-joint torque output pipeline:

```text
Input::Full (external):  c.effort -> clamp(±max_effort[i]) -> seeds limiter previous[i]
Internal RNEA:           RNEA(q, v, a) * feedforward_scale
                           -> [if ff_limit] clamp(±ff_max[i])                  (ff_capped)
                           -> [if ff_slew]  prev + clamp(Δ, ±ff_rate[i]*dt)
                           -> [if ff_limit] re-clamp(±ff_max[i])               (ff_shaped; hard cap beats slew)
                           -> clamp(±max_effort[i])                            (written effort & previous[i])
```

### 2.5 Speed Mode Outer Loop

In `speed` mode:
- `velocity_law == "direct"` (default): outputs `v[i]` directly (`0.0` when watchdog expired).
- `velocity_law == "reference_plus_position_error"`: when fresh `JointReference7` is active, outputs `v[i] + speed_kout * (q_[i] - measured_q[i])`, clamped to `±vmax[i]` when `velocity_limit_enable == true`.

### 2.6 `TorqueGuard` Interlock & Atomic Dynamic Parameters

- When `torque_guard_enable == true`, `update()` reads `torque_guard_state` and treats `!isfinite(state) || (state >= 3 && state != 6)` (`STOPPING`, `HOLD`, `RECOVERY`, `LOCKED`) as blocked. While blocked (and on the exit cycle), it resets `q_ = prev_q_ = measured_q`, `prev_dq_ = 0`, resets `FeedforwardLimiter`, advances `activation_` and `guard_source_boundary_`, rejects callbacks, and discards pre-recovery timestamps.
- Runtime parameter changes via `set_parameters` / `set_parameters_atomically` are validated as an **atomic batch** on a copy of `Settings`; any invalid value rejects the entire update. `gravity` cannot be modified dynamically when `torque_guard_enable == true`.

### 2.7 `mit_trajectory_adapter` & Bernstein Spline Safety (`spline_limits.hpp`)

`mit_trajectory_adapter` implements `control_msgs/action/FollowJointTrajectory` for MIT mode by sampling official `joint_trajectory_controller::Trajectory` (`VARIABLE_DEGREE_SPLINE`: linear / cubic Hermite / quintic Hermite) at `control_rate` (default 250 Hz) and publishing `JointReference7` to FPC:

1. **Start-State Bound Tolerance (`start_state_bound_tolerance`, default `0.2°`, max `0.5°`)**: Permits slight encoder drift at the start and a monotonic same-side recovery prefix (`1e-6 rad` roundoff tolerance) while requiring the final waypoint to be strictly inside URDF limits.
2. **Bernstein Convex-Hull Boundary Overshoot Flattening (`clamp_segment_boundary_derivatives`)**: Converts each cubic/quintic segment to Bernstein form and subdivides recursively (`depth = 8`, `tol = 1e-10`). If a boundary-grazing spline bulges out of URDF limits by `<= 5e-3 rad`, it progressively zeros endpoint accelerations (`a0 = a1 = 0`), then outward endpoint velocities, then both velocities (up to 3 passes), guaranteeing the continuous curve stays strictly inside `[lower, upper]`.
3. **Opt-in Uniform Bernstein Retiming (`trajectory_retime_enable`, default `false`)**: Computes exact Bernstein derivative bounds (`v_bound`, `a_bound`) and uniformly stretches segment durations by `factor = max(1, v_bound/vmax, sqrt(a_bound/amax))` (rejects with `INVALID_GOAL` if stretched duration exceeds `1.2 * T + 0.25 s`).
4. **Runtime Supervision**: Aborts active goals if FPC `~/state` goes stale (`> 0.15 s`) or stops tracking `Input::Reference`, if `/joint_states` exceeds `joint_state_timeout_s`, if `safety_alert` latches `MOTION_PAUSED`/`FAULT_LATCHED`, or (when `torque_guard_enable == true`) if `torque_guard_status` leaves `{NORMAL, PENDING, READY}` or becomes stale.

### 2.8 Companion Nodes

- **`mit_trajectory_topic_adapter`**: Bridges `{arm}_joint_trajectory_controller/joint_trajectory` topic to `{arm}_joint_trajectory_controller/follow_joint_trajectory` action, keeping only the latest `pending_trajectory_` during preemption.
- **`legacy_gripper_relay.py`**: Non-RT 100 Hz MultiThreaded relay for 8-element `~/legacy_gripper_command` and gripper alias topics. In `backend:="topic"` mode (default), forwards to `{side}_{target_topic_suffix}/commands` and optionally hosts an external `GripperCommand` action server (`{side}_gripper_controller/gripper_cmd`) with stall detection (`stall_velocity_threshold`, `stall_timeout`). In `backend:="action"` mode, forwards to an external `GripperCommand` action server with rate limiting and deadband.
- **`legacy_position_splitter`**: Opt-in node splitting 8-element `legacy/{left,right}/commands` into 7-element arm + 1-element gripper commands.

---

## 3. Complete Parameter Tables

### 3.1 `OpenArmXForwardCommandController` Plugin

| Parameter | Type | Default | Dynamic | Constraints / Meaning |
| --- | --- | --- | --- | --- |
| `joints` | `string[]` | `{}` | No | Exactly 7 distinct joint names (J1–J7) |
| `control_mode` | `string` | `"mit"` | No | `mit` (`mit_pos`/`mit_full`), `csp`, `speed` (`vel`) |
| `robot_description` | `string` | `""` | No | URDF XML for Pinocchio RNEA & joint bounds |
| `velocity_law` | `string` | `"direct"` | No | `direct` \| `reference_plus_position_error` (Speed) |
| `q_only_derivatives` | `string` | `"zero"` | No | `zero` \| `difference` (`~/commands` derivative mode) |
| `legacy_gripper_enable` | `bool` | `false` | No | Accept 8-elem `[q1..q7, gripper_m]` (MIT/CSP only) |
| `torque_guard_enable` | `bool` | `false` | No | Claim `torque_guard_{state,event}` & enforce interlock |
| `max_effort` | `double[7]` | `[120, 120, 60, 60, 14, 14, 14]` | No | Final hard torque clamp (Nm, finite `> 0`) |
| `rnea_enable` | `bool` | `true` | Yes | Enable Pinocchio RNEA feedforward in MIT mode |
| `feedforward_scale` | `double` | `0.8` | Yes | RNEA multiplier, `[0.0, 2.0]` |
| `feedforward_effort_limit_enable` | `bool` | `true` | Yes | Enable internal feedforward hard amplitude cap |
| `feedforward_slew_rate_enable` | `bool` | `true` | Yes | Enable internal feedforward slew-rate limiter |
| `feedforward_effort_limit` | `double[7]` | `[20, 20, 7, 7, 2, 2, 2]` | Yes | Internal feedforward amplitude cap (Nm) |
| `feedforward_slew_rate` | `double[7]` | `[8, 8, 4, 4, 2, 2, 2]` | Yes | Internal feedforward slew rate (Nm/s) |
| `command_timeout_s` | `double` | `0.1` | Yes | Command watchdog TTL, `(0.0, 1.0]` s |
| `speed_kout` | `double` | `5.0` | Yes | Speed outer-loop position gain (`s^-1`, `[0, 100]`) |
| `gravity` | `double[3]` | `[0.0, 0.0, -9.81]` | Yes* | Model-frame gravity vector (`m/s²`); *locked if `torque_guard_enable` |
| `velocity_limit_enable` | `bool` | `true` | Yes | Enforce `max_velocity` |
| `acceleration_limit_enable` | `bool` | `false` | Yes | Enforce `max_acceleration` |
| `max_velocity` | `double[7]` | `[4.5, 4.5, 6.0, 6.0, 9.9, 9.9, 9.9]` | Yes | Velocity limits (rad/s) |
| `max_acceleration` | `double[7]` | `[2.0, 2.0, 2.0, 2.0, 3.0, 3.5, 3.5]` | Yes | Acceleration limits (rad/s²) |
| `kp_joint1`..`kp_joint4` | `double` | `150.0` each | Yes | MIT Kp for J1–J4 (OB04/OB03), `[0, 5000]` |
| `kp_joint5`..`kp_joint7` | `double` | `50.0` each | Yes | MIT Kp for J5–J7 (OB00), `[0, 500]` |
| `kd_joint1`, `kd_joint2`, `kd_joint4` | `double` | `15.0` each | Yes | MIT Kd for J1, J2, J4, `[0, 100]` |
| `kd_joint3` | `double` | `20.0` | Yes | MIT Kd for J3, `[0, 100]` |
| `kd_joint5`..`kd_joint7` | `double` | `2.5` each | Yes | MIT Kd for J5–J7, `[0, 5]` |

### 3.2 `mit_trajectory_adapter`

| Parameter | Type | Default | Constraints / Meaning |
| --- | --- | --- | --- |
| `arm` | `string` | `"left"` | `left` \| `right` |
| `torque_guard_enable` | `bool` | `false` | Subscribe to `torque_guard_status` & enforce gating |
| `control_rate` | `double` | `250.0` | Trajectory sampling rate (Hz), `[60, 250]` |
| `joint_state_timeout_s` | `double` | `0.05` | Max `/joint_states` age (s), `(0, 0.2]` |
| `start_state_bound_tolerance` | `double` | `0.0034906585` (`0.2°`) | Read-only start-state URDF tolerance (rad), `[0, 0.5°]` |
| `max_velocity` | `double[7]` | `[0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5]` | Waypoint & sample velocity limit (rad/s) |
| `max_acceleration` | `double[7]` | `[2.0, 2.0, 2.0, 2.0, 3.0, 3.5, 3.5]` | Waypoint & sample acceleration limit (rad/s²) |
| `acceleration_limit_enable` | `bool` | `false` | Enforce `max_acceleration` |
| `trajectory_retime_enable` | `bool` | `false` | Opt-in uniform Bernstein derivative retiming |
| `executor_controller` | `string` | `"{arm}_forward_position_controller"` | Downstream FPC node name |
| `action_name` | `string` | `"{arm}_joint_trajectory_controller/follow_joint_trajectory"` | Action server name |

### 3.3 `legacy_gripper_relay.py`

| Parameter | Type | Default | Meaning |
| --- | --- | --- | --- |
| `backend` | `string` | `"topic"` | `topic` \| `action` |
| `command_timeout_s` | `double` | `0.1` | Command expiry timeout (s) |
| `action_min_interval_s` | `double` | `0.04` | Action-backend minimum send interval (s) |
| `action_deadband_m` | `double` | `0.0005` | Action-backend position deadband (m) |
| `cancel_timeout_s` / `pending_timeout_s` | `double` | `0.25` / `1.0` | Action-backend cancel / RPC timeout (s) |
| `action_server_enable` | `bool` | `true` | Host `GripperCommand` action server in `topic` mode |
| `goal_tolerance` | `double` | `0.001` | Action server reach tolerance (m) |
| `stall_velocity_threshold` / `stall_timeout` | `double` | `0.0001` / `1.0` | Stall detection thresholds (m/s, s) |
| `action_max_duration_s` | `double` | `5.0` | Max action execution time (s) |
| `arm_selection` | `string` | `"both"` | `both` \| `left` \| `right` |
| `target_topic_suffix` | `string` | `"gripper_controller"` | `gripper_controller` \| `gripper_forward_position_controller` |

---

## 4. ROS 2 Interfaces & Telemetry Schema

### 4.1 `OpenArmXForwardCommandController`

| Interface | Kind | Type | Notes |
| --- | --- | --- | --- |
| `~/commands` | Sub | `std_msgs/msg/Float64MultiArray` | 7-elem arm (`q` or `dq`), or 8-elem with gripper |
| `~/joint_reference` | Sub | `openarmx_interfaces/msg/JointReference7` | Atomic `{q, dq, ddq}` + sequence/stamp/TTL |
| `~/mit_full_commands` | Sub | `openarmx_interfaces/msg/MitFullCommand7` | MIT-only direct `{q, dq, kp, kd, effort}` |
| `~/state` | Pub (50 Hz) | `std_msgs/msg/Float64MultiArray` | 96-float schema v1 diagnostic frame (below) |
| `~/legacy_gripper_command` | Pub | `std_msgs/msg/Float64MultiArray` | 3-elem `[target_m, rx_steady_s, validity_s]` |

**96-Float `~/state` Schema (`schema = 1`)**:

| Indices | Content |
| --- | --- |
| `0..7` | `schema(1)`, `mode(0=MIT,1=CSP,2=Speed)`, `fresh(0/1)`, `input_type(0..3)`, `sequence`, `arrival_age_s`, `rejected_count`, `feedforward_scale` |
| `8..35` | `q_[0..6]`, `v[0..6]`, `a[0..6]`, pre-limiter `tau[0..6]` |
| `36..56` | `measured_q[0..6]`, written `kp[0..6]`, written `kd[0..6]` |
| `57..63` | `tau_source(0=off,1=Full,2=RNEA)`, `dt`, `clipped_axes_count`, `c.stamp`, `ros_time_s`, `update_steady_s`, `arrival_steady_s` |
| `64..79` | post-limiter written `effort[0..6]`, `0`, commanded `velocity[0..6]`, `0` |
| `80..95` | `ff_capped[0..6]`, `ff_shaped[0..6]`, `ff_limit_enable`, `ff_slew_enable` |

### 4.2 Adapters & Relays

| Node | Interface | Kind | Type |
| --- | --- | --- | --- |
| `mit_trajectory_adapter` | `{action_name}` | Action Server | `control_msgs/action/FollowJointTrajectory` |
| `mit_trajectory_adapter` | `{executor_controller}/joint_reference` | Pub (250 Hz) | `openarmx_interfaces/msg/JointReference7` |
| `mit_trajectory_topic_adapter` | `{arm}_joint_trajectory_controller/joint_trajectory` | Sub | `trajectory_msgs/msg/JointTrajectory` |
| `legacy_gripper_relay.py` | `{side}_gripper_controller/gripper_cmd` | Action Server (`topic`) / Client (`action`) | `control_msgs/action/GripperCommand` |
| `legacy_gripper_relay.py` | `{side}_gripper_controller/legacy_relay_state` | Pub (100 Hz) | `std_msgs/msg/Float64MultiArray` (4-elem) |
| `legacy_position_splitter` | `legacy/{left,right}/commands` | Sub | `std_msgs/msg/Float64MultiArray` (8-elem) |

---

## 5. CLI & Runtime Examples

```bash
# 1. Atomically update MIT stiffness & damping on right arm
ros2 param set /right_forward_position_controller kp_joint1 120.0
ros2 param set /right_forward_position_controller feedforward_scale 0.85

# 2. Stream a JointReference7 frame
ros2 topic pub --once /right_forward_position_controller/joint_reference \
  openarmx_interfaces/msg/JointReference7 \
  "{joint_names: ['openarmx_right_joint1','openarmx_right_joint2','openarmx_right_joint3','openarmx_right_joint4','openarmx_right_joint5','openarmx_right_joint6','openarmx_right_joint7'], sequence: 1, active: true, validity_timeout_s: 0.1, position: [0.0,0.0,0.0,0.3,0.0,0.0,0.0], velocity: [0,0,0,0,0,0,0], acceleration: [0,0,0,0,0,0,0]}"

# 3. Inspect 96-float RT telemetry
ros2 topic echo --once /right_forward_position_controller/state
```

---

## 6. Build & Automated Tests

```bash
colcon build --packages-select openarmx_forward_controller \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarmx_forward_controller --output-on-failure
```

| Test Target / Script | Coverage |
| --- | --- |
| `test_command` (gtest / CTest) | `Command` validation, OB04/OB03/OB00 gain bounds, `StreamOrder`, `fresh()` |
| `test_feedforward` (gtest / CTest) | `FeedforwardLimiter` cap/slew priority & external bypass |
| `test_spline_limits` (gtest / CTest) | Bernstein position/derivative bounds & boundary-derivative clamping |
| `test_legacy_gripper_relay.py` (pytest / CTest) | Relay topic/action state machine, deadband, stall & timeouts |
| `update_probe` & `dynamics_probe` | Zero-heap-allocation verification (`EIGEN_RUNTIME_NO_MALLOC`) |
| `test/run_fake_suite.py` & `run_compatibility_suite.py` | End-to-end GenericSystem Fake & MoveIt2 compatibility contracts |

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
