# openarmx_hardware Technical Reference

English | [简体中文](REFERENCE_CN.md) | [Overview](README.md)

**Version**: `V6.1`

---

## 1. Package Metadata, Exported Plugins & Directory Layout

- **Package**: `openarmx_hardware` (`V6.1`, `CC-BY-NC-SA-4.0`)
- **Exported `hardware_interface::SystemInterface` Plugins (`openarmx_hardware.xml`)**:
  1. `openarmx_hardware/ArmHardware` (`openarmx_hardware::ArmHardware`)
  2. `openarmx_hardware/GripperHardware` (`openarmx_hardware::GripperHardware`)
  3. `openarmx_hardware/TorqueGuardTestSystem` (`openarmx_hardware::TorqueGuardTestSystem`)
- **Installed Executable**: `lib/openarmx_hardware/openarmx_motor_parameter_service`
- **Actuator Mapping**: J1–J2 **OB04** (120 Nm / 90 A), J3–J4 **OB03** (60 Nm / 43 A), J5–J7 & J8 **OB00** (14 Nm / 16 A)

```text
openarmx_hardware/
├── CMakeLists.txt / package.xml / openarmx_hardware.xml / LICENSE
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── docs/                          # Low-level trace & epoch engineering notes
├── include/openarmx_hardware/
│   ├── adaptive_grasp.hpp         # Gripper stall-relief state machine
│   ├── arm_hardware.hpp           # 7-DOF ArmHardware SystemInterface
│   ├── can_bus_scheduler.hpp      # Process-wide 2-layer 250 Hz CAN scheduler
│   ├── gripper_hardware.hpp       # 1-DOF J8 GripperHardware SystemInterface
│   ├── motor_fault_hold.hpp       # Cross-arm fault pause & bounded hold
│   ├── motor_health.hpp           # Per-motor health classification
│   ├── startup_handshake.hpp      # 150 ms activation handshake logic
│   └── torque_guard_runtime.hpp   # RT TorqueGuard hardware runtime & MIT bounding
├── src/                           # Plugin, runtime, and parameter service implementations
└── test/                          # 6 CTest targets + fake fault-pause verification script
```

---

## 2. Core Architecture & Mechanisms

### 2.1 `CanBusScheduler` Two-Layer 250 Hz Arbitration (`can_bus_scheduler.cpp`)

- Singleton registry (`CanBusScheduler::instance()`) keyed by `can_interface` holding `std::weak_ptr<CanBusChannel>`, ensuring at most one `OpenArmX` SocketCAN instance per physical bus and rejecting CAN 2.0 / CAN-FD mismatches.
- **Layer 1 (Priority 0)**: `ArmHardware` (J1–J7, IDs `1..7`) calls `begin_arm_tick(now_ns)` every 4 ms and sends via non-blocking `try_send_arm_frame()`.
- **Layer 2 (Tail-Slot Quota)**: End-effectors (`GripperHardware`, J8, or multi-motor hands) register with CAN-ID collision checks, `bus_divider ∈ [1, 50]` (default `5` → 50 Hz), and staggered `phase_offset`. Tail-slot budget `max_tail_frames_per_tick` is `1` on CAN 2.0 (`8 TX + 8 RX = 16 × 150 µs / 4000 µs = 60.0% ≤ 65%`) and `4` on CAN-FD. Round-robin (`rr_cursor_`) arbitrates competing Layer-2 devices, deferring automatically (`DeferredArmFault`) whenever Layer 1 encountered a TX failure.
- **Targeted Lifecycle Helpers**: `refresh_motor()`, `disable_motor()`, and `send_blocking_frame()` address a single motor ID so arm and gripper lifecycles never disturb co-bus peers.

### 2.2 `ArmHardware` (`arm_hardware.cpp`)

- **Strict 7-DOF Boundary**: Requires `info.joints.size() == 7` with no `finger`/`gripper` names; direction multiplier is `-1.0` for all 7 joints.
- **Control Modes**:
  - `mit` (default): 5-field motion control (`q, v, tau, kp, kd`); finite controller command-interface `kp`/`kd` values override hardware node parameters, while `NaN` falls back to `kp_jointN`/`kd_jointN`.
  - `csp`: `RUN_MODE = 5`, `LIMIT_SPD`, writes `LOC_REF`.
  - `speed`: `RUN_MODE = 2`, `ACC_RAD`, writes `SPD_REF` using `speed_velocity_law` (`0`: P-only `kout*(q_cmd-q)`, `1`: P+vel FF, `2`: direct `v_cmd`), clamped to `min(speed_mode_limit, motor vMax)`.
- **Startup Handshake (`on_configure` + `on_activate`)**:
  1. Establishes an empty-queue `ReceiveEpoch` (`<= 250 ms` or `torque_guard_feedback_timeout_s`), refreshes J1–J7, confirms zero faults, and disables J1–J7.
  2. In `csp`/`speed`, reads and validates preserved `LIMIT_CUR` in amperes (`<= 90/43/16 A`; never overwritten), then writes `RUN_MODE` and `LIMIT_SPD`/`ACC_RAD`.
  3. On `on_activate()`, verifies fresh states, zero faults, and (when `torque_guard_enable == true`) URDF position bounds (`±0.001 rad`), pre-seeds `LOC_REF`/`SPD_REF=0`/MIT hold, then executes the 150 ms `startup_handshake()` (batch-enable once, stream hold packets, require fresh `pattern == 2` with zero faults; disables J1–J7 on failure).
- **Inactive Write Protection & Catch-Up Pacing**: `write()` exits cleanly with zero CAN TX whenever `health_expected_active_` is `false`; enforces minimum cycle TX spacing (`1.3 ms` MIT, `2.2 ms` CSP/Speed) against AF_CAN burst catch-ups.
- **State Validation**: `validate_motor_state()` rejects non-finite values, out-of-range states, simultaneous `>= 99.5%` `vMax & tMax` spikes, and single-step jumps exceeding `max(0.25, vMax * min(dt, 0.2) * 4 + 0.05)`.
- **`MotorFaultHold` & Single-Motor Recovery**: Any non-blocking TX failure or active motor fault/non-running `pattern != 2`/feedback age `> 500 ms` latches first-cause pause in process/namespace-shared `FaultPauseGroup`, inhibits the faulted axis, deactivates motion controllers via `controller_manager`, and holds healthy axes with bounded `StopReference` + Pinocchio RNEA (`output_limit = [108,108,54,54,12.6,12.6,12.6]`, `ff_limit = [20,20,7,7,2,2,2]`). `~/recover_motor` (`CLEAR_AND_ENABLE`, `operator_confirmed=true`) runs a non-blocking 6-phase state machine inside `read()` requiring **3 consecutive clean `pattern==2` frames**; `REARM_CONTROL` reactivates paused controllers once all arms are healthy and `TorqueGuard` is not `LOCKED`.
- **`TorqueGuardRuntime`**: Supports `mit`/`csp` (rejects `speed`). Feeds `GuardSample` in `read()`; when `blocked()`, overrides outputs in `write()` with bounded `StopReference` + RNEA + MIT total-torque projection (reserving up to `output_max/3` each for RNEA and damping, projecting `q` into remaining excursion budget intersected with URDF limits). Exports `<joint1>/torque_guard_state` and `<joint1>/torque_guard_event`.

### 2.3 `GripperHardware` & `AdaptiveGrasp` (`gripper_hardware.cpp`, `adaptive_grasp.hpp`)

- Strictly 1-DOF J8 `OB00` (`motor_id ∈ [1, 127]`, default `8`), mapping `[0.0, 0.044] m` ↔ `[0.0, 1.0472] rad`.
- Supports `shared_can` (default, `0 us` RX wait, Layer-2 tail slot) and `standalone_can` (`500 us` RX wait, self-advancing tick). Modes: `mit` (default: `Kp=50, Kd=2.5`) or explicit `csp` (verifies `LIMIT_CUR`, writes `LIMIT_SPD`, pre-seeds `LOC_REF`). Rejects `speed`.
- **`AdaptiveGrasp`**: Clamps commanded position to `[0.0005, 0.0435]` m. During closing, if `measured - requested > 0.005 m` with `|measured - observed| < 0.0005 m` per `0.01 s` window sustained for `0.1 s`, locks effective target at `measured` until `requested > locked + 0.003 m`. Opening requests never lock; stale feedback (`>= 100 ms`) clears the stability window without locking.

### 2.4 `TorqueGuardTestSystem` (`torque_guard_test_system.cpp`)

Refuses `on_init()` unless `OPENARMX_GUARD_TESTING=1` AND `ROS_DOMAIN_ID` is non-zero. Never opens CAN sockets; runs production `TorqueGuardRuntime` with kinematic integration (`±0.5 rad/s`) and test topics `~/test_feedback` (8 floats), `~/test_motor_state` (2 floats), and `~/test_sent_command` (35 floats at 50 Hz).

---

## 3. Complete Parameter Tables

### 3.1 URDF `<ros2_control><hardware><param>` Tags

**`ArmHardware`**:
| Tag | Default | Description |
| --- | --- | --- |
| `can_interface` / `can_fd` | `"can1"` / `"false"` | SocketCAN interface & CAN-FD flag |
| `arm_prefix` / `node_namespace` | `""` / `""` | Prefix (`left_`/`right_` required for TorqueGuard) & optional namespace |
| `control_mode` | `"mit"` | `"mit"`, `"csp"`, or `"speed"` |
| `csp_speed_limit` / `speed_mode_limit` | `0.5` / `0.5` | Velocity caps (rad/s, `> 0`) |
| `speed_kout` / `speed_acceleration` / `speed_velocity_law` | `20.0` / `10.0` / `0` | Speed outer gain, `ACC_RAD` (rad/s²), law (`0..2`) |
| `torque_guard_enable` | `"false"` | Enable `TorqueGuardRuntime` (`mit`/`csp` only) |
| `torque_guard_limit_nm` / `output_limit_nm` | `[120,120,60,60,14,14,14]` / `[108,108,54,54,12.6,12.6,12.6]` | Reference & bounded MIT total torque limits (Nm) |
| `torque_guard_trip_ratio` / `release_ratio` | `0.90` / `0.85` | Overload trip / release hysteresis ratios |
| `torque_guard_trip_duration_s` / `release_duration_s` | `0.10` / `1.0` | Trip / recovery dwell windows (s) |
| `torque_guard_feedback_timeout_s` / `stop_timeout_s` | `0.05` / `1.0` | Feedback freshness & braking timeouts (s) |
| `torque_guard_stopped_velocity_rad_s` | `0.02` | Median stopped-velocity & drift threshold (rad/s) |
| `torque_guard_stop_acceleration` / `stop_velocity` | `[2,2,2,2,3,3.5,3.5]` / `[1×7]` | `StopReference` bounds |
| `torque_guard_hold_kp` / `hold_kd` | `[150×4, 50×3]` / `[15,15,20,15,2.5×3]` | Protective hold MIT gains |
| `torque_guard_rnea_enable` / `feedforward_scale` / `feedforward_limit` / `gravity` | `true` / `0.8` / `[20,20,7,7,2,2,2]` / `[0,0,-9.81]` | Guard & `MotorFaultHold` RNEA configuration |

**`GripperHardware`**: `arm_prefix` (`""`), `node_namespace` (`""`), `can_interface` (`"can1"`), `can_fd` (`"false"`), `transport` (`"shared_can"` | `"standalone_can"`), `control_mode` (`"mit"` | `"csp"`), `csp_speed_limit` (`1.0`), `motor_id` (`8`), `bus_divider` (`5`).

### 3.2 Runtime ROS 2 Parameters

- **`openarmx_<prefix>hardware_params` (`ArmHardware`)**: `kp_joint1..7` (`[150×4, 50×3]`), `kd_joint1..7` (`[15,15,20,15,2.5×3]`), `state_polling_divider` (`0`, `[0,100]`), `mit_write_recv_timeout_us` (`0`, `[0,1000]`), `csp_speed_limit`, `speed_mode_limit`, `speed_kout`, `speed_acceleration`, `speed_velocity_law` (all runtime writable); plus all 18 `torque_guard_*` parameters (**read-only**).
- **`openarmx_<prefix>gripper_hardware_params` (`GripperHardware`)**: `kp_gripper`/`kp_joint8` (`50.0`, `[0,500]`), `kd_gripper`/`kd_joint8` (`2.5`, `[0,20]`), `csp_speed_limit` (`1.0`), `bus_divider` (`5`, `[1,50]`), `adaptive_grasp_enable` (`true`) (runtime writable); `control_mode` (read-only); `gripper_stall_error_m` (`0.005`), `gripper_stall_movement_m` (`0.0005`), `gripper_stall_time_s` (`0.1`), `gripper_release_delta_m` (`0.003`) (configure-only).

---

## 4. Telemetry Topics & ROS 2 Services

### 4.1 Published Telemetry (`ArmHardware` — `openarmx_<prefix>hardware_params`)

| Topic | Type | Rate | Schema Summary |
| --- | --- | --- | --- |
| `~/kp_kd_state` | `Float64MultiArray` | 10 Hz (`TRANSIENT_LOCAL`) | 20 floats v2: `[2, seq, sec, nsec, kp_1..7, NaN, kd_1..7, NaN]` |
| `~/motor_torque` | `Float64MultiArray` | 50 Hz | 12 floats v1: `[1, seq, sec, nsec, tau_J1..7, tau_co_bus_J8_or_NaN]` |
| `~/motor_temperature` | `Float64MultiArray` | 50 Hz | 12 floats v1: `[1, seq, sec, nsec, temp_J1..7, temp_co_bus_J8_or_NaN]` |
| `~/motor_health` | `Float64MultiArray` | 10 Hz | 61 floats v1: `[1, seq, sec, nsec, expected_active, 8 × (id, present, pattern, fault_mask, age_ms, state_seq, health_code)]` |
| `~/motor_state_trace` | `Float64MultiArray` | 50 Hz | 123 floats v2: header + `7 × (id, rx_sec, rx_nsec, seq, pos, vel, tau, temp, can_id, raw0..7)` |
| `~/velocity_trace` | `Float64MultiArray` | 50 Hz | 19 floats v1: `[1, seq, sec, nsec, mode, target_vel_1..7, meas_vel_1..7]` |
| `~/write_trace` | `Float64MultiArray` | 50 Hz | `[1, dropped, count(<=32), count × 11 timing fields]` |
| `~/control_cycle_trace` | `Float64MultiArray` | 50 Hz | `[1, dropped, count(<=32), count × 8 cycle fields]` |
| `~/bus_stats` | `Float64MultiArray` | 10 Hz | 9 floats v1: `[1, ticks, arm_tx, ee_tx, deferred_quota, deferred_arm_fault, tx_err, last_load_pct, peak_load_pct]` |
| `~/safety_alert` | `std_msgs/String` | 10 Hz + events (`TRANSIENT_LOCAL`) | `MOTION_PAUSED ...`, `FAULT_LATCHED ...`, `MOTOR_HEALTH_FAULT ...`, or `OK ...` |
| `~/torque_guard_status` | `TorqueGuardStatus` | 20 Hz (`TRANSIENT_LOCAL`) | Full 8-state RT guard telemetry |

### 4.2 Published Telemetry (`GripperHardware` — `openarmx_<prefix>gripper_hardware_params`, 20 Hz)

- `~/gripper_adaptive_state` (`Float64MultiArray`, 6 floats): `[1, requested_m, effective_m, measured_m, locked, feedback_age_s]`
- `~/gripper_telemetry` (`Float64MultiArray`, 14 floats): `[1, motor_id, bus_divider, torque_Nm, temp_C, tx_sent, tx_deferred, mode, pattern, error_code, age_ms, state_seq, health_code, expected_active]`
- `~/motor_health` (`Float64MultiArray`, 12 floats v2): `[2, seq, sec, nsec, expected_active, motor_id, 1, pattern, error_code, age_ms, state_seq, health_code]`

### 4.3 Services Provided

| Node | Service | Type | Purpose |
| --- | --- | --- | --- |
| `openarmx_<prefix>hardware_params` | `~/watchdog` | `openarmx_interfaces/srv/Watchdog` | Read/write `CAN_TIMEOUT` on J1–J7 |
| `openarmx_<prefix>hardware_params` | `~/motor_parameter_directory` | `openarmx_interfaces/srv/MotorParameterDirectory` | Reviewed 12-param catalog + OB04/OB03/OB00 `limit_spd` cap |
| `openarmx_<prefix>hardware_params` | `~/motor_filter_parameter` | `openarmx_interfaces/srv/MotorFilterParameter` | Non-blocking `read()`-thread `READ`/`WRITE`/`SAVE` (Flash persistence) for J1–J7 |
| `openarmx_<prefix>hardware_params` | `~/recover_motor` | `openarmx_interfaces/srv/RecoverMotor` | Single-joint `CLEAR_AND_ENABLE` (3 clean frames) & global `REARM_CONTROL` |
| `openarmx_<prefix>hardware_params` | `~/torque_guard_control` | `openarmx_interfaces/srv/TorqueGuardControl` | `HEARTBEAT`, `LINKED_STOP`, `CLEANUP_CONFIRMED`, `RELEASE` |
| `openarmx_<prefix>gripper_hardware_params` | `~/recover_motor` | `openarmx_interfaces/srv/RecoverMotor` | Isolated J8-only (`joint_index==8`) clear/re-enable |
| `openarmx_motor_parameter_service` | `/openarmx_{left,right}_hardware_params/{motor_filter_parameter, motor_parameter_directory}` | Same | Offline 10-param CAN access while `ros2_control` is stopped |

---

## 5. Build & Automated Tests (6 CTest Targets)

```bash
colcon build --packages-select openarmx_hardware \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarmx_hardware --output-on-failure
```

| CTest Target | Coverage |
| --- | --- |
| `test_feedback_epoch` (3 tests) | Empty-queue epoch certification, backlog rejection, low-torque backlog recovery guard |
| `test_torque_guard_output` (4 tests) | Out-of-bounds activation rejection, `StopTimeout` single log, peer fault blocking, MIT 5-field total torque bounding & wire packets |
| `test_startup_handshake` (5 tests) | Single batch enable, fresh `pattern==2`, fault/TX abort, deadline expiry |
| `test_motor_health` (4 tests) | Unexpected reset alarm, running/calibrating, per-motor timeout, fault/absent codes |
| `test_adaptive_grasp` (4 tests) | 100/200/250 Hz rate-independent stall lock & release, stale feedback handling |
| `test_modular_can_scheduler` (10 tests) | Offline `AF_UNIX` CAN scheduler, 60% bus load budget, 6-motor hand fairness, heterogeneous L-MIT/R-CSP, `GripperHardware` isolation & recovery, pluginlib export audit |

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
