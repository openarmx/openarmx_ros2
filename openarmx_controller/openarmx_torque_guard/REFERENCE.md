# openarmx_torque_guard Technical Reference

English | [简体中文](REFERENCE_CN.md) | [Quick Start](README.md)

**Version**: `V6.1`

---

## 1. Package Overview & Directory Layout

- **Package**: `openarmx_torque_guard` (`V6.1`, Apache-2.0)
- **Exported `ros2_control` Plugin**: `openarmx_torque_guard/GuardedJointTrajectoryController` (`openarmx_torque_guard::GuardedJointTrajectoryController`, `libopenarmx_guarded_jtc.so`)
- **Executables**: `torque_guard_coordinator`, `torque_guard_trajectory_gate`
- **Diagnostic Hook Library**: `libopenarmx_update_loop_trace_preload.so` (diagnostic-only `LD_PRELOAD` timing hook for `ControllerManager::update()`; never a production component)
- **Hardware Motors**: J1–J2 **OB04** (120 Nm peak), J3–J4 **OB03** (60 Nm peak), J5–J7 **OB00** (14 Nm peak)

```text
openarmx_torque_guard/
├── CMakeLists.txt
├── guarded_jtc_plugins.xml
├── package.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── src/
│   ├── coordinator.cpp      # torque_guard_coordinator (50 Hz fail-closed lifecycle coordinator)
│   ├── guarded_jtc.cpp      # GuardedJointTrajectoryController plugin
│   └── trajectory_gate.cpp  # torque_guard_trajectory_gate (CSP ingress & cleanup barrier)
└── test/                    # 6 CTest targets + fake/real/stream/trace diagnostic probes
```

---

## 2. Architectural Split: Real-Time Hardware vs Non-RT Coordination

| Layer | Package | Responsibility |
| --- | --- | --- |
| **Real-Time 250 Hz Core** | `openarmx_control_core` (`torque_guard.hpp`) + `openarmx_hardware` (`torque_guard_runtime.cpp`) | Overload & fault detection, `StopReference` braking trajectory, final command interception, MIT total-torque output bounding (`torque_guard_output_limit_nm`), `LOCKED` latching |
| **Non-RT Coordination & Gating** | `openarmx_torque_guard` | Independent heartbeats, startup readiness gate (`~/startup_ready`), CSP trajectory cancellation & cleanup barrier, `controller_manager` deactivation/reactivation, `per_arm` vs `both_arms` linked stops |

### 2.1 Guard States, Reasons & Hysteresis Thresholds (Hardware Runtime)

- **States (`TorqueGuardStatus.state`)**: `DISABLED(0)`, `NORMAL(1)`, `PENDING(2)`, `STOPPING(3)`, `HOLD(4)`, `RECOVERY(5)`, `READY(6)`, `LOCKED(7)`. Blocked predicate: `state >= STOPPING && state != READY`.
- **Reasons (`TorqueGuardStatus.reason`)**: `None(0)`, `Overload(1)`, `Feedback(2)`, `MotorFault(3)`, `StopTimeout(4)`, `Coordinator(5)`, `JointLimit(6)`, `LinkedArm(7)`, `InvalidReference(8)`.
- **Trip & Release Hysteresis**:
  - Peak reference limits `torque_guard_limit_nm`: `[120, 120, 60, 60, 14, 14, 14]` Nm (OB04 / OB03 / OB00); requires `0 < release_ratio < trip_ratio <= 1.0`.
  - **Overload Trip**: Any joint with `|tau[i]| >= limit[i] * trip_ratio` (default `0.90` → 108/54/12.6 Nm) enters `PENDING`; sustained across advancing feedback samples for `>= trip_duration_s` (`0.10 s`) trips into `STOPPING` and increments `event_id`.
  - **Braking & Hold**: `StopReference` decelerates along `stop_acceleration` / `stop_velocity`. Once `|dq| <= 1e-9` AND all 7 joints pass `velocity_is_stopped()` (window `>= 5` samples & `>= 0.08 s`, median `|dq| < 0.02 rad/s` and position span `< 0.02 * window`), transitions to `HOLD` (exceeding `stop_timeout_s = 1.0 s` latches `LOCKED` with `StopTimeout`).
  - **Physical Recovery**: Stopped AND all joints satisfy `|tau[i]| < limit[i] * release_ratio` (`0.85` → 102/51/11.9 Nm) across advancing samples for `>= release_duration_s` (`1.0 s`) → enters `RECOVERY` with `physically_ready = true`.
  - **MIT Output Bounding**: Bounds ideal MIT torque `Kp*Δq + Kd*Δdq + tau_ff` under `torque_guard_output_limit_nm` (`[108, 108, 54, 54, 12.6, 12.6, 12.6]` Nm) by reserving up to `output_max/3` each for RNEA and damping, and projecting `q` into the remaining position-error budget intersected with URDF limits.
  - **Nonrecoverable `LOCKED` Latch**: `MotorFault`, `Feedback` (stale `> 0.05 s`, non-finite, backward sequence), `Coordinator` (heartbeat timeout `> 1.0 s` or second hardware `activate()`), `StopTimeout`, `JointLimit`, or `InvalidReference`. Restored heartbeats or service calls **cannot** clear `LOCKED`; full runtime restart is required.

### 2.2 `torque_guard_coordinator` (`src/coordinator.cpp`)

Runs a single-threaded 50 Hz (`20 ms`) fail-closed state machine per arm:

```text
Idle ─(new blocked event_id)─▶ Inspect ─▶ [Ingress] ─▶ [Deactivate ─▶ ConfirmInactive]
  ─▶ Acknowledge (CLEANUP_CONFIRMED) ─▶ WaitPhysical (no deadline!)
  ─▶ [Activate ─▶ ConfirmActive] ─▶ Release (RELEASE) ─▶ WaitReady (READY) ─▶ Idle
```

- **Deadlines**: `10.0 s` overall deadline for the cleanup group (`Inspect`..`Acknowledge`) and `10.0 s` for the recovery group (`Activate`..`WaitReady`). **`WaitPhysical` intentionally has NO deadline** so sustained external loads can wait safely without false locking.
- **Startup Race Protection**: If a protection event fires before launch spawners activate the arm controller, `Inspect` waits (within the 10 s budget, keeping heartbeats running and hardware blocked) until the controller has been observed active (`controller_seen_active`) before deactivating/confirming.
- **Independent Heartbeats & Startup Gate**: Sends `HEARTBEAT` every `0.15 s` (`0.5 s` response deadline; `10.0 s` initial connect grace). Exposes `~/startup_ready` (`std_srvs/srv/Trigger`) used by `activate_hardware.py --guard-coordinator` before enabling real motors.
- **`per_arm` vs `both_arms` Scope**:
  - `per_arm`: Each arm runs cleanup and recovery independently.
  - `both_arms`: A protection event on one arm sends `LINKED_STOP` to every healthy peer arm; during `WaitPhysical`, requires ALL arms to be `READY` or `(physically_ready && cleanup_confirmed)` before reactivating and releasing.
- **Safe Shutdown**: Subscriptions hold weak `Arm` pointers and `~Coordinator()` calls `prune_pending_requests()` after executor stop, eliminating self-retaining shutdown cycles.

### 2.3 `torque_guard_trajectory_gate` (`src/trajectory_gate.cpp`)

- Preserves public CSP `FollowJointTrajectory` action and `JointTrajectory` topic names (`{side}_joint_trajectory_controller/*`) while forwarding both into tracked backend actions on `{side}_torque_guard_jtc`.
- Bounds unfinished backend requests at `8`; under high-rate topic bursts retains only the newest undispatched `pending_topic_` (cleared on protection, empty trajectory, or new public action); public actions at capacity are rejected/aborted.
- Empty `JointTrajectory` topic cancels all active requests ("Empty trajectory requested hold").
- Issues `async_cancel_goal()` at most once per request **only after** all in-flight `send_goal` responses have returned (`responses_complete()`), preventing acceptance races. `ResultCode::UNKNOWN` never marks a request finished (fail-closed).
- Tracks post-recovery `boundary_` ROS timestamp and `instance_id`, rejecting stale stamps and canceling active requests whenever `torque_guard_status` leaves `{NORMAL, PENDING, READY}` or goes stale (`>= 0.2 s`).
- Relays `{backend}/controller_state` to both `{external}/controller_state` and `{external}/state`.

### 2.4 `GuardedJointTrajectoryController` (`src/guarded_jtc.cpp`)

- Subclasses `joint_trajectory_controller::JointTrajectoryController` cleanly without touching system APT packages.
- In `on_configure()`, declares `guard_backend_result_timeout_s` (default `2.0`, valid `[0.5, 30.0]`), invokes base `on_configure()`, and recreates only `action_server_` with `options.result_timeout = 2.0 s` so 250 Hz topic→action streaming never accumulates unbounded action result history.
- Runtime writes to `guard_backend_result_timeout_s` are explicitly rejected (configure-only; unload/reload controller to change).

---

## 3. Complete ROS 2 Parameter Tables

### 3.1 `torque_guard_coordinator`

| Parameter | Type | Default | Meaning |
| --- | --- | --- | --- |
| `arms` | `string[]` | `["left", "right"]` | Arm side names to coordinate |
| `scope` | `string` | `"per_arm"` | `"per_arm"` or `"both_arms"` |
| `{side}_controller` | `string` | `"{side}_forward_position_controller"` | Primary arm controller name |
| `{side}_controllers` | `string[]` | `[]` | Full candidate controller list (for `execution:=unified` 4-in-1) |
| `{side}_ingress` | `string` | `""` | Optional CSP trajectory gate node name (`{gate}/cleanup_ready`) |

### 3.2 `torque_guard_trajectory_gate`

| Parameter | Type | Default | Meaning |
| --- | --- | --- | --- |
| `arm` | `string` | `"left"` | `"left"` or `"right"` |
| `backend` | `string` | `"{arm}_torque_guard_jtc"` | Private guarded JTC backend namespace |
| `external` | `string` | `"{arm}_joint_trajectory_controller"` | Public exposed action/topic namespace |

### 3.3 `GuardedJointTrajectoryController`

| Parameter | Type | Default | Dynamic | Meaning |
| --- | --- | --- | :---: | --- |
| `guard_backend_result_timeout_s` | `double` | `2.0` | No (rejected at runtime) | Backend action server result cache timeout (`[0.5, 30.0]` s) |
| *(Inherited JTC parameters)* | — | inherited | inherited | Standard `JointTrajectoryController` parameters |

### 3.4 Companion Hardware / Bringup Parameters (`openarmx_bringup/config/safety/torque_guard.yaml`)

- **Launch args**: `torque_guard_enable` (`false`), `torque_guard_config` (`""`), `torque_guard_trip_ratio` (`0.90`), `torque_guard_release_ratio` (`0.85`), `torque_guard_trip_duration_s` (`0.10`), `torque_guard_release_duration_s` (`1.0`), `torque_guard_scope` (`per_arm`).
- **Hardware YAML**: `torque_guard_limit_nm` (`[120,120,60,60,14,14,14]`), `torque_guard_output_limit_nm` (`[108,108,54,54,12.6,12.6,12.6]`), `torque_guard_feedback_timeout_s` (`0.05`), `torque_guard_stopped_velocity_rad_s` (`0.02`), `torque_guard_stop_timeout_s` (`1.0`), `torque_guard_stop_acceleration` (`[2,2,2,2,3,3.5,3.5]`), `torque_guard_stop_velocity` (`[1,1,1,1,1,1,1]`), `torque_guard_hold_kp` (`[150,150,150,150,50,50,50]`), `torque_guard_hold_kd` (`[15,15,20,15,2.5,2.5,2.5]`), `torque_guard_rnea_enable` (`true`), `torque_guard_feedforward_scale` (`0.8`), `torque_guard_feedforward_limit` (`[20,20,7,7,2,2,2]`).

---

## 4. Complete ROS 2 Interfaces

| Node | Interface | Kind | Type |
| --- | --- | --- | --- |
| `torque_guard_coordinator` | `openarmx_{side}_hardware_params/torque_guard_status` | Sub (`TRANSIENT_LOCAL`) | `openarmx_interfaces/msg/TorqueGuardStatus` |
| `torque_guard_coordinator` | `~/startup_ready` | Service Server | `std_srvs/srv/Trigger` |
| `torque_guard_coordinator` | `openarmx_{side}_hardware_params/torque_guard_control` | Service Client | `openarmx_interfaces/srv/TorqueGuardControl` (`HEARTBEAT=0`, `CLEANUP_CONFIRMED=1`, `RELEASE=2`, `LINKED_STOP=3`) |
| `torque_guard_coordinator` | `controller_manager/{list_controllers, switch_controller}` | Service Clients | `controller_manager_msgs/srv/{ListControllers, SwitchController}` |
| `torque_guard_coordinator` | `{side_ingress}/cleanup_ready` | Service Client | `std_srvs/srv/Trigger` |
| `torque_guard_trajectory_gate` | `{external}/follow_joint_trajectory` ↔ `{backend}/follow_joint_trajectory` | Action Server ↔ Client | `control_msgs/action/FollowJointTrajectory` |
| `torque_guard_trajectory_gate` | `{external}/joint_trajectory` | Sub | `trajectory_msgs/msg/JointTrajectory` |
| `torque_guard_trajectory_gate` | `~/cleanup_ready` | Service Server | `std_srvs/srv/Trigger` |
| `torque_guard_trajectory_gate` | `{backend}/controller_state` → `{external}/{controller_state, state}` | Sub → Pub | `control_msgs/msg/JointTrajectoryControllerState` |

---

## 5. Build, Automated Tests & Diagnostic Tools

```bash
colcon build --packages-select openarmx_torque_guard \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarmx_torque_guard --output-on-failure
```

| Test / Tool | Kind | Purpose |
| --- | --- | --- |
| `test_coordinator_lifetime` | GTest / CTest | 3 shutdown/lifecycle + 4 startup-race regression tests |
| `test_trajectory_gate_lifetime` | GTest / CTest | Gate lifetime, burst, cancel ordering & `UNKNOWN` fail-closed tests |
| `test_guarded_jtc` | GTest / CTest | `guard_backend_result_timeout_s` validation & runtime immutability |
| `test_paired_cycle_trace.py`, `test_probe_metrics.py`, `test_probe_safety.py` | unittest / CTest | Offline trace pairer, stopping-window metrics & probe safety checks |
| `test/fake_matrix.py`, `fake_faults.py`, `coordinator_unavailable.py`, `coordinator_shutdown_stress.py`, `topic_stream_probe.py` | Isolated Fake Probes | Full fake-only matrix (`OPENARMX_GUARD_TESTING=1`, isolated `ROS_DOMAIN_ID`, never opens CAN) |
| `test/real_probe.py` & `libopenarmx_update_loop_trace_preload.so` | Explicit Diagnostic Tools | Authorized onsite hardware probe (checks competing processes every 200 ms) & controlled `ControllerManager::update()` timing hook |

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
