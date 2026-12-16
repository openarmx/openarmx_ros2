# openarmx_control_core Technical Reference

English | [简体中文](REFERENCE_CN.md) | [Overview](README.md)

**Version**: `V6.1`

---

## 1. Package Metadata & Directory Layout

- **Package**: `openarmx_control_core` (`V6.1`, `Apache-2.0`)
- **Exported Target**: `openarmx_control_core::openarmx_control_core` (`libopenarmx_control_core.so`, C++17)
- **Dependencies**: `Eigen3`, `pinocchio` (test: `ament_cmake_gtest`)
- **Hardware Actuator Mapping**: J1–J2 **OB04** (120 Nm), J3–J4 **OB03** (60 Nm), J5–J7 **OB00** (14 Nm)

```text
openarmx_control_core/
├── CMakeLists.txt
├── package.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── include/openarmx_control_core/
│   ├── dynamics.hpp          # PIMPL Pinocchio RNEA facade (Dynamics)
│   └── torque_guard.hpp      # Header-only TorqueGuard, StopReference, GuardConfig/State/Reason
├── src/
│   └── dynamics.cpp          # Compiled with -DEIGEN_RUNTIME_NO_MALLOC -UNDEBUG
└── test/
    └── test_torque_guard.cpp # 13 GTest cases
```

---

## 2. Prepared Robot Dynamics (`Dynamics`)

Defined in `include/openarmx_control_core/dynamics.hpp` and `src/dynamics.cpp` (`namespace openarmx_control_core`, `using Values = std::array<double, 7>;`).

### 2.1 Public API

| Method | Signature / Behavior |
| --- | --- |
| `configure` | `void configure(const std::string &xml, const std::vector<std::string> &joints, const std::array<double, 3> &gravity)` — Parses URDF XML via `pinocchio::urdf::buildModelFromXML()`, validates all link masses and PSD inertia tensors, maps the 7 required 1-DoF joints (`nq()==1 && nv()==1`), preallocates `pinocchio::Data` and `q`/`v`/`a` buffers, sets gravity, and warms lazy caches via an initial `compute(0, 0, 0)` call. |
| `gravity` | `void gravity(const std::array<double, 3> &g)` — Updates `model.gravity.linear()` in place. |
| `compute` | `Values compute(const Values &q, const Values &dq, const Values &ddq)` — Copies 7 joint positions/velocities/accelerations into preallocated vectors at cached `idx_q`/`idx_v`, executes `pinocchio::rnea()`, and returns the 7 joint torques. |
| `lower` / `upper` | `const Values &lower() const` / `const Values &upper() const` — Cached URDF joint position bounds for the 7 arm joints. |

### 2.2 Validation & Real-Time Allocation Guarantees

- **Inertia Tensor Validation**: Iterates every link in `model.inertias`; rejects non-finite or negative mass, non-finite CoM lever, non-finite inertia matrix, or `Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>` failure / minimum eigenvalue `< -1e-10`.
- **Zero-Allocation Enforcement**: `CMakeLists.txt` compiles `src/dynamics.cpp` with `EIGEN_RUNTIME_NO_MALLOC` and `-UNDEBUG`, converting any accidental Eigen heap allocation in `compute()` into an immediate runtime assertion failure.

---

## 3. Fixed-Size Protection State Machine (`TorqueGuard` & `StopReference`)

Header-only in `include/openarmx_control_core/torque_guard.hpp` (`using Seven = std::array<double, 7>;`).

### 3.1 Enumerations & Configuration

- **`GuardState : uint8_t`**: `Disabled(0)`, `Normal(1)`, `Pending(2)`, `Stopping(3)`, `Hold(4)`, `Recovery(5)`, `Ready(6)`, `Locked(7)`.
  - `blocked()` returns `state >= Stopping && state != Ready` (true in `Stopping`, `Hold`, `Recovery`, `Locked`).
- **`GuardReason : uint8_t`**: `None(0)`, `Overload(1)`, `Feedback(2)`, `MotorFault(3)`, `StopTimeout(4)`, `Coordinator(5)`, `JointLimit(6)`, `LinkedArm(7)`, `InvalidReference(8)`.
- **`GuardConfig::validate()`**: Requires all fields finite and positive, `limit[i] <= {120, 120, 60, 60, 14, 14, 14}`, `trip <= 1.0`, `release < trip`, `feedback_s <= 0.5`, `trip_s <= 10.0`, `release_s <= 60.0`, `stop_s <= 10.0`, `heartbeat_s <= 10.0`.

### 3.2 `TorqueGuard::update(sample, now, reference_done)` Rules

1. **Monotonic Clock Check**: Non-finite `now` or `now < last_now_` latches `Locked` (`Feedback`).
2. **Per-Joint Feedback & Fault Integrity** (`i = 0..6`):
   - `sample.fault[i] || !sample.running[i]` → `lock(now, MotorFault, i, tau)` (preserves first faulted joint).
   - Non-finite `q/dq/tau/received`, `sequence == 0`, `now < received`, `now - received > feedback_s`, or decreasing `sequence`/`received` → `lock(now, Feedback)`.
3. **32-Sample Median Stopped-Velocity & Position-Range Window (`kVelocityWindow = 32`)**:
   - On advancing `sequence[i]` with spacing `>= 4 ms`, appends `(|dq|, q, received)` into a circular buffer.
   - `stop_observations()[i]` (read-only diagnostic sharing the exact recovery predicate) computes:
     - `history_ready = (samples >= 5 && duration_s >= 0.08)`
     - `stopped = history_ready && median_abs_velocity < stopped_velocity && position_range < stopped_velocity * duration_s`
   - Isolated single-sample velocity spikes are filtered out by the median, while slow steady drift with falsely zero velocity is rejected by `position_range`.
4. **Coordinator Heartbeat Check**: `now - heartbeat_ > heartbeat_s` latches `Locked` (`Coordinator`).
5. **Hysteresis Overload Trip**: Only advancing per-joint samples advance the trip timer; `|tau[i]| >= limit[i] * trip` sustained for `>= trip_s` transitions to `Stopping` and increments `event`. Transient spikes below `trip_s` or across different joints reset and do not accumulate.
6. **Braking → Hold → Recovery → Ready Handshake**:
   - In `Stopping`: transitions to `Hold` once `reference_done && all_stopped`; exceeding `stop_s` latches `Locked` (`StopTimeout`, preserving the original overload `joint`).
   - Recovery requires `stopped` AND strictly `|tau[i]| < limit[i] * release` across all 7 joints with advancing feedback sequences for `>= release_s` → sets `state = Recovery` and `physically_ready = true`.
   - Coordinator calls `acknowledge(event)` (sets `cleanup = true`) and `release(event)` (requires `state == Recovery && cleanup && physically_ready` → transitions to `Ready`).
7. **Nonrecoverable `Locked` Latch**: Once `Locked`, subsequent `lock()` calls return immediately, preserving the first root cause and `event` ID until the runtime instance is replaced.

### 3.3 `StopReference` Braking Generator

- `kPositionTolerance = 0.001` rad; default `amax = {2, 2, 2, 2, 3, 3.5, 3.5}` rad/s², `vmax = {1×7}` rad/s.
- **`reset(p, v)`**: Invalidates (`valid = false`) if non-finite, outside `[lower - 0.001, upper + 0.001]`, or `|dq| > vmax + 1e-9`. Clamps quantized feedback inside `[lower, upper]` and projects outward boundary velocity `<= 0.02 rad/s` to `0`.
- **`step(dt)`**: Invalidates if `!valid || !isfinite(dt) || dt <= 0 || dt > 0.05`. Decelerates velocity via `v = dq - clamp(dq, -amax*dt, amax*dt)`, integrates trapezoidal position `p = q + 0.5*(dq + v)*dt`, and computes `ddq = (v - dq)/dt`. Crossing `[lower, upper]` clamps `q`, zeros `dq`/`ddq`, and sets `valid = false`.
- **`done()`**: Returns `true` when `|dq[i]| <= 1e-9` for all 7 joints.

---

## 4. Build & Automated Tests (`test_torque_guard`, 13 GTest Cases)

```bash
colcon build --packages-select openarmx_control_core \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarmx_control_core --output-on-failure
```

`test/test_torque_guard.cpp` verifies:
- Hysteresis trip/release thresholds (`90%/100 ms` vs `85%/1 s`) and matching event-ID `acknowledge`/`release` handshake;
- Non-accumulation of short peaks and cross-joint peaks, duplicate sample rejection, and invalid `GuardConfig` rejection;
- `Locked` latching on stale feedback, motor fault, heartbeat timeout, clock reversal, decreasing sequence, and first-cause preservation;
- Median stopped-velocity spike immunity, sustained movement rejection, zero-velocity position-drift rejection, and `StopTimeout` diagnostic isolation (`J1` trigger vs moving `J7`);
- `StopReference` quantized limit clamping (`±0.001 rad`), outward velocity projection, and bounded deceleration.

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
