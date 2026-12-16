# openarmx_control_core

English | [简体中文](README_CN.md)

**Version**: `V6.1`

> **Detailed Technical Reference**: For complete C++ API signatures (`Dynamics`, `TorqueGuard`, `StopReference`), PSD inertia validation, zero-allocation RNEA enforcement, 8-state hysteresis & median-velocity stopping rules, and all 13 GTest cases, see [REFERENCE.md](REFERENCE.md) ([中文详解](REFERENCE_CN.md)).

---

## 1. Package Overview

`openarmx_control_core` is OpenArmX's **shared, framework-agnostic real-time C++17 core library** (`libopenarmx_control_core.so` + header-only safety logic) providing two foundational building blocks consumed by both `openarmx_hardware` and `openarmx_forward_controller`:

1. **`Dynamics`**: Zero-allocation Pinocchio RNEA inverse dynamics and URDF joint-limit extraction for 7-DOF arms (**OB04** J1–J2, **OB03** J3–J4, **OB00** J5–J7).
2. **`TorqueGuard` & `StopReference`**: Deterministic, fixed-size torque overload detection, median-filtered stop observation, bounded braking trajectory generation, and nonrecoverable fault latching.

---

## 2. Key Capabilities

- **Zero-Allocation Real-Time RNEA**: `src/dynamics.cpp` is compiled with `-DEIGEN_RUNTIME_NO_MALLOC` and `-UNDEBUG`, guaranteeing zero heap allocations inside `Dynamics::compute()` at 250 Hz+.
- **URDF Inertia Integrity Check**: Rejects non-finite masses, negative masses, or non-positive-semidefinite link inertia tensors (`min_eigenvalue < -1e-10`) during configuration.
- **Zero Middleware Dependencies in Protection Logic**: `torque_guard.hpp` is pure C++17 header-only with caller-supplied monotonic timestamps and no ROS, Qt, or SocketCAN dependencies.
- **Fail-Closed 8-State Torque Protection**: Implements per-joint hysteresis trip (`90%`, `0.10 s`) / release (`85%`, `1.0 s`), 32-sample median velocity & position-range stop verification, and nonrecoverable `Locked` latching that preserves the first root cause.

---

## 3. Architecture & Components

- **Shared Library (`libopenarmx_control_core.so`)**: Exposes `openarmx_control_core::Dynamics` via PIMPL (`include/openarmx_control_core/dynamics.hpp`, `src/dynamics.cpp`) linking `Eigen3` and `pinocchio`.
- **Header-Only Safety Core (`include/openarmx_control_core/torque_guard.hpp`)**: Provides `GuardState`, `GuardReason`, `GuardConfig`, `GuardSample`, `TorqueGuard`, and `StopReference`.

---

## 4. Quick Start & Build

### 4.1 Build & Run Unit Tests

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_control_core \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarmx_control_core --output-on-failure
```

### 4.2 CMake Integration

```cmake
find_package(openarmx_control_core REQUIRED)
target_link_libraries(my_controller openarmx_control_core::openarmx_control_core)
```

---

## 5. Key Defaults (`GuardConfig` & `StopReference`)

| Field | Default | Description |
| --- | --- | --- |
| `GuardConfig::limit` | `[120, 120, 60, 60, 14, 14, 14]` Nm | Peak torque reference per joint (OB04 / OB03 / OB00) |
| `GuardConfig::trip` / `release` | `0.90` / `0.85` | Overload trip & recovery hysteresis ratios (`0 < release < trip <= 1`) |
| `GuardConfig::trip_s` / `release_s` | `0.10` s / `1.0` s | Sustained overload / low-load recovery dwell windows |
| `GuardConfig::feedback_s` / `heartbeat_s` | `0.05` s / `1.0` s | Max feedback freshness age and coordinator heartbeat timeout |
| `GuardConfig::stopped_velocity` / `stop_s` | `0.02` rad/s / `1.0` s | Median stopped-velocity threshold and braking timeout |
| `StopReference::amax` / `vmax` | `[2,2,2,2,3,3.5,3.5]` rad/s² / `[1×7]` rad/s | Bounded deceleration & velocity ceilings during protective stop |

For complete C++ API definitions, state transition semantics, and all 13 GTest cases, see [REFERENCE.md](REFERENCE.md).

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
