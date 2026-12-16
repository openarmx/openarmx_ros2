# openarmx_torque_guard

English | [简体中文](README_CN.md)

**Version**: `V6.1`

> **Detailed Technical Reference**: For the full RT vs Non-RT architecture split, state machine (`DISABLED`..`LOCKED`), `per_arm` vs `both_arms` coordination, `torque_guard_trajectory_gate` cleanup barrier, `GuardedJointTrajectoryController`, complete parameter/interface tables, and test suites, see [REFERENCE.md](REFERENCE.md) ([中文详解](REFERENCE_CN.md)).

---

## 1. Package Overview

`openarmx_torque_guard` is OpenArmX's **non-real-time torque overload protection coordination & guarded trajectory package** for 7-DOF bimanual arms (**OB04** on J1–J2: 120 Nm peak, **OB03** on J3–J4: 60 Nm peak, **OB00** on J5–J7: 14 Nm peak).

It ships three components that pair with the real-time hardware guard runtime in `openarmx_control_core` / `openarmx_hardware`:

1. **`torque_guard_coordinator`**: 50 Hz fail-closed coordinator managing controller deactivation, cleanup handshakes, heartbeats, `per_arm` / `both_arms` linked stops, and safe reactivation.
2. **`torque_guard_trajectory_gate`**: Public CSP trajectory action/topic gate that tracks every incoming trajectory as a cancellable backend action with an observable cleanup barrier.
3. **`openarmx_torque_guard/GuardedJointTrajectoryController`**: Thin `ros2_control` plugin subclass of official `JointTrajectoryController` that bounds internal action result cache retention (`2.0 s` default) under high-rate streaming without modifying system APT packages.

---

## 2. Design Motivation & Key Capabilities

Detecting an overload and commanding a physical stop must happen inside the 250 Hz RT hardware loop (`openarmx_hardware` + `openarmx_control_core`), but safely cancelling queued trajectories, deactivating/reactivating `ros2_control` controllers, coordinating dual-arm linked stops, and preventing stale commands from replaying after recovery require non-RT ROS 2 service/action orchestration.

`openarmx_torque_guard` provides this fail-closed coordination layer: if any heartbeat, status message, cleanup barrier, or controller-manager call fails, the hardware remains safely locked.

---

## 3. Architecture & Operating Mechanism

1. **RT Hardware Detects & Brakes**: Hardware monitors per-joint torque against `limit_nm * trip_ratio` (`0.90`) for `trip_duration_s` (`0.10 s`), overrides commands with a controlled deceleration (`StopReference`), and holds until torque stays below `limit_nm * release_ratio` (`0.85`) for `release_duration_s` (`1.0 s`).
2. **Coordinator Cleans Up**: Upon a protection event, `torque_guard_coordinator` drains `torque_guard_trajectory_gate` (if CSP), deactivates active arm controllers (and sends `LINKED_STOP` to the peer arm in `both_arms` scope), then sends `CLEANUP_CONFIRMED`.
3. **Physical Hold & Safe Recovery**: Waits indefinitely for measured load to clear (`physically_ready == true`), reactivates controllers, sends `RELEASE`, and verifies `READY` before resuming normal control. Nonrecoverable faults (`MotorFault`, `Feedback`, `StopTimeout`, `Coordinator`, `JointLimit`) latch `LOCKED` until full runtime restart.

---

## 4. Quick Start (Simulation & Real Robot)

> Always enable Torque Guard through `openarmx_bringup` — do not launch `torque_guard_coordinator` standalone or send commands directly to private `{side}_torque_guard_jtc` backends.

### 4.1 Simulation (Fake `TorqueGuardTestSystem`)

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=mit execution:=unified \
  torque_guard_enable:=true torque_guard_scope:=per_arm
```

### 4.2 Real Robot (SocketCAN)

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false can_fd:=false \
  left_can_interface:=can1 right_can_interface:=can0 \
  control_mode:=mit execution:=unified \
  torque_guard_enable:=true torque_guard_scope:=both_arms \
  torque_guard_trip_ratio:=0.90 torque_guard_release_ratio:=0.85
```

### 4.3 Monitor Live Guard Status

```bash
ros2 topic echo /openarmx_right_hardware_params/torque_guard_status
```

---

## 5. Key Parameters

| Parameter / Launch Arg | Default | Scope | Description |
| --- | --- | --- | --- |
| `torque_guard_enable` | `false` | Bringup | Enable RT hardware guard + coordinator + guarded CSP gate |
| `scope` / `torque_guard_scope` | `"per_arm"` | Coordinator | `"per_arm"` (isolate single arm) or `"both_arms"` (linked stop + synced recovery) |
| `torque_guard_trip_ratio` / `release_ratio` | `0.90` / `0.85` | Hardware | Hysteresis trip / release ratios of OB04/OB03/OB00 peak limits (`120/60/14 Nm`) |
| `torque_guard_trip_duration_s` / `release_duration_s` | `0.10` s / `1.0` s | Hardware | Sustained overload / recovery dwell durations |
| `guard_backend_result_timeout_s` | `2.0` s | `GuardedJTC` | Configure-only result cache retention (`[0.5, 30.0]` s) |

For the full state machine, all parameters, ROS 2 interfaces, diagnostic timing hooks, and CTest/fake/real verification tools, see [REFERENCE.md](REFERENCE.md).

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
