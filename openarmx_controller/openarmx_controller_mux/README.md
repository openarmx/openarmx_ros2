# openarmx_controller_mux

English | [简体中文](README_CN.md)

**Version**: `V6.1`

> **Detailed Technical Reference**: For full state-machine arbitration rules, zero-proxy RT path, atomic STRICT switch + desync recovery, Plan A zero-drop bumpless handoff, standby TF2 pose publishing, complete parameter/interface tables, JSON status schema, and tests, see [REFERENCE.md](REFERENCE.md) ([中文详解](REFERENCE_CN.md)).

---

## 1. Package Overview

`openarmx_controller_mux` is OpenArmX's **unified 4-in-1 per-arm controller multiplexer node** (`controller_mux_node`). It automatically arbitrates and switches among all four arm motion channels without requiring manual `ros2 control switch_controllers` calls:

1. **Joint RT** (`forward_position_controller`)
2. **Cartesian RT** (`cartesian_controller`)
3. **Joint Trajectory** (`FollowJointTrajectory` action)
4. **Cartesian Trajectory** (`FollowCartesianTrajectory` action / raw CSP topic)

It supports **MIT**, **CSP**, and **Speed** modes for OpenArmX 7-DOF arms (**OB04** J1–J2, **OB03** J3–J4, **OB00** J5–J7).

---

## 2. Design Motivation & Key Capabilities

In `ros2_control`, only one controller can claim an arm's hardware command interfaces at a time. Without a multiplexer, users and MoveIt/VR/script clients had to manually switch controllers, risked mid-trajectory preemption collisions, lost the first single-shot command during switching, or suffered a momentary end-effector drop between controllers.

`openarmx_controller_mux` resolves these challenges with the following capabilities:

- **Zero-proxy RT fast path**: When the target RT controller is already active, RT messages go straight to the controller with **0 µs proxy overhead**.
- **Strict non-preemption**: Active Action goals and active RT streams (within `idle_release_s = 0.30 s`) cannot be hijacked by competing channels.
- **Zero-drop atomic handoff (Plan A)**: Combines single-cycle `STRICT` `switch_controller` + readiness barrier + controller-level hold so switching causes `< 1 mm` drop even at `Hands Up`.
- **Single-shot replay & standby pose**: Replays the triggering RT command once the new controller is ready, and publishes standby TF2 `current_pose` at 50 Hz while `cartesian_controller` is inactive so VR/teleop clients never deadlock.

---

## 3. Architecture & Operating Mechanism

1. **Observe & Arbitrate**: Passively listens (`ignore_local_publications = true`) to RT topics and hosts the public Joint/Cartesian Trajectory Action servers.
2. **Atomic Switch & Resync**: Calls `controller_manager/switch_controller` with `strictness = STRICT` on a dedicated worker thread; if controller state drifted (e.g., after a fault pause or manual CLI switch), automatically resyncs via `list_controllers` and retries once.
3. **Readiness Barrier & Replay**: Waits for fresh telemetry ticks from the newly activated controller (`readiness_wait_ms = 40 ms`), then replays the cached trigger message (or forwards the Action goal).

---

## 4. Quick Start (Simulation & Real Robot)

`controller_mux_node` is launched automatically per arm whenever `execution:=unified` is selected in `openarmx_bringup`:

### 4.1 Simulation (Fake Hardware)

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=mit execution:=unified
```

### 4.2 Real Robot (SocketCAN)

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false can_fd:=false \
  left_can_interface:=can1 right_can_interface:=can0 \
  control_mode:=mit execution:=unified
```

### 4.3 Monitor Live Mux Status

```bash
ros2 topic echo /right_controller_mux/status
```

---

## 5. Key Parameters

| Parameter | Default | Description |
| --- | --- | --- |
| `arm` | `"left"` | `"left"` or `"right"` |
| `control_mode` | `"mit"` | `"mit"`, `"csp"`, or `"speed"` |
| `idle_release_s` | `0.30` s | Idle window before an RT stream releases channel ownership |
| `switch_timeout_s` | `1.0` s | `switch_controller` RPC timeout |
| `readiness_wait_ms` | `40` ms | Max wait for newly activated controller readiness ticks |
| `enable_raw_ctc_topic_trigger` | `true` (CSP) / `false` (others) | Observe & auto-switch on raw `<ctc>/cartesian_reference` topic |

For all 18 parameters, topic/action/service wiring, JSON status schema, and tests, see [REFERENCE.md](REFERENCE.md).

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
