# openarmx_forward_controller

English | [简体中文](README_CN.md)

**Version**: `V6.1`

> **Detailed Technical Reference**: For full mathematical principles, internal pipelines, complete parameter tables, 96-element telemetry schema, and test suites, see [REFERENCE.md](REFERENCE.md) ([中文详解](REFERENCE_CN.md)).

---

## 1. Package Overview

`openarmx_forward_controller` is OpenArmX's **real-time 7-DOF joint-space forward command controller plugin** (`openarmx_forward_controller/OpenArmXForwardCommandController`) and its companion trajectory/gripper adapter nodes (`mit_trajectory_adapter`, `mit_trajectory_topic_adapter`, `legacy_gripper_relay.py`, `legacy_position_splitter`).

It is the foundational joint-space executor for OpenArmX 7-DOF arms (**OB04** on J1–J2, **OB03** on J3–J4, **OB00** on J5–J7 and J8 gripper) across **MIT**, **CSP**, and **Speed** hardware modes.

---

## 2. Architecture & Operating Mechanism

1. **Direct Joint Commands (`~/commands`, `~/joint_reference`, `~/mit_full_commands`)**: Validated on arrival and re-checked inside the 250 Hz RT `update()` loop; stale or invalid packets fall back cleanly to safe position hold (MIT/CSP) or zero velocity (Speed).
2. **MIT Dynamics Feedforward**: `openarmx_control_core::Dynamics` runs Pinocchio RNEA (`rnea_enable`, `feedforward_scale`), then `FeedforwardLimiter` enforces per-joint `feedforward_effort_limit`, `feedforward_slew_rate`, and final `max_effort`.
3. **Bumpless Handoff**: On activation, seeds its target from the hardware's previous commanded position (within `±0.15 rad` of measured pose) and previous effort so switching controllers never causes end-effector drop.
4. **MIT Trajectory Execution**: `mit_trajectory_adapter` accepts `control_msgs/action/FollowJointTrajectory`, checks limits and flattens boundary-grazing spline overshoots, then streams atomic `JointReference7` frames to the controller at 250 Hz.

---

## 3. Quick Start (Simulation & Real Robot)

`openarmx_forward_controller` is normally launched via `openarmx_bringup`:

### 3.1 Simulation (Fake Hardware)

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# Unified 4-in-1 stack (default: MIT + Fake hardware; FPC active by default)
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=mit execution:=unified

# Standalone forward-only mode (CSP / Speed also supported)
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=mit execution:=forward
```

### 3.2 Real Robot (SocketCAN)

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# Real bimanual robot (can1 = left, can0 = right, CAN 2.0)
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false can_fd:=false \
  left_can_interface:=can1 right_can_interface:=can0 \
  control_mode:=mit execution:=unified
```

### 3.3 Send a Quick Joint Command

```bash
# Move right arm to a gentle 7-joint posture (rad)
ros2 topic pub --once /right_forward_position_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.3, 0.0, 0.0, 0.0]}"
```

---

## 4. Key Parameters & Runtime Tuning

| Parameter | Default | Dynamic | Description |
| --- | --- | --- | --- |
| `control_mode` | `"mit"` | No | Hardware mode: `mit`, `csp`, `speed` |
| `rnea_enable` | `true` | Yes | Enable Pinocchio RNEA gravity/dynamics feedforward (MIT) |
| `feedforward_scale` | `0.8` | Yes | Scalar multiplier on RNEA torque (`[0.0, 2.0]`) |
| `feedforward_effort_limit` | `[20, 20, 7, 7, 2, 2, 2]` | Yes | Per-joint internal feedforward cap (Nm) |
| `feedforward_slew_rate` | `[8, 8, 4, 4, 2, 2, 2]` | Yes | Per-joint feedforward slew limit (Nm/s) |
| `command_timeout_s` | `0.1` | Yes | Watchdog timeout (`(0.0, 1.0]` s) before safe hold |
| `kp_joint1`..`kp_joint7` | `150` (J1–4), `50` (J5–7) | Yes | Runtime MIT stiffness gains (OB04/OB03/OB00) |
| `kd_joint1`..`kd_joint7` | `15` (J1/2/4), `20` (J3), `2.5` (J5–7) | Yes | Runtime MIT damping gains |
| `torque_guard_enable` | `false` | No | Claim hardware `torque_guard_*` state interfaces |

For every parameter, message schema, adapter mechanism, and CTest suite, see [REFERENCE.md](REFERENCE.md).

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
