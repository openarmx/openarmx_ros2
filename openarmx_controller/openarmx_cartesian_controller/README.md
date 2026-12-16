# openarmx_cartesian_controller

English | [简体中文](README_CN.md)

**Version**: `V6.1`

> **Detailed Technical Reference**: For full mathematical principles, solver equations, anti-jitter/cogging algorithms, complete parameter tables, 35-float diagnostics schema, and all 20 GTest cases, see [REFERENCE.md](REFERENCE.md) ([中文详解](REFERENCE_CN.md)).

---

## 1. Package Overview

`openarmx_cartesian_controller` is OpenArmX's **250 Hz real-time in-process `ros2_control` Cartesian controller plugin** (`openarmx_cartesian_controller/OpenArmXCartesianController`) for 7-DOF arms (**OB04** on J1–J2, **OB03** on J3–J4, **OB00** on J5–J7).

It tracks real-time Cartesian **Pose**, **Twist** (visual servoing / jogging), and additive **Wrench** (admittance / opt-in force feedforward) streams directly inside `controller_manager`'s real-time loop across **MIT**, **CSP**, and **Speed** modes.

---

## 2. Key Capabilities

`openarmx_cartesian_controller` provides the following core capabilities at both the architectural and algorithmic levels:

- **True 250 Hz in-process RT loop**: Zero heap allocations, lock-free `RealtimeBuffer` inputs, and direct hardware `state_interfaces_` / `command_interfaces_` access.
- **Three pluggable solvers**: `qp` (default, box-constrained with square-root braking curve & orthogonal nullspace posture), `dls` (multi-iteration Gauss-Newton), and `fd` (virtual-inertia CRBA forward dynamics).
- **Smooth, zero-overshoot motion (MIT / CSP / Speed)**: Combines DDS packet-bunching guard, Cartesian braking envelope, elbow singularity regularization, physical tracking leash, and 2nd-order critically damped `AxisReference` output shaping.
- **Quiet, ripple-free MIT low-speed tracking**: Keeps motor-side 20 kHz `Kp/Kd` at quiet defaults while cancelling 0–12 Hz stiction, gravity residual, and spatial cogging (`189`/`140` cycles/rev) on the host with smooth bidirectional scaling as runtime `Kp/Kd` changes.

---

## 3. Architecture & Operating Mechanism

1. **`CommandArbiter`**: Arbitrates mutually exclusive `~/target_pose` and `~/target_twist` channels with jump guard, DDS bunching protection (`effective_dt >= 4 ms`), and independent additive `~/target_wrench` clamping.
2. **Pinocchio FK / Jacobian / Solver**: Computes base-frame FK & 6×7 Jacobian and solves a singularity- and limit-safe joint update (`qp` / `dls` / `fd`).
3. **2nd-Order Output Shaper (`AxisReference`)**: Shapes `dls`/`qp` outputs into continuous `(q_ref, dq_cmd, ddq_cmd)` with braking-distance lookahead and zero limit-wall bounce.
4. **Hardware Output**: Writes `position` (`csp`), `velocity` (`speed`), or 5-parameter `mit` commands with bounded RNEA feedforward + `mit_tracking_comp` + Plan A bumpless handoff.

---

## 4. Quick Start (Simulation & Real Robot)

`openarmx_cartesian_controller` is preloaded in `execution:=unified` and activated automatically by `openarmx_controller_mux` as soon as you publish to `~/target_pose`, `~/target_twist`, or `~/target_wrench`:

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

### 4.3 Send a Cartesian Velocity (Twist) or Switch Response Preset

```bash
# Stream a slow +Z lift at 20 Hz on right arm (auto-activates right_cartesian_controller via mux)
ros2 topic pub -r 20 /right_cartesian_controller/target_twist geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: 'openarmx_body_link0'}, twist: {linear: {z: 0.03}}}"

# Switch between 'precision' (smooth, wn=8) and 'fast' (VR teleop, wn=26) on the fly
ros2 param set /right_cartesian_controller response_mode fast

# Switch solver at runtime ('qp' | 'dls' | 'fd')
ros2 param set /right_cartesian_controller solver_type qp
```

---

## 5. Key Parameters

| Parameter | Default | Dynamic | Description |
| --- | --- | --- | --- |
| `control_mode` | `"mit"` | No | `mit` / `csp` / `speed` |
| `solver_type` | `"qp"` | Yes | `qp` (default), `dls`, `fd` |
| `response_mode` | `"precision"` | Yes | `precision` (`wn=8`, smooth) or `fast` (`wn=26`, responsive) |
| `nonconverged_policy` | `"best_effort"` | Yes | `best_effort`, `hold_last`, `strict` |
| `output_shaping_enable` | `true` | Yes | 2nd-order critically damped joint shaper (`dls`/`qp`) |
| `mit_tracking_comp_enable` | `true` | Yes | Host-side 250 Hz P+I+V + Coulomb friction + cogging canceller |
| `cogging_comp_enable` | `true` | Yes | Online 2-harmonic spatial cogging canceller (0–12 Hz, fades by 16 Hz) |
| `wrench_admittance_enable` | `true` | Yes | Virtual admittance velocity response to `~/target_wrench` |
| `kp_joint1`..`kp_joint7` / `kd_joint1`..`kd_joint7` | Startup OB04/OB03/OB00 defaults | Yes | Runtime MIT gains (automatically scale host `mit_tracking_comp`) |

For the complete ~90-parameter table, mathematical equations, 35-float `~/diagnostics` schema, and tests, see [REFERENCE.md](REFERENCE.md).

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
