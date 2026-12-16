# openarmx_controller

English | [简体中文](README_CN.md)

**Version**: `V6.1`

## 1. Overview

`openarmx_controller` is the **real-time control layer** of `openarmx_ros2`. It is a collection of five self-developed ROS 2 / `ros2_control` controller packages (plus vendored `third_party/` kinematics interfaces) that sit directly above `openarmx_core` (`openarmx_hardware` / `openarmx_can`) and provide unified joint-space, Cartesian real-time, Cartesian trajectory, dynamic controller switching, and torque safety capabilities for OpenArmX 7-DOF bimanual arms (**OB04** on J1–J2, **OB03** on J3–J4, **OB00** on J5–J7 and J8 gripper) across **MIT**, **CSP**, and **Speed** modes.

---

## 2. Sub-Packages at a Glance

Each self-developed sub-package ships with two layers of bilingual documentation:
- **Quick Overview (`README.md` / `README_CN.md`)**: What it is, why it exists, how to launch/use it, and key parameters.
- **Technical Reference (`REFERENCE.md` / `REFERENCE_CN.md`)**: Deep dive into internal algorithms, mechanisms, complete parameter tables, ROS 2 interfaces, and tests.

| Sub-Package | Role | What It Does | Quick Guide | Technical Reference |
| --- | --- | --- | --- | --- |
| `openarmx_forward_controller` | Joint-Space Real-Time & MIT Trajectory | 250 Hz 7-DOF joint forward controller (`MIT`/`CSP`/`Speed`) with Pinocchio RNEA feedforward, `FeedforwardLimiter`, bumpless handoff, plus `mit_trajectory_adapter` (250 Hz spline + Bernstein limit clamping) and `legacy_gripper_relay.py`. | [README.md](openarmx_forward_controller/README.md) \| [中文](openarmx_forward_controller/README_CN.md) | [REFERENCE.md](openarmx_forward_controller/REFERENCE.md) \| [中文](openarmx_forward_controller/REFERENCE_CN.md) |
| `openarmx_cartesian_controller` | Cartesian Real-Time Control (250 Hz) | In-process 250 Hz Cartesian `ros2_control` plugin supporting Pose/Twist/Wrench inputs, pluggable `dls`/`qp`/`fd` solvers, 2nd-order critically damped shaper, Cartesian sqrt braking, and MIT low-speed tracking/cogging compensation across `MIT`/`CSP`/`Speed`. | [README.md](openarmx_cartesian_controller/README.md) \| [中文](openarmx_cartesian_controller/README_CN.md) | [REFERENCE.md](openarmx_cartesian_controller/REFERENCE.md) \| [中文](openarmx_cartesian_controller/REFERENCE_CN.md) |
| `openarmx_cartesian_trajectory_controller` | Cartesian Trajectory Execution (CSP) | `ros2_control` plugin extending JTC to interpolate Cartesian waypoints (`MultiDOFJointTrajectory`) via cubic-Hermite + SLERP and differential IK, with pre-execution full-path IK/limit/singularity preview in `strict` or `best_effort` mode. | [README.md](openarmx_cartesian_trajectory_controller/README.md) \| [中文](openarmx_cartesian_trajectory_controller/README_CN.md) | [REFERENCE.md](openarmx_cartesian_trajectory_controller/REFERENCE.md) \| [中文](openarmx_cartesian_trajectory_controller/REFERENCE_CN.md) |
| `openarmx_controller_mux` | Unified 4-in-1 Dynamic Switcher | Per-arm coordinator node (`controller_mux_node`) orchestrating automatic, zero-proxy-overhead, zero-drop switching among Joint RT, Cartesian RT, Joint Trajectory, and Cartesian Trajectory controllers with strict non-preemption. | [README.md](openarmx_controller_mux/README.md) \| [中文](openarmx_controller_mux/README_CN.md) | [REFERENCE.md](openarmx_controller_mux/REFERENCE.md) \| [中文](openarmx_controller_mux/REFERENCE_CN.md) |
| `openarmx_torque_guard` | Overload Protection Coordination | Non-RT coordinator (`torque_guard_coordinator`), CSP trajectory ingress gate (`torque_guard_trajectory_gate`), and bounded-cache `GuardedJointTrajectoryController` that handshake with hardware-level RT torque monitoring and braking. | [README.md](openarmx_torque_guard/README.md) \| [中文](openarmx_torque_guard/README_CN.md) | [REFERENCE.md](openarmx_torque_guard/REFERENCE.md) \| [中文](openarmx_torque_guard/REFERENCE_CN.md) |
| `third_party/` | Upstream Kinematics Plugins | Vendored `ros-controls` `kinematics_interface`, `kinematics_interface_kdl`, and `kinematics_interface_pinocchio` required by `openarmx_cartesian_trajectory_controller` on ROS 2 Humble. | [README.md](third_party/README.md) \| [中文](third_party/README_CN.md) | [REFERENCE.md](third_party/REFERENCE.md) \| [中文](third_party/REFERENCE_CN.md) |

---

## 3. How the Layer Works Together (`execution:=unified`)

```text
  MoveIt2 / RViz / VR / Scripts / VLA
       │
       ├── Joint RT (~/commands, ~/joint_reference) ──┐
       ├── Cartesian RT (~/target_pose/twist/wrench) ─┤──▶ openarmx_controller_mux (zero-proxy fast path,
       ├── Joint Trajectory Action ───────────────────┤    atomic STRICT switch & bumpless handoff)
       └── Cartesian Trajectory Action / Topic ───────┘
                                │
             ┌──────────────────┼──────────────────┬────────────────────────┐
             ▼                  ▼                  ▼                        ▼
  openarmx_forward_controller  openarmx_cartesian_controller  openarmx_cartesian_trajectory_controller  Guarded JTC / Official JTC
             └──────────────────┴──────────────────┴────────────────────────┘
                                │  250 Hz hardware command_interfaces_ / state_interfaces_
                                ▼
             openarmx_hardware + openarmx_control_core (RT TorqueGuard) ◀──▶ openarmx_torque_guard
```

For full launch workflows (simulation & real robot), see [`openarmx_bringup/README.md`](../openarmx_bringup/README.md).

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
