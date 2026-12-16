# openarmx_core

English | [简体中文](README_CN.md)

**Version**: `V6.1`

## 1. Overview

`openarmx_core` is the **foundational runtime, driver, safety-core, and ROS 2 interface layer** of `openarmx_ros2` (a directory grouping four independent ROS 2 packages; not built as a standalone package). It sits directly beneath `openarmx_controller` and connects ROS 2 / `ros2_control` to OpenArmX 7-DOF bimanual hardware (**OB04** on J1–J2, **OB03** on J3–J4, **OB00** on J5–J7 and J8 gripper) over Linux SocketCAN (CAN 2.0 / CAN-FD).

---

## 2. Sub-Packages

Each sub-package includes two layers of bilingual documentation at its root directory:
- **Package Overview (`README.md` / `README_CN.md`)**: Package role, key capabilities, architecture, quick build/usage instructions, and primary parameters.
- **Technical Reference (`REFERENCE.md` / `REFERENCE_CN.md`)**: Complete directory layout, wire protocols / C++ APIs / message & service schemas, telemetry formats, and automated tests.

| Sub-Package | Role | Core Responsibility | Overview | Technical Reference |
| --- | --- | --- | --- | --- |
| `openarmx_can` | SocketCAN & ORIBOT Motor Protocol | C++17 SocketCAN driver (`CANSocket` + `flock` lock), ORIBOT 29-bit extended-frame encoder/decoder (`OB04`/`OB03`/`OB00`), `ReceiveEpoch`, bounded frame draining, `OpenArmX` device APIs, and bus setup/audit utilities. | Pre-compiled `.deb` package | Pre-compiled `.deb` package |
| `openarmx_control_core` | Shared RT Dynamics & Torque Guard Core | Framework-agnostic C++17 zero-allocation Pinocchio `Dynamics` (RNEA + PSD inertia validation) and header-only `TorqueGuard` / `StopReference` fixed-size protection state machine. | [README.md](openarmx_control_core/README.md) \| [中文](openarmx_control_core/README_CN.md) | [REFERENCE.md](openarmx_control_core/REFERENCE.md) \| [中文](openarmx_control_core/REFERENCE_CN.md) |
| `openarmx_hardware` | `ros2_control` Hardware Plugins | Modular `ArmHardware`, `GripperHardware`, and `TorqueGuardTestSystem` plugins, two-layer 250 Hz `CanBusScheduler`, `TorqueGuardRuntime`, `MotorFaultHold`, `AdaptiveGrasp`, live telemetry, and parameter/recovery services. | [README.md](openarmx_hardware/README.md) \| [中文](openarmx_hardware/README_CN.md) | [REFERENCE.md](openarmx_hardware/REFERENCE.md) \| [中文](openarmx_hardware/REFERENCE_CN.md) |
| `openarmx_interfaces` | Shared ROS 2 IDL Interfaces | 6 messages (`JointReference7`, `MitFullCommand7`, `TorqueGuardStatus`, etc.), 5 services (`RecoverMotor`, `Watchdog`, `TorqueGuardControl`, `MotorFilterParameter`, `MotorParameterDirectory`), and 1 action (`FollowCartesianTrajectory`). | [README.md](openarmx_interfaces/README.md) \| [中文](openarmx_interfaces/README_CN.md) | [REFERENCE.md](openarmx_interfaces/REFERENCE.md) \| [中文](openarmx_interfaces/REFERENCE_CN.md) |

---

## 3. Layered Runtime Architecture

```text
  openarmx_controller / openarmx_tools / MoveIt2 / User Nodes
         │                                       ▲
         │ openarmx_interfaces (msg/srv/action)   │ 250 Hz command_interfaces_ / state_interfaces_
         ▼                                       ▼
  openarmx_hardware  (ArmHardware, GripperHardware, CanBusScheduler, TorqueGuardRuntime, MotorFaultHold)
         ├───────────────────────────────────────┤
         ▼                                       ▼
  openarmx_control_core (Pinocchio Dynamics,      openarmx_can (CANSocket, ReceiveEpoch,
                         TorqueGuard, StopRef)                  ORIBOT OB04/OB03/OB00 protocol)
                                                         │
                                                         ▼
                                               Linux SocketCAN (can0 / can1)
```

For full control stack launch workflows (simulation & real robot), see [`openarmx_bringup/README.md`](../openarmx_bringup/README.md).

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
