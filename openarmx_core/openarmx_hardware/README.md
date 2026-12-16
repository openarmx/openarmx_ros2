# openarmx_hardware

English | [简体中文](README_CN.md)

**Version**: `V6.1`

> **Detailed Technical Reference**: For full `CanBusScheduler` two-layer 250 Hz arbitration, startup handshake, `MotorFaultHold`, `TorqueGuardRuntime`, `AdaptiveGrasp`, complete URDF & ROS 2 parameter tables, all 14 telemetry topic schemas, all 7 services, and all 6 CTest suites, see [REFERENCE.md](REFERENCE.md) ([中文详解](REFERENCE_CN.md)).

---

## 1. Package Overview

`openarmx_hardware` implements OpenArmX's **modular `ros2_control` `SystemInterface` hardware plugins** and offline motor parameter service for 7-DOF bimanual arms (**OB04** J1–J2, **OB03** J3–J4, **OB00** J5–J7) and J8 **OB00** parallel grippers over Linux SocketCAN:

| Exported Plugin / Executable | Role |
| --- | --- |
| `openarmx_hardware/ArmHardware` | Strictly 7-DOF arm plugin supporting `mit`, `csp`, and `speed` modes, `TorqueGuardRuntime`, `MotorFaultHold`, and single-motor recovery |
| `openarmx_hardware/GripperHardware` | Strictly 1-DOF J8 `OB00` gripper plugin supporting `shared_can` / `standalone_can`, `mit` (default) / explicit `csp`, and `AdaptiveGrasp` stall relief |
| `openarmx_hardware/TorqueGuardTestSystem` | Gated offline fake hardware plugin (`OPENARMX_GUARD_TESTING=1`) running production `TorqueGuardRuntime` without CAN sockets |
| `openarmx_motor_parameter_service` | Standalone executable for offline read/write/save of whitelisted ORIBOT parameters while `ros2_control` is stopped |

---

## 2. Key Capabilities

- **Process-Wide Shared CAN Bus Arbitration (`CanBusScheduler`)**: Single SocketCAN instance per interface (`can0` / `can1`) with two-layer 250 Hz time-sliced scheduling — Layer 1 serves J1–J7 every 4 ms while Layer 2 schedules J8 / end-effector motors in tail slots (`bus_divider = 5` → 50 Hz, keeping CAN 2.0 bus load at `60.0% ≤ 65%`).
- **Deterministic Startup Handshake & Inactive Write Protection**: Establishes an empty-queue `ReceiveEpoch`, preserves drive `LIMIT_CUR`, verifies zero faults and URDF bounds before enabling, and blocks motion TX whenever hardware is inactive.
- **Fault Pause, Bounded Hold & Isolated Single-Motor Recovery**: Latches first-cause fault/TX failures across arms, deactivates motion controllers while keeping healthy joints held via bounded RNEA (`MotorFaultHold`), and provides operator-confirmed `~/recover_motor` (single-axis clear/enable requiring 3 consecutive clean `pattern=2` frames + global `REARM_CONTROL`).
- **Hardware-Level `TorqueGuardRuntime`**: Executes real-time 8-state overload monitoring, `StopReference` braking, and MIT total-torque output bounding (`torque_guard_output_limit_nm`) directly inside `read()`/`write()`.
- **Rich Diagnostics & Parameter Nodes**: Background parameter nodes (`openarmx_{prefix}hardware_params` & `openarmx_{prefix}gripper_hardware_params`) publish torque, temperature, motor health, bus stats, cycle traces, and safety alerts.

---

## 3. Quick Start

### 3.1 Launch via `openarmx_bringup` (Simulation & Real Robot)

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# Simulation (GenericSystem fake hardware)
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=mit execution:=unified

# Real bimanual robot (can1 = left, can0 = right, CAN 2.0, MIT)
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false can_fd:=false \
  left_can_interface:=can1 right_can_interface:=can0 \
  control_mode:=mit execution:=unified
```

### 3.2 Build & Run Automated Unit Tests (6 CTest Targets)

```bash
colcon build --packages-select openarmx_hardware \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarmx_hardware --output-on-failure
```

### 3.3 Common Runtime CLI Operations

```bash
# Inspect live motor health & safety alert
ros2 topic echo --once /openarmx_right_hardware_params/motor_health
ros2 topic echo --once /openarmx_right_hardware_params/safety_alert

# Read CAN watchdog configuration (20000 ticks ≈ 1 s)
ros2 service call /openarmx_right_hardware_params/watchdog \
  openarmx_interfaces/srv/Watchdog "{write: false, enabled: false, timeout_ticks: 0}"
```

---

## 4. Key Parameters (URDF & Runtime Defaults)

| Parameter | Default | Scope | Description |
| --- | --- | --- | --- |
| `can_interface` / `can_fd` | `"can1"` / `"false"` | URDF `<hardware>` | SocketCAN device and CAN-FD flag |
| `control_mode` | `"mit"` | URDF `<hardware>` | Arm: `mit`/`csp`/`speed`; Gripper: `mit` (default) or explicit `csp` |
| `transport` / `bus_divider` | `"shared_can"` / `5` | `GripperHardware` | Shared vs standalone CAN and Layer-2 polling divider (`[1, 50]`) |
| `kp_joint1..4` / `kp_joint5..7` | `150.0` / `50.0` | `hardware_params` | Runtime MIT stiffness gains (OB04/OB03 vs OB00) |
| `kd_joint1,2,4` / `kd_joint3` / `kd_joint5..7` | `15.0` / `20.0` / `2.5` | `hardware_params` | Runtime MIT damping gains |
| `kp_gripper` / `kd_gripper` | `50.0` / `2.5` | `gripper_hardware_params` | Runtime J8 OB00 gripper MIT gains (aliases `kp_joint8`/`kd_joint8`) |
| `torque_guard_enable` | `"false"` | URDF `<hardware>` | Enable real-time `TorqueGuardRuntime` (MIT/CSP only) |

For complete parameter tables, telemetry schemas, service contracts, and all 6 CTest targets, see [REFERENCE.md](REFERENCE.md).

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
