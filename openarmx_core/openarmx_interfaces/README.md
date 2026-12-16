# openarmx_interfaces

English | [简体中文](README_CN.md)

**Version**: `V6.1`

> **Detailed Technical Reference**: For exact field-by-field IDL definitions, constants, SI units, producer/consumer contracts, and C++/Python usage examples for all 6 messages, 5 services, and 1 action, see [REFERENCE.md](REFERENCE.md) ([中文详解](REFERENCE_CN.md)).

---

## 1. Package Overview

`openarmx_interfaces` defines the shared **ROS 2 messages, services, and actions** (`rosidl_interface_packages`) used across `openarmx_hardware`, `openarmx_controller`, `openarmx_bringup`, RViz panels, and secondary-development applications for OpenArmX 7-DOF arms (**OB04** J1–J2, **OB03** J3–J4, **OB00** J5–J7 and J8 gripper).

---

## 2. Key Interface Groups

- **Real-Time 7-DOF Joint Control Messages (`msg/`)**:
  - `JointReference7`: Mode-neutral atomic `{position, velocity, acceleration}` reference with joint names, `source_stamp`, `sequence`, `active`, and `validity_timeout_s`.
  - `MitFullCommand7`: Expert MIT direct 5-parameter `{position, velocity, kp, kd, effort}` command (bypasses internal RNEA).
  - `JointTrajectoryPoint7`, `MitJointCommand7`, `MitJointReference7`: Auxiliary/compatibility 7-DOF reference messages.
- **Safety & Protection Interfaces**:
  - `TorqueGuardStatus` (msg) & `TorqueGuardControl` (srv): Real-time 8-state overload telemetry and coordinator handshake (`HEARTBEAT`, `CLEANUP_CONFIRMED`, `RELEASE`, `LINKED_STOP`).
  - `RecoverMotor` (srv): Operator-confirmed single-motor fault clear/re-enable and global re-arm.
  - `Watchdog` (srv): Read/write ORIBOT CAN command watchdog (`CAN_TIMEOUT`).
- **Motor Parameter Services**:
  - `MotorParameterDirectory` (srv) & `MotorFilterParameter` (srv): Reviewed per-joint catalog lookup and whitelisted `READ` / `WRITE` / `SAVE` access for J1–J7 (`OB04`/`OB03`/`OB00`).
- **Cartesian Trajectory Action**:
  - `FollowCartesianTrajectory` (action): Multi-waypoint Cartesian trajectory execution with `allow_partial_execution`, `completed_points`, and structured error reporting.

---

## 3. Quick Start & Build

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_interfaces --parallel-workers 2 --event-handlers status-
source install/setup.bash

# Inspect any interface definition from CLI
ros2 interface list | grep openarmx_interfaces
ros2 interface show openarmx_interfaces/msg/JointReference7
ros2 interface show openarmx_interfaces/action/FollowCartesianTrajectory
```

For exact field layouts, constants, and C++/Python examples, see [REFERENCE.md](REFERENCE.md).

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
