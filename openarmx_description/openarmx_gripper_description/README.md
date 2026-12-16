# openarmx_gripper_description

English | [简体中文](README_CN.md)

**Version**: `V6.1`

> **Detailed Technical Reference**: For full Xacro macro parameters, prismatic finger kinematics and mimic joints, TCP/grasp-center frames, `GripperHardware` `ros2_control` transport options (`shared_can` vs `standalone_can`), and isolation tests, see [REFERENCE.md](REFERENCE.md) ([中文详解](REFERENCE_CN.md)).

---

## 1. Package Overview

`openarmx_gripper_description` provides the standalone **parallel gripper URDF/Xacro model** (`openarmx_hand`), visual/collision meshes (including the J8 **OB00** actuator `motor8`), inertial configuration, and `ros2_control` hardware interface macro for OpenArmX grippers.

It is strictly decoupled from arm and torso description assets so the gripper can be visualized, bench-tested on standalone CAN, or attached to any compatible flange.

---

## 2. Key Capabilities

- **Self-Contained End-Effector Assets**: Owns `hand`, `finger`, and `motor8` visual/collision meshes with zero dependency on arm or torso packages.
- **Standardized Tool & Grasp Frames**: Exports `${ee_prefix}hand_tcp`, `${ee_prefix}gripper_back_center`, and `${ee_prefix}gripper_front_center` directly under `${ee_prefix}hand`.
- **Symmetric Parallel Finger Kinematics**: Actuated prismatic `finger_joint1` (`[0.0, 0.044]` m) paired with mirrored mimic `finger_joint2`.
- **Flexible CAN Transport (`ros2_control`)**: Supports both `shared_can` (sharing the arm's CAN bus with `bus_divider`) and `standalone_can` (dedicated bench-test CAN bus) via `openarmx_hardware/GripperHardware`, plus `fake_components/GenericSystem` for simulation.

---

## 3. Architecture & Entrypoints

- **Reusable Macros**: `urdf/modules/gripper_macro.xacro` (`openarmx_gripper_module`) and `urdf/ros2_control/gripper.ros2_control.xacro` (`openarmx_gripper_ros2_control`).
- **Standalone Gripper Targets**: `urdf/standalone/left_gripper.urdf.xacro` (default `can1`, `standalone_can`) and `urdf/standalone/right_gripper.urdf.xacro` (default `can0`, `standalone_can`).
- **Assets**: `config/hand/openarmx_hand/` (`inertials.yaml`, `kinematics_link.yaml`) and `meshes/ee/openarmx_hand/{visual,collision}/`.

---

## 4. Quick Start

### 4.1 Standalone RViz Visualization (No Hardware Required)

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# Preview left gripper with interactive joint_state_publisher_gui
ros2 launch openarmx_gripper_description display_gripper.launch.py gripper:=left_gripper

# Preview right gripper
ros2 launch openarmx_gripper_description display_gripper.launch.py gripper:=right_gripper
```

### 4.2 Expand URDF via Xacro (Simulation & Real Hardware)

```bash
# Fake hardware (simulation)
xacro $(ros2 pkg prefix openarmx_gripper_description)/share/openarmx_gripper_description/urdf/standalone/right_gripper.urdf.xacro \
  ros2_control:=true use_fake_hardware:=true

# Real standalone CAN bench-test (right gripper OB00 motor_id=8 on can0, MIT mode)
xacro $(ros2 pkg prefix openarmx_gripper_description)/share/openarmx_gripper_description/urdf/standalone/right_gripper.urdf.xacro \
  ros2_control:=true use_fake_hardware:=false transport:=standalone_can \
  can_interface:=can0 motor_id:=8 can_fd:=false control_mode:=mit
```

---

## 5. Key Parameters

| Parameter | Default | Scope | Description |
| --- | --- | --- | --- |
| `gripper` | `"left_gripper"` | `display_gripper.launch.py` | Target standalone model: `left_gripper` or `right_gripper` |
| `launch_rviz` | `"true"` | `display_gripper.launch.py` | Launch RViz2 with `rviz/gripper_display.rviz` |
| `transport` | `"shared_can"` (macro) / `"standalone_can"` (standalone) | `gripper.ros2_control.xacro` | CAN transport mode: `shared_can` or `standalone_can` |
| `can_interface` / `motor_id` | `"can1"` (L) / `"can0"` (R), `"8"` | `gripper.ros2_control.xacro` | SocketCAN device and J8 OB00 motor CAN ID |
| `bus_divider` | `"5"` | `gripper.ros2_control.xacro` | Polling divider (`250 Hz / 5 = 50 Hz` in `shared_can`) |
| `control_mode` | `"mit"` | `gripper.ros2_control.xacro` | Gripper hardware mode (`mit` default, or explicit `csp`) |
| `use_fake_hardware` | `"false"` | `gripper.ros2_control.xacro` | Select `fake_components/GenericSystem` vs `openarmx_hardware/GripperHardware` |

For exact frame coordinates, finger limits, all macro arguments, and verification tests, see [REFERENCE.md](REFERENCE.md).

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
