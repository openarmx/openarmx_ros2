# openarmx_arm_description

English | [简体中文](README_CN.md)

**Version**: `V6.1`

> **Detailed Technical Reference**: For complete Xacro macro parameters, evaluated left/right joint limits, kinematic chain geometry, inertial YAML layout, and `ArmHardware` `ros2_control` specifications, see [REFERENCE.md](REFERENCE.md) ([中文详解](REFERENCE_CN.md)).

---

## 1. Package Overview

`openarmx_arm_description` provides the standalone **7-DOF arm URDF/Xacro model**, visual/collision meshes, inertial and kinematic YAML configurations, and `ros2_control` hardware interface macro for OpenArmX robotic arms (**OB04** on J1–J2, **OB03** on J3–J4, **OB00** on J5–J7).

It is strictly isolated from gripper and torso assets so single arms can be visualized, simulated, or integrated into custom mobile/humanoid platforms without pulling in body or end-effector dependencies.

---

## 2. Key Capabilities

- **Strict Asset Isolation**: Self-contained meshes (`link0..7` DAE/STL), kinematics, inertials, and joint limits with zero dependency on `openarmx_gripper_description` or `openarmx_integrated_description`.
- **Automatic Left/Right Mirroring**: `arm_macro.xacro` derives visual/collision reflection, inertial Y-mirroring, and J1/J2 limit offsets automatically from `arm_prefix` (`left_` vs `right_`).
- **Standardized Tool Flange Frames**: Exports `link7`, `link7_pico` (teleoperation/TCP reference orientation), and `tool` (`link7` ↔ gripper mating flange face, same orientation as `link7_pico` at `z = +0.0585 m` in `link7`) for direct downstream mounting of grippers or custom tools.
- **Mode-Aware `ros2_control` Integration**: `arm.ros2_control.xacro` binds `openarmx_hardware/ArmHardware` (`mit` / `csp` / `speed`) for real hardware or `fake_components/GenericSystem` for simulation.

---

## 3. Architecture & Entrypoints

- **Reusable Macros**: `urdf/modules/arm_macro.xacro` (`openarmx_arm_module`) and `urdf/ros2_control/arm.ros2_control.xacro` (`openarmx_arm_only_ros2_control`).
- **Standalone Arm Targets**: `urdf/standalone/left_arm.urdf.xacro` (default `can1`) and `urdf/standalone/right_arm.urdf.xacro` (default `can0`).
- **Parameter Source of Truth**: Five YAML files under `config/arm/openarmx/` (`joint_limits.yaml`, `inertials.yaml`, `kinematics.yaml`, `kinematics_link.yaml`, `kinematics_offset.yaml`).

---

## 4. Quick Start

### 4.1 Standalone RViz Visualization (No Hardware Required)

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# Preview left 7-DOF arm with interactive joint_state_publisher_gui
ros2 launch openarmx_arm_description display_arm.launch.py arm:=left_arm

# Preview right 7-DOF arm
ros2 launch openarmx_arm_description display_arm.launch.py arm:=right_arm
```

### 4.2 Expand URDF via Xacro (Simulation & Real Hardware)

```bash
# Fake hardware (simulation)
xacro $(ros2 pkg prefix openarmx_arm_description)/share/openarmx_arm_description/urdf/standalone/right_arm.urdf.xacro \
  ros2_control:=true use_fake_hardware:=true

# Real SocketCAN hardware (right arm on can0, MIT mode)
xacro $(ros2 pkg prefix openarmx_arm_description)/share/openarmx_arm_description/urdf/standalone/right_arm.urdf.xacro \
  ros2_control:=true use_fake_hardware:=false can_interface:=can0 can_fd:=false control_mode:=mit
```

---

## 5. Key Parameters

| Parameter | Default | Scope | Description |
| --- | --- | --- | --- |
| `arm` | `"left_arm"` | `display_arm.launch.py` | Target standalone model: `left_arm` or `right_arm` |
| `launch_rviz` | `"true"` | `display_arm.launch.py` | Launch RViz2 with `rviz/arm_display.rviz` |
| `arm_prefix` | `"left_"` / `"right_"` | Standalone Xacro | Joint/link prefix; determines mirror reflection & J1/J2 offsets |
| `ros2_control` | `"false"` | Standalone Xacro | Include `<ros2_control>` hardware block |
| `use_fake_hardware` | `"false"` | `arm.ros2_control.xacro` | Select `fake_components/GenericSystem` vs `openarmx_hardware/ArmHardware` |
| `can_interface` / `can_fd` | `"can1"` (L) / `"can0"` (R), `"false"` | `arm.ros2_control.xacro` | SocketCAN device and CAN-FD flag |
| `control_mode` | `"mit"` | `arm.ros2_control.xacro` | Hardware control mode: `mit`, `csp`, or `speed` |

For exact evaluated left/right joint limits, all macro arguments, kinematic transforms, and Pinocchio verification, see [REFERENCE.md](REFERENCE.md).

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
