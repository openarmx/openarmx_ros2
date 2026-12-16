# openarmx_integrated_description

English | [简体中文](README_CN.md)

**Version**: `V6.1`

> **Detailed Technical Reference**: For full torso/assembly Xacro arguments, J8 MIT control-mode invariance, `bimanual.urdf.xacro` / `openarmx.urdf.xacro` / `humanoid_stub.urdf.xacro` composition details, launch parameters, and automated Pinocchio/URDF regression tests, see [REFERENCE.md](REFERENCE.md) ([中文详解](REFERENCE_CN.md)).

---

## 1. Package Overview

`openarmx_integrated_description` provides the **torso/body description module** (`openarmx_body_link0`) and **system-level modular robot assemblies** that compose `openarmx_arm_description` and `openarmx_gripper_description` into complete bimanual, single-arm, heterogeneous end-effector, or humanoid-mounted OpenArmX robots (**OB04** J1–J2, **OB03** J3–J4, **OB00** J5–J7 and J8 gripper).

---

## 2. Key Capabilities

- **Modular Composition**: Assembles body, left/right 7-DOF arms, and optional left/right grippers via `enable_left_arm`, `enable_right_arm`, `left_ee_type`, and `right_ee_type` without duplicating arm or gripper meshes.
- **Independent 4-Block `ros2_control` Topology**: Generates up to 4 independent `<ros2_control>` blocks (left arm, right arm, left gripper, right gripper) with per-side `control_mode`, CAN interface, and transport settings.
- **Strict J8 Gripper Control-Mode Isolation**: Gripper hardware blocks default strictly to `mit` and never inherit arm `control_mode` (e.g., running arms in `csp` or `speed` keeps J8 in `mit` unless explicitly overridden).
- **Zero-GUI & Interactive RViz Launch Tools**: Ships both `display_openarmx.launch.py` (with auto-yielding `static_joint_state_publisher.py`) and `display_module.launch.py` (interactive `joint_state_publisher_gui` for any module).
- **Automated Regression Suite**: `test/test_modular_descriptions.py` verifies strict package isolation, mesh existence, heterogeneous/humanoid assemblies, MoveIt2 Xacro expansion, and Pinocchio RNEA evaluation.

---

## 3. Architecture & Entrypoints

- **Body Module**: `urdf/modules/body_macro.xacro` (`openarmx_body_module`, exporting `openarmx_body_link0`, `openarmx_body_left_mount`, `openarmx_body_right_mount`).
- **System Assemblies**:
  - `urdf/assemblies/bimanual.urdf.xacro`: Modular bimanual assembly (`<robot name="openarmx_bimanual">`).
  - `urdf/assemblies/humanoid_stub.urdf.xacro`: Mounts the bimanual upper body onto `pelvis_upper_mount`.
  - `urdf/robot/openarmx.urdf.xacro`: Unified robot entrypoint supporting both `bimanual:=true` and `bimanual:=false` (used by `openarmx_bringup`).

---

## 4. Quick Start

### 4.1 Visualize Full Bimanual Robot (Default Zero-GUI Mode)

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# Full bimanual OpenArmX with grippers (static 30 Hz joint states, no GUI required)
ros2 launch openarmx_integrated_description display_openarmx.launch.py \
  arm_type:=openarmx bimanual:=true hand:=true

# Single-arm visualization without gripper
ros2 launch openarmx_integrated_description display_openarmx.launch.py \
  arm_type:=openarmx bimanual:=false hand:=false
```

### 4.2 Interactive Module Visualization (`joint_state_publisher_gui`)

```bash
# Bimanual assembly (or select: left_arm | right_arm | left_gripper | right_gripper)
ros2 launch openarmx_integrated_description display_module.launch.py module:=bimanual

# Heterogeneous configuration (bare left arm + gripper on right arm)
ros2 launch openarmx_integrated_description display_module.launch.py \
  module:=bimanual left_ee_type:=none right_ee_type:=openarmx_hand
```

### 4.3 Expand Assembly for Simulation or Real Hardware

```bash
# Fake hardware bimanual URDF
xacro $(ros2 pkg prefix openarmx_integrated_description)/share/openarmx_integrated_description/urdf/robot/openarmx.urdf.xacro \
  bimanual:=true ros2_control:=true use_fake_hardware:=true

# Real SocketCAN bimanual URDF (can1=left, can0=right, MIT)
xacro $(ros2 pkg prefix openarmx_integrated_description)/share/openarmx_integrated_description/urdf/robot/openarmx.urdf.xacro \
  bimanual:=true ros2_control:=true use_fake_hardware:=false can_fd:=false \
  left_can_interface:=can1 right_can_interface:=can0 control_mode:=mit
```

---

## 5. Key Parameters

| Parameter | Default | Scope | Description |
| --- | --- | --- | --- |
| `arm_type` | *(required)* | `display_openarmx.launch.py` | Robot model selector (`openarmx`) |
| `bimanual` / `hand` | `"true"` / `"true"` | `display_openarmx.launch.py` | Dual-arm vs single-arm; include J8 grippers |
| `module` | `"bimanual"` | `display_module.launch.py` | `left_arm`, `right_arm`, `left_gripper`, `right_gripper`, or `bimanual` |
| `enable_left_arm` / `enable_right_arm` | `"true"` / `"true"` | `bimanual.urdf.xacro` / `openarmx.urdf.xacro` | Toggle individual arms in assembly |
| `left_ee_type` / `right_ee_type` | `"openarmx_hand"` | `bimanual.urdf.xacro` | Per-side end-effector (`openarmx_hand` or `none`) |
| `lower_body_slot` | `"none"` | `bimanual.urdf.xacro` | Set `"humanoid_stub"` to mount on `pelvis_upper_mount` |
| `left_control_mode` / `right_control_mode` | `"mit"` | `bimanual.urdf.xacro` | Independent arm hardware control modes (`mit`/`csp`/`speed`) |
| `gripper_control_mode` | `"mit"` | `bimanual.urdf.xacro` / `openarmx.urdf.xacro` | Explicit J8 gripper mode (`mit` default; never inherits arm mode) |

For the complete argument reference, `static_joint_state_publisher.py` behavior, and all 7 automated pytest checks, see [REFERENCE.md](REFERENCE.md).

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
