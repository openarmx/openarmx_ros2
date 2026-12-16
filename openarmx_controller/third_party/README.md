# openarmx_controller/third_party

English | [简体中文](README_CN.md)

**Version**: `V6.1`

> **Detailed Technical Reference**: For full C++ virtual API signatures, KDL vs Pinocchio implementation comparison, bimanual chain-extraction behavior, local workspace fixes, plugin XMLs, and GMock test commands, see [REFERENCE.md](REFERENCE.md) ([中文详解](REFERENCE_CN.md)).

---

## 1. Overview

`openarmx_controller/third_party` bundles three vendored upstream `ros-controls` kinematics packages (`Apache License 2.0`) required by `openarmx_cartesian_trajectory_controller` on ROS 2 Humble:

| Package | Version | Role | Exported `pluginlib` Class |
| --- | --- | --- | --- |
| `kinematics_interface` | `0.4.3` | Abstract C++ kinematics plugin base class (`kinematics_interface::KinematicsInterface`) | *(base interface)* |
| `kinematics_interface_kdl` | `0.4.3` | Orocos KDL single-chain FK, Jacobian, and damped-least-squares IK plugin | `kinematics_interface_kdl/KinematicsInterfaceKDL` |
| `kinematics_interface_pinocchio` | `0.0.1` | Pinocchio full-model FK, frame Jacobian, and LDLT damped IK plugin | `kinematics_interface_pinocchio/KinematicsInterfacePinocchio` |

All documentation for these three packages is consolidated in this directory (`README*.md` and `REFERENCE*.md`).

---

## 2. Key Capabilities

- **ROS 2 Humble ABI Alignment**: Supplies the Humble-compatible 2-argument `initialize(parameters_interface, end_effector_name)` `KinematicsInterface` base class and plugins directly in the workspace without depending on newer ROS 2 distributions.
- **Pluggable Kinematics Backends**: Enables `openarmx_cartesian_trajectory_controller` to load kinematics solvers dynamically via `pluginlib` (`kinematics.plugin_package` + `kinematics.plugin_name`).
- **Chain-Level KDL & Full-Model Pinocchio**:
  - `kinematics_interface_kdl` extracts the exact single kinematic chain from URDF root to `end_effector_name` (7 DOF per arm on OpenArmX bimanual URDFs) and is the default backend for `openarmx_cartesian_trajectory_controller`.
  - `kinematics_interface_pinocchio` builds the full URDF Pinocchio model with LDLT normal-equation solving and includes local workspace fixes for root-frame initialization ordering and `allFinite()` numeric guards.

---

## 3. Quick Start & Build

### 3.1 Build All Three Packages

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select kinematics_interface kinematics_interface_kdl kinematics_interface_pinocchio \
  --parallel-workers 2 --event-handlers status-
```

### 3.2 Run Unit Tests (GMock)

```bash
colcon build --packages-select kinematics_interface kinematics_interface_kdl kinematics_interface_pinocchio \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/kinematics_interface_kdl --output-on-failure
ctest --test-dir build/kinematics_interface_pinocchio --output-on-failure
```

### 3.3 Configure in `openarmx_cartesian_trajectory_controller`

```yaml
right_cartesian_trajectory_controller:
  ros__parameters:
    kinematics:
      plugin_package: kinematics_interface
      plugin_name: kinematics_interface_kdl/KinematicsInterfaceKDL
      base: openarmx_body_link0
      tip: openarmx_right_link7_pico
      alpha: 0.01
```

---

## 4. Key Parameters

| Parameter | Default | Read By | Description |
| --- | --- | --- | --- |
| `robot_description` | *(required)* | KDL & Pinocchio | Full URDF XML string read from the controller node parameter interface |
| `alpha` | `0.000005` | KDL & Pinocchio | Damped least-squares regularization term in $(J^T J + \alpha I)^{-1} J^T \Delta x$ |
| `base` | `model_.frames[0].name` | Pinocchio only | Optional root frame name returning identity transform |

For complete C++ API definitions, algorithmic differences, and integration guidelines, see [REFERENCE.md](REFERENCE.md).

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
