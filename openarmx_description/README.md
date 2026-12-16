# openarmx_description

English | [简体中文](README_CN.md)

**Version**: `V6.1`

## 1. Overview

`openarmx_description` is the **modular robot model description layer** of `openarmx_ros2` (a directory grouping three independent ROS 2 packages; not built as a standalone package). It provides the URDF/Xacro kinematics, collision/visual meshes, inertial parameters, joint limits, and `ros2_control` hardware interface definitions for the OpenArmX 7-DOF bimanual platform (**OB04** on J1–J2, **OB03** on J3–J4, **OB00** on J5–J7 and J8 gripper).

---

## 2. Sub-Packages

Each sub-package includes two layers of bilingual documentation at its root directory:
- **Package Overview (`README.md` / `README_CN.md`)**: Package role, key capabilities, architecture, quick visualization/launch commands, and primary parameters.
- **Technical Reference (`REFERENCE.md` / `REFERENCE_CN.md`)**: Complete directory tree, Xacro macro APIs, evaluated joint limits, kinematic frames, `ros2_control` definitions, launch arguments, and verification tests.

| Sub-Package | Role | Core Responsibility | Overview | Technical Reference |
| --- | --- | --- | --- | --- |
| `openarmx_arm_description` | 7-DOF Arm Module | Standalone left/right 7-DOF arm URDF/Xacro (`arm_macro.xacro`), visual/collision meshes (`link0..7`), kinematics/inertials/joint limits YAML, `openarmx_hardware/ArmHardware` `ros2_control` macro, and `display_arm.launch.py`. | [README.md](openarmx_arm_description/README.md) \| [中文](openarmx_arm_description/README_CN.md) | [REFERENCE.md](openarmx_arm_description/REFERENCE.md) \| [中文](openarmx_arm_description/REFERENCE_CN.md) |
| `openarmx_gripper_description` | Parallel Gripper Module | Standalone left/right parallel gripper URDF/Xacro (`gripper_macro.xacro`), meshes (`hand`, `finger`, `motor8`), TCP & grasp center frames, `openarmx_hardware/GripperHardware` `ros2_control` macro, and `display_gripper.launch.py`. | [README.md](openarmx_gripper_description/README.md) \| [中文](openarmx_gripper_description/README_CN.md) | [REFERENCE.md](openarmx_gripper_description/REFERENCE.md) \| [中文](openarmx_gripper_description/REFERENCE_CN.md) |
| `openarmx_integrated_description` | Torso & System Assemblies | Body/torso module (`openarmx_body_link0`), full bimanual / single-arm / heterogeneous / humanoid-stub assemblies (`bimanual.urdf.xacro`, `openarmx.urdf.xacro`, `humanoid_stub.urdf.xacro`), RViz launch tools, and automated URDF/Pinocchio regression tests. | [README.md](openarmx_integrated_description/README.md) \| [中文](openarmx_integrated_description/README_CN.md) | [REFERENCE.md](openarmx_integrated_description/REFERENCE.md) \| [中文](openarmx_integrated_description/REFERENCE_CN.md) |

---

## 3. Modular Composition Architecture

```text
openarmx_arm_description        (7-DOF arm links/joints, meshes, ArmHardware ros2_control)
        │
        ├──▶ openarmx_integrated_description
        │       ├── urdf/modules/body_macro.xacro            (torso & left/right shoulder mounts)
        │       ├── urdf/assemblies/bimanual.urdf.xacro      (modular bimanual assembly)
        │       ├── urdf/assemblies/humanoid_stub.urdf.xacro (pelvis mount extension)
        │       └── urdf/robot/openarmx.urdf.xacro           (unified bimanual/single-arm entrypoint)
        │
openarmx_gripper_description    (J8 gripper links/joints, motor8 mesh, GripperHardware ros2_control)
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
