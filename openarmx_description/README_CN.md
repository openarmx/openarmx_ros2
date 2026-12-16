# openarmx_description

[English](README.md) | 简体中文

**版本**：`V6.1`

## 一、模型描述层概述

`openarmx_description` 是 `openarmx_ros2` 的**模块化机器人模型描述层目录**（汇总 3 个独立 ROS 2 描述功能包，本身不作为独立功能包编译）。该目录为 OpenArmX 7 轴双臂机器人平台（J1–J2 **OB04**、J3–J4 **OB03**、J5–J7 与 J8 夹爪 **OB00**）提供解耦的 URDF/Xacro 运动学建模、可视化与碰撞网格、动力学惯性参数、关节限位及 `ros2_control` 硬件接口描述。

---

## 二、功能包组成

每个功能包根目录均提供两套中英双语技术文档：
- **功能概览（`README.md` / `README_CN.md`）**：介绍功能包定位、核心特性、模块结构、快速可视化启动方式与主要参数；
- **技术详解（`REFERENCE.md` / `REFERENCE_CN.md`）**：提供完整目录结构、Xacro 宏参数表、实际生效关节限位、坐标系定义、`ros2_control` 硬件标签、启动参数与自动化测试说明。

| 功能包名称 | 定位 | 核心职责 | 功能概览 | 技术详解 |
| --- | --- | --- | --- | --- |
| `openarmx_arm_description` | 7 轴机械臂模块 | 提供独立左右 7 轴机械臂 URDF/Xacro（`arm_macro.xacro`）、视觉与碰撞网格（`link0..7`）、运动学/惯性/限位 YAML、`openarmx_hardware/ArmHardware` 硬件接口宏及 `display_arm.launch.py`。 | [README_CN.md](openarmx_arm_description/README_CN.md) \| [EN](openarmx_arm_description/README.md) | [REFERENCE_CN.md](openarmx_arm_description/REFERENCE_CN.md) \| [EN](openarmx_arm_description/REFERENCE.md) |
| `openarmx_gripper_description` | 平行夹爪模块 | 提供独立左右平行夹爪 URDF/Xacro（`gripper_macro.xacro`）、网格（`hand`、`finger`、`motor8`）、TCP 与抓取中心坐标系、`openarmx_hardware/GripperHardware` 硬件接口宏及 `display_gripper.launch.py`。 | [README_CN.md](openarmx_gripper_description/README_CN.md) \| [EN](openarmx_gripper_description/README.md) | [REFERENCE_CN.md](openarmx_gripper_description/REFERENCE_CN.md) \| [EN](openarmx_gripper_description/REFERENCE.md) |
| `openarmx_integrated_description` | 躯干与整机装配 | 提供躯干底座模块（`openarmx_body_link0`）、双臂/单臂/异构末端/人形扩展装配（`bimanual.urdf.xacro`、`openarmx.urdf.xacro`、`humanoid_stub.urdf.xacro`）、RViz 可视化启动脚本及 URDF/Pinocchio 回归测试。 | [README_CN.md](openarmx_integrated_description/README_CN.md) \| [EN](openarmx_integrated_description/README.md) | [REFERENCE_CN.md](openarmx_integrated_description/REFERENCE_CN.md) \| [EN](openarmx_integrated_description/REFERENCE.md) |

---

## 三、模块化装配架构

```text
openarmx_arm_description        （7 轴机械臂连杆/关节、网格、ArmHardware ros2_control）
        │
        ├──▶ openarmx_integrated_description
        │       ├── urdf/modules/body_macro.xacro            （躯干基座与左右肩安装法兰）
        │       ├── urdf/assemblies/bimanual.urdf.xacro      （模块化双臂装配）
        │       ├── urdf/assemblies/humanoid_stub.urdf.xacro （下肢/骨盆接口扩展）
        │       └── urdf/robot/openarmx.urdf.xacro           （统一双臂/单臂机器人入口）
        │
openarmx_gripper_description    （J8 夹爪连杆/关节、motor8 网格、GripperHardware ros2_control）
```

完整控制栈的仿真与真机启动流程请参阅 [`openarmx_bringup/README_CN.md`](../openarmx_bringup/README_CN.md)。

---

## 📞 联系我们

### 成都长数机器人有限公司
**Chengdu Changshu Robotics Co., Ltd.**

| 联系方式 | 信息 |
|---------|------|
| 📧 邮箱 | openarmrobot@gmail.com |
| 📱 电话/微信 | +86-17746530375 |
| 🌐 官网 | https://openarmx.com/ |
| 🌐 文档 | http://docs.openarmx.com/ |
| 📍 地址 | 天津市西青区・稻潮机器人体验基地（明日之城）・天津市人形机器人中心 |
| 👤 联系人 | 王先生 |
