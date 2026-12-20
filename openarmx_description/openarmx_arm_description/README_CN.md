# openarmx_arm_description

[English](README.md) | 简体中文

**版本**：`V6.1`

> **完整技术详解**：全部 Xacro 宏参数、左右臂实际生效关节限位、运动链坐标变换、惯性参数配置及 `ArmHardware` `ros2_control` 规范，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)（[English Reference](REFERENCE.md)）。

---

## 一、功能包简介

`openarmx_arm_description` 提供 OpenArmX **7 轴机械臂独立 URDF/Xacro 模型**、视觉与碰撞网格、运动学/惯性/限位 YAML 配置文件及 `ros2_control` 硬件接口宏，适配关节电机 **OB04**（J1–J2）、**OB03**（J3–J4）与 **OB00**（J5–J7）。

该功能包与夹爪、躯干资源严格解耦，可在不引入躯干或末端夹爪依赖的情况下单独完成可视化、仿真或第三方平台集成。

---

## 二、核心特性

- **资源严格隔离**：完整自包含 `link0..7` 视觉/碰撞网格、运动学、惯性与关节限位，不依赖 `openarmx_gripper_description` 或 `openarmx_integrated_description`。
- **左右臂自动镜像**：`arm_macro.xacro` 根据 `arm_prefix`（`left_` / `right_`）自动处理网格镜像、质心 Y 轴镜像以及 J1/J2 限位偏置。
- **标准末端法兰坐标系**：同时导出 `link7`、`link7_pico`（遥操作/TCP 参考姿态）与 `tool`（`link7` 与夹爪对接法兰面，姿态与 `link7_pico` 一致、位于 `link7` 的 `z = +0.0585 m` 处），便于下游挂载夹爪或自定义末端工具。
- **多模式 `ros2_control` 硬件集成**：`arm.ros2_control.xacro` 支持真机插件 `openarmx_hardware/ArmHardware`（`mit` / `csp` / `speed`）与仿真插件 `fake_components/GenericSystem`。

---

## 三、架构与组成

- **可复用宏定义**：`urdf/modules/arm_macro.xacro`（`openarmx_arm_module`）与 `urdf/ros2_control/arm.ros2_control.xacro`（`openarmx_arm_only_ros2_control`）。
- **独立单臂入口**：`urdf/standalone/left_arm.urdf.xacro`（默认 `can1`）与 `urdf/standalone/right_arm.urdf.xacro`（默认 `can0`）。
- **核心参数配置**：位于 `config/arm/openarmx/` 下的 5 份 YAML（`joint_limits.yaml`、`inertials.yaml`、`kinematics.yaml`、`kinematics_link.yaml`、`kinematics_offset.yaml`）。

---

## 四、快速启动

### 4.1 独立 RViz 可视化（无需硬件）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# 预览独立左臂（自动附带 joint_state_publisher_gui 关节滑块）
ros2 launch openarmx_arm_description display_arm.launch.py arm:=left_arm

# 预览独立右臂
ros2 launch openarmx_arm_description display_arm.launch.py arm:=right_arm
```

### 4.2 通过 Xacro 展开 URDF（仿真与真机）

```bash
# 仿真模式（Fake 硬件）
xacro $(ros2 pkg prefix openarmx_arm_description)/share/openarmx_arm_description/urdf/standalone/right_arm.urdf.xacro \
  ros2_control:=true use_fake_hardware:=true

# 真机模式（右臂 can0，CAN 2.0，MIT 模式）
xacro $(ros2 pkg prefix openarmx_arm_description)/share/openarmx_arm_description/urdf/standalone/right_arm.urdf.xacro \
  ros2_control:=true use_fake_hardware:=false can_interface:=can0 can_fd:=false control_mode:=mit
```

---

## 五、关键参数一览

| 参数名 | 默认值 | 所属文件 | 说明 |
| --- | --- | --- | --- |
| `arm` | `"left_arm"` | `display_arm.launch.py` | 独立预览目标：`left_arm` 或 `right_arm` |
| `launch_rviz` | `"true"` | `display_arm.launch.py` | 是否启动 RViz2（加载 `rviz/arm_display.rviz`） |
| `arm_prefix` | `"left_"` / `"right_"` | 独立单臂 Xacro | 连杆与关节命名前缀，决定左右镜像与 J1/J2 限位偏置 |
| `ros2_control` | `"false"` | 独立单臂 Xacro | 是否生成 `<ros2_control>` 硬件接口块 |
| `use_fake_hardware` | `"false"` | `arm.ros2_control.xacro` | 切换 `fake_components/GenericSystem` 与 `openarmx_hardware/ArmHardware` |
| `can_interface` / `can_fd` | 左 `can1` / 右 `can0`，`false` | `arm.ros2_control.xacro` | SocketCAN 网卡名称与 CAN-FD 开关 |
| `control_mode` | `"mit"` | `arm.ros2_control.xacro` | 硬件控制模式：`mit` / `csp` / `speed` |

左右臂精确生效关节限位、全部宏参数、运动链变换及硬件接口细节，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
