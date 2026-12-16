# openarmx_integrated_description

[English](README.md) | 简体中文

**版本**：`V6.1`

> **完整技术详解**：躯干与整机装配全部 Xacro 参数、J8 夹爪 MIT 模式隔离规则、`bimanual.urdf.xacro` / `openarmx.urdf.xacro` / `humanoid_stub.urdf.xacro` 装配结构、启动参数及 Pinocchio/URDF 自动化回归测试，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)（[English Reference](REFERENCE.md)）。

---

## 一、功能包简介

`openarmx_integrated_description` 提供 OpenArmX **躯干底座描述模块**（`openarmx_body_link0`）与**整机模块化装配入口**，将 `openarmx_arm_description` 与 `openarmx_gripper_description` 组合为完整的双臂、单臂、异构末端或人形扩展整机模型（J1–J2 **OB04**、J3–J4 **OB03**、J5–J7 与 J8 夹爪 **OB00**）。

---

## 二、核心特性

- **模块化灵活装配**：通过 `enable_left_arm`、`enable_right_arm`、`left_ee_type`、`right_ee_type` 按需组合躯干、左右 7 轴臂与左右夹爪，零冗余网格复制。
- **四块独立 `ros2_control` 拓扑**：最多生成 4 个独立 `<ros2_control>` 硬件块（左臂、右臂、左夹爪、右夹爪），支持按侧独立指定控制模式、CAN 口与传输方式。
- **J8 夹爪控制模式强隔离**：夹爪硬件块默认严格保持 `mit` 模式，绝不隐式继承手臂的 `control_mode`（手臂运行 `csp` 或 `speed` 时，夹爪仍稳定保持 `mit`，除非显式指定 `gripper_control_mode`）。
- **免 GUI 与交互式双可视化入口**：提供 `display_openarmx.launch.py`（内置自动让渡 `/joint_states` 的 `static_joint_state_publisher.py`）与 `display_module.launch.py`（带 `joint_state_publisher_gui` 滑块预览任意模块）。
- **自动化回归验证**：`test/test_modular_descriptions.py` 自动验证模块隔离性、网格完整性、异构/人形装配、MoveIt2 Xacro 展开与 Pinocchio RNEA 动力学求解。

---

## 三、架构与组成

- **躯干模块**：`urdf/modules/body_macro.xacro`（`openarmx_body_module`，导出 `openarmx_body_link0`、`openarmx_body_left_mount`、`openarmx_body_right_mount`）。
- **整机装配入口**：
  - `urdf/assemblies/bimanual.urdf.xacro`：模块化双臂装配（`<robot name="openarmx_bimanual">`）；
  - `urdf/assemblies/humanoid_stub.urdf.xacro`：将双臂上肢挂载至 `pelvis_upper_mount` 下肢接口；
  - `urdf/robot/openarmx.urdf.xacro`：统一整机入口，同时支持 `bimanual:=true` 与 `bimanual:=false`（供 `openarmx_bringup` 调用）。

---

## 四、快速启动

### 4.1 整机 RViz 可视化（默认免 GUI 模式）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# 完整双臂 + 夹爪可视化（内置 30 Hz 静态零位发布器，无需 joint_state_publisher_gui）
ros2 launch openarmx_integrated_description display_openarmx.launch.py \
  arm_type:=openarmx bimanual:=true hand:=true

# 单臂无夹爪预览
ros2 launch openarmx_integrated_description display_openarmx.launch.py \
  arm_type:=openarmx bimanual:=false hand:=false
```

### 4.2 模块化交互预览（带 `joint_state_publisher_gui`）

```bash
# 预览双臂整机（亦可选：left_arm | right_arm | left_gripper | right_gripper）
ros2 launch openarmx_integrated_description display_module.launch.py module:=bimanual

# 异构末端组合（左臂裸法兰 + 右臂装配夹爪）
ros2 launch openarmx_integrated_description display_module.launch.py \
  module:=bimanual left_ee_type:=none right_ee_type:=openarmx_hand
```

### 4.3 通过 Xacro 展开整机 URDF（仿真与真机）

```bash
# 仿真模式双臂 URDF
xacro $(ros2 pkg prefix openarmx_integrated_description)/share/openarmx_integrated_description/urdf/robot/openarmx.urdf.xacro \
  bimanual:=true ros2_control:=true use_fake_hardware:=true

# 真机模式双臂 URDF（can1=左臂，can0=右臂，CAN 2.0，MIT）
xacro $(ros2 pkg prefix openarmx_integrated_description)/share/openarmx_integrated_description/urdf/robot/openarmx.urdf.xacro \
  bimanual:=true ros2_control:=true use_fake_hardware:=false can_fd:=false \
  left_can_interface:=can1 right_can_interface:=can0 control_mode:=mit
```

---

## 五、关键参数一览

| 参数名 | 默认值 | 所属文件 | 说明 |
| --- | --- | --- | --- |
| `arm_type` | *（必填）* | `display_openarmx.launch.py` | 机器人模型名称（`openarmx`） |
| `bimanual` / `hand` | `"true"` / `"true"` | `display_openarmx.launch.py` | 双臂/单臂切换；是否装配 J8 夹爪 |
| `module` | `"bimanual"` | `display_module.launch.py` | `left_arm` / `right_arm` / `left_gripper` / `right_gripper` / `bimanual` |
| `enable_left_arm` / `enable_right_arm` | `"true"` / `"true"` | `bimanual.urdf.xacro` / `openarmx.urdf.xacro` | 分别开关左右臂装配 |
| `left_ee_type` / `right_ee_type` | `"openarmx_hand"` | `bimanual.urdf.xacro` | 分别指定左右末端类型（`openarmx_hand` 或 `none`） |
| `lower_body_slot` | `"none"` | `bimanual.urdf.xacro` | 设为 `"humanoid_stub"` 时挂载至 `pelvis_upper_mount` |
| `left_control_mode` / `right_control_mode` | `"mit"` | `bimanual.urdf.xacro` | 左右臂独立硬件控制模式（`mit`/`csp`/`speed`） |
| `gripper_control_mode` | `"mit"` | `bimanual.urdf.xacro` / `openarmx.urdf.xacro` | 显式夹爪模式（默认 `mit`，不继承手臂模式） |

完整参数清单、`static_joint_state_publisher.py` 行为说明及全部 7 项 pytest 回归测试，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
