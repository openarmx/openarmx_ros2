# openarmx_gripper_description

[English](README.md) | 简体中文

**版本**：`V6.1`

> **完整技术详解**：全部 Xacro 宏参数、平动手指运动学与随动关节定义、TCP 与抓取中心坐标系、`GripperHardware` `ros2_control` 传输模式（`shared_can` / `standalone_can`）与隔离测试，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)（[English Reference](REFERENCE.md)）。

---

## 一、功能包简介

`openarmx_gripper_description` 提供 OpenArmX **平行夹爪独立 URDF/Xacro 模型**（`openarmx_hand`）、视觉与碰撞网格（含 J8 **OB00** 驱动电机 `motor8`）、惯性参数配置及 `ros2_control` 硬件接口宏。

该功能包与机械臂及躯干描述资源完全解耦，可独立开展 RViz 预览、独立 CAN 台架测试或挂载至任意兼容法兰。

---

## 二、核心特性

- **末端资源独立封装**：完整自包含 `hand`、`finger`、`motor8` 视觉与碰撞网格，无机械臂或躯干包依赖。
- **标准工具与抓取坐标系**：在 `${ee_prefix}hand` 下统一导出 `${ee_prefix}hand_tcp`、`${ee_prefix}gripper_back_center` 与 `${ee_prefix}gripper_front_center`。
- **对称平行手指结构**：主动平动关节 `finger_joint1`（行程 `[0.0, 0.044]` m）配合镜像随动关节 `finger_joint2`。
- **灵活 CAN 传输模式（`ros2_control`）**：通过 `openarmx_hardware/GripperHardware` 支持 `shared_can`（与机械臂共用 CAN 总线并按 `bus_divider` 分频）与 `standalone_can`（独立台架总线），仿真模式支持 `fake_components/GenericSystem`。

---

## 三、架构与组成

- **可复用宏定义**：`urdf/modules/gripper_macro.xacro`（`openarmx_gripper_module`）与 `urdf/ros2_control/gripper.ros2_control.xacro`（`openarmx_gripper_ros2_control`）。
- **独立夹爪入口**：`urdf/standalone/left_gripper.urdf.xacro`（默认 `can1`、`standalone_can`）与 `urdf/standalone/right_gripper.urdf.xacro`（默认 `can0`、`standalone_can`）。
- **核心配置与网格**：`config/hand/openarmx_hand/`（`inertials.yaml`、`kinematics_link.yaml`）及 `meshes/ee/openarmx_hand/{visual,collision}/`。

---

## 四、快速启动

### 4.1 独立 RViz 可视化（无需硬件）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# 预览独立左夹爪（附带 joint_state_publisher_gui 滑块）
ros2 launch openarmx_gripper_description display_gripper.launch.py gripper:=left_gripper

# 预览独立右夹爪
ros2 launch openarmx_gripper_description display_gripper.launch.py gripper:=right_gripper
```

### 4.2 通过 Xacro 展开 URDF（仿真与真机）

```bash
# 仿真模式（Fake 硬件）
xacro $(ros2 pkg prefix openarmx_gripper_description)/share/openarmx_gripper_description/urdf/standalone/right_gripper.urdf.xacro \
  ros2_control:=true use_fake_hardware:=true

# 真机独立 CAN 台架测试（右夹爪 OB00 motor_id=8，can0，MIT 模式）
xacro $(ros2 pkg prefix openarmx_gripper_description)/share/openarmx_gripper_description/urdf/standalone/right_gripper.urdf.xacro \
  ros2_control:=true use_fake_hardware:=false transport:=standalone_can \
  can_interface:=can0 motor_id:=8 can_fd:=false control_mode:=mit
```

---

## 五、关键参数一览

| 参数名 | 默认值 | 所属文件 | 说明 |
| --- | --- | --- | --- |
| `gripper` | `"left_gripper"` | `display_gripper.launch.py` | 独立预览目标：`left_gripper` 或 `right_gripper` |
| `launch_rviz` | `"true"` | `display_gripper.launch.py` | 是否启动 RViz2（加载 `rviz/gripper_display.rviz`） |
| `transport` | 宏默认 `"shared_can"` / 独立入口 `"standalone_can"` | `gripper.ros2_control.xacro` | CAN 传输方式：`shared_can` 或 `standalone_can` |
| `can_interface` / `motor_id` | 左 `can1` / 右 `can0`，`8` | `gripper.ros2_control.xacro` | SocketCAN 网卡名与 J8 OB00 电机 ID |
| `bus_divider` | `"5"` | `gripper.ros2_control.xacro` | 总线分频（`shared_can` 下 `250 Hz / 5 = 50 Hz`） |
| `control_mode` | `"mit"` | `gripper.ros2_control.xacro` | 夹爪控制模式（默认 `mit`，可显式指定 `csp`） |
| `use_fake_hardware` | `"false"` | `gripper.ros2_control.xacro` | 切换 `fake_components/GenericSystem` 与 `openarmx_hardware/GripperHardware` |

完整坐标系坐标、手指限位、宏参数与隔离测试说明，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
