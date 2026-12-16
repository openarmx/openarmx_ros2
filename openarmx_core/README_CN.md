# openarmx_core

[English](README.md) | 简体中文

**版本**：`V6.1`

## 一、核心层概述

`openarmx_core` 是 `openarmx_ros2` 的**底层驱动、硬件抽象、实时安全核心与 ROS 2 接口层目录**（汇总 4 个独立 ROS 2 功能包，本身不作为独立功能包编译）。它位于 `openarmx_controller` 之下，负责通过 Linux SocketCAN（CAN 2.0 / CAN-FD）将 ROS 2 / `ros2_control` 与 OpenArmX 7 轴双臂硬件（J1–J2 **OB04**、J3–J4 **OB03**、J5–J7 与 J8 夹爪 **OB00**）直接贯通。

---

## 二、功能包组成

每个功能包根目录均提供两套中英双语技术文档：
- **功能概览（`README.md` / `README_CN.md`）**：说明功能包定位、核心特性、架构组成、快速编译与使用方式及关键参数；
- **技术详解（`REFERENCE.md` / `REFERENCE_CN.md`）**：提供完整目录结构、通信协议 / C++ 接口 / ROS 2 消息与服务定义、遥测格式与自动化测试。

| 功能包名称 | 定位 | 核心职责 | 功能概览 | 技术详解 |
| --- | --- | --- | --- | --- |
| `openarmx_can` | SocketCAN 与 ORIBOT 电机协议库 | C++17 SocketCAN 驱动（`CANSocket` + `flock` 独占锁）、ORIBOT 29 位扩展帧编解码（`OB04`/`OB03`/`OB00`）、`ReceiveEpoch`、有界收帧、`OpenArmX` 设备封装及总线配置/诊断工具。 | 系统预编译 `.deb` 安装包 | 系统预编译 `.deb` 安装包 |
| `openarmx_control_core` | 共享实时动力学与力矩护栏核心 | 无框架依赖 C++17 零堆分配 Pinocchio `Dynamics`（RNEA + 惯性半正定校验）以及纯头文件固定尺寸 `TorqueGuard` / `StopReference` 安全保护状态机。 | [README_CN.md](openarmx_control_core/README_CN.md) \| [EN](openarmx_control_core/README.md) | [REFERENCE_CN.md](openarmx_control_core/REFERENCE_CN.md) \| [EN](openarmx_control_core/REFERENCE.md) |
| `openarmx_hardware` | `ros2_control` 硬件接口插件 | 模块化 `ArmHardware`、`GripperHardware` 与 `TorqueGuardTestSystem` 插件、两层 250 Hz `CanBusScheduler`、`TorqueGuardRuntime`、`MotorFaultHold`、`AdaptiveGrasp`、实时遥测与参数/恢复服务。 | [README_CN.md](openarmx_hardware/README_CN.md) \| [EN](openarmx_hardware/README.md) | [REFERENCE_CN.md](openarmx_hardware/REFERENCE_CN.md) \| [EN](openarmx_hardware/REFERENCE.md) |
| `openarmx_interfaces` | 共享 ROS 2 接口定义 | 定义 6 种消息（`JointReference7`、`MitFullCommand7`、`TorqueGuardStatus` 等）、5 种服务（`RecoverMotor`、`Watchdog`、`TorqueGuardControl`、`MotorFilterParameter`、`MotorParameterDirectory`）与 1 种 Action（`FollowCartesianTrajectory`）。 | [README_CN.md](openarmx_interfaces/README_CN.md) \| [EN](openarmx_interfaces/README.md) | [REFERENCE_CN.md](openarmx_interfaces/REFERENCE_CN.md) \| [EN](openarmx_interfaces/REFERENCE.md) |

---

## 三、底层运行时架构

```text
  openarmx_controller / openarmx_tools / MoveIt2 / 上层应用节点
         │                                       ▲
         │ openarmx_interfaces（msg/srv/action）  │ 250 Hz command_interfaces_ / state_interfaces_
         ▼                                       ▼
  openarmx_hardware（ArmHardware、GripperHardware、CanBusScheduler、TorqueGuardRuntime、MotorFaultHold）
         ├───────────────────────────────────────┤
         ▼                                       ▼
  openarmx_control_core（Pinocchio Dynamics、     openarmx_can（CANSocket、ReceiveEpoch、
                         TorqueGuard、StopRef）                 ORIBOT OB04/OB03/OB00 协议）
                                                         │
                                                         ▼
                                               Linux SocketCAN (can0 / can1)
```

完整控制栈的仿真与真机启动方式请参阅 [`openarmx_bringup/README_CN.md`](../openarmx_bringup/README_CN.md)。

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
