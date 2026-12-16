# openarmx_controller

[English](README.md) | 简体中文

**版本**：`V6.1`

## 一、控制层概述

`openarmx_controller` 是 `openarmx_ros2` 的**核心控制层目录**（汇总全部控制器功能包，本身不作为独立 ROS 2 功能包编译）。它位于 `openarmx_core`（`openarmx_hardware` / `openarmx_can`）之上，包含 **5 个自研控制器功能包**与 `third_party/` 运动学插件库，为 OpenArmX 7 轴双臂机械臂（J1–J2 **OB04**、J3–J4 **OB03**、J5–J7 与 J8 夹爪 **OB00**）在 **MIT**、**CSP**、**Speed** 三种模式下提供关节实时控制、笛卡尔实时控制、笛卡尔轨迹执行、四合一无冲击动态切换与力矩安全护栏协调能力。

---

## 二、功能包组成

每个自研功能包根目录下均提供两套中英双语技术文档：
- **功能概览（`README.md` / `README_CN.md`）**：说明功能包定位、设计背景、核心机制、快速启动方式与关键配置参数；
- **技术详解（`REFERENCE.md` / `REFERENCE_CN.md`）**：系统阐述内部原理、算法与机制、完整参数表、ROS 2 接口、二次开发示例与测试套件。

| 功能包名称 | 定位 | 核心职责 | 功能概览 | 技术详解 |
| --- | --- | --- | --- | --- |
| `openarmx_forward_controller` | 关节实时前馈控制 & MIT 关节轨迹 | 250 Hz 7 轴关节前馈控制器（支持 `MIT`/`CSP`/`Speed`），内置 Pinocchio RNEA 动力学前馈、`FeedforwardLimiter`、无冲击交接，以及 MIT 关节轨迹适配器（`mit_trajectory_adapter`）与夹爪中继（`legacy_gripper_relay.py`）。 | [README_CN.md](openarmx_forward_controller/README_CN.md) \| [EN](openarmx_forward_controller/README.md) | [REFERENCE_CN.md](openarmx_forward_controller/REFERENCE_CN.md) \| [EN](openarmx_forward_controller/REFERENCE.md) |
| `openarmx_cartesian_controller` | 250 Hz 笛卡尔实时控制 | 进程内 250 Hz `ros2_control` 插件，支持 Pose/Twist/Wrench 三通道输入、可切换 `dls`/`qp`/`fd` 三求解器、二阶临界阻尼整形、笛卡尔刹车曲线与 MIT 低速齿槽/摩擦补偿，覆盖 `MIT`/`CSP`/`Speed`。 | [README_CN.md](openarmx_cartesian_controller/README_CN.md) \| [EN](openarmx_cartesian_controller/README.md) | [REFERENCE_CN.md](openarmx_cartesian_controller/REFERENCE_CN.md) \| [EN](openarmx_cartesian_controller/REFERENCE.md) |
| `openarmx_cartesian_trajectory_controller` | 笛卡尔轨迹控制（CSP） | 继承自 JTC 的 `ros2_control` 插件，对 `MultiDOFJointTrajectory` 做三次 Hermite + SLERP 插值与微分逆解，内置执行前全轨迹限位/奇异预览，支持 `strict` 与 `best_effort` 双校验模式。 | [README_CN.md](openarmx_cartesian_trajectory_controller/README_CN.md) \| [EN](openarmx_cartesian_trajectory_controller/README.md) | [REFERENCE_CN.md](openarmx_cartesian_trajectory_controller/REFERENCE_CN.md) \| [EN](openarmx_cartesian_trajectory_controller/REFERENCE.md) |
| `openarmx_controller_mux` | 四合一动态无冲击切换器 | 每臂独立仲裁节点（`controller_mux_node`），在关节实时、笛卡尔实时、关节轨迹、笛卡尔轨迹四条通道间实现零代理开销快路径、严格不抢占仲裁与无下坠原子切换。 | [README_CN.md](openarmx_controller_mux/README_CN.md) \| [EN](openarmx_controller_mux/README.md) | [REFERENCE_CN.md](openarmx_controller_mux/REFERENCE_CN.md) \| [EN](openarmx_controller_mux/REFERENCE.md) |
| `openarmx_torque_guard` | 力矩安全护栏协调层 | 非实时协调器（`torque_guard_coordinator`）、CSP 轨迹入口门控（`torque_guard_trajectory_gate`）与限缓存 `GuardedJointTrajectoryController`，与硬件层实时力矩监测/刹停闭环握手。 | [README_CN.md](openarmx_torque_guard/README_CN.md) \| [EN](openarmx_torque_guard/README.md) | [REFERENCE_CN.md](openarmx_torque_guard/REFERENCE_CN.md) \| [EN](openarmx_torque_guard/REFERENCE.md) |
| `third_party/` | 第三方运动学接口库 | 内置上游 `ros-controls` 的 `kinematics_interface`、`kinematics_interface_kdl`、`kinematics_interface_pinocchio`，供 `openarmx_cartesian_trajectory_controller` 在 Humble 下使用。 | [README_CN.md](third_party/README_CN.md) \| [EN](third_party/README.md) | [REFERENCE_CN.md](third_party/REFERENCE_CN.md) \| [EN](third_party/REFERENCE.md) |

---

## 三、控制层在 `execution:=unified` 中的协同关系

```text
  MoveIt2 / RViz 面板 / VR 遥操作 / 二次开发脚本 / VLA
       │
       ├── 关节实时 (~/commands, ~/joint_reference) ──┐
       ├── 笛卡尔实时 (~/target_pose/twist/wrench) ───┤──▶ openarmx_controller_mux（直通零代理、
       ├── 关节轨迹 Action ───────────────────────────┤    严格不抢占仲裁、无下坠原子切换）
       └── 笛卡尔轨迹 Action / Topic ─────────────────┘
                                │
             ┌──────────────────┼──────────────────┬────────────────────────┐
             ▼                  ▼                  ▼                        ▼
  openarmx_forward_controller  openarmx_cartesian_controller  openarmx_cartesian_trajectory_controller  Guarded JTC / 官方 JTC
             └──────────────────┴──────────────────┴────────────────────────┘
                                │  250 Hz 进程内硬件 command_interfaces_ / state_interfaces_
                                ▼
             openarmx_hardware + openarmx_control_core（实时力矩护栏） ◀──▶ openarmx_torque_guard
```

完整的仿真与真机启动方式请参阅 [`openarmx_bringup/README_CN.md`](../openarmx_bringup/README_CN.md)。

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
