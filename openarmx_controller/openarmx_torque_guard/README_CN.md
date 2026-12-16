# openarmx_torque_guard

[English](README.md) | 简体中文

**版本**：`V6.1`

> **完整技术详解**：实时层与非实时层职责划分、8 态安全状态机、`per_arm` / `both_arms` 跨臂联动、`torque_guard_trajectory_gate` 清理栅栏、`GuardedJointTrajectoryController`、全量参数/接口表与测试工具，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)（[English Reference](REFERENCE.md)）。

---

## 一、功能包简介

`openarmx_torque_guard` 是 OpenArmX 的**力矩安全护栏非实时协调与受保护轨迹功能包**，面向 7 轴双臂机械臂（J1–J2 **OB04** 峰值 120 Nm、J3–J4 **OB03** 峰值 60 Nm、J5–J7 **OB00** 峰值 14 Nm）。

该功能包包含 3 个核心组件，与 `openarmx_control_core` / `openarmx_hardware` 中的 250 Hz 实时硬件监测与制动层闭环配合：

1. **`torque_guard_coordinator`**：50 Hz 故障闭锁（fail-closed）协调节点，负责心跳保活、控制器停用/清理握手、`per_arm` / `both_arms` 联动停机以及安全恢复激活。
2. **`torque_guard_trajectory_gate`**：CSP 轨迹公开入口门控节点，将所有 Action 与 Topic 轨迹统一追踪为可取消的后端 Action，提供可观测的清理完成栅栏（`~/cleanup_ready`）。
3. **`openarmx_torque_guard/GuardedJointTrajectoryController`**：继承自官方 `JointTrajectoryController` 的轻量插件，在不修改任何系统 APT 软件包的前提下，将私有后端 Action 结果缓存上限收紧至 `2.0 s`，防止高频 Topic→Action 流式下发引发内存增长。

---

## 二、设计背景与核心特性

过载检测与物理制动必须在 250 Hz 实时硬件层（`openarmx_hardware` + `openarmx_control_core`）内零延迟完成；而安全取消排队轨迹、停用并重激活 `ros2_control` 控制器、双臂联动停机以及防止恢复瞬间重放历史轨迹，则需要非实时 ROS 2 服务与 Action 编排。

`openarmx_torque_guard` 基于**故障闭锁（fail-closed）**原则实现该非实时协调闭环：心跳断流、状态超时、清理未确认或控制器切换失败时，硬件层始终保持安全锁存。

---

## 三、核心架构与运行机制

1. **硬件实时监测与刹停**：硬件层监测各关节实测力矩，一旦持续 `>= limit_nm * trip_ratio`（默认 `0.90`）达 `trip_duration_s`（`0.10 s`），立刻切入 `STOPPING`，用 `StopReference` 接管输出平滑减速并保持，直到全部关节停止且力矩持续低于 `limit_nm * release_ratio`（`0.85`）满 `release_duration_s`（`1.0 s`）。
2. **协调器清理与跨臂联动**：事件触发后，`torque_guard_coordinator` 先排空 CSP 轨迹门控、停用当前活跃控制器（在 `both_arms` 模式下同步向对侧臂发送 `LINKED_STOP`），再向硬件发送 `CLEANUP_CONFIRMED`。
3. **无时限物理等待与安全恢复**：无限期等待实测高负载消退（`physically_ready == true`），满足后重新激活控制器、发送 `RELEASE` 并确认进入 `READY`；若是电机故障、反馈超时、刹停超时、心跳丢失或超限等不可恢复故障，硬件直接锁存 `LOCKED`，必须重启控制栈。

---

## 四、快速启动（仿真与真机）

> 请始终通过 `openarmx_bringup` 启用力矩护栏，不要单独启动 `torque_guard_coordinator`，也不要直接向私有后端 `{side}_torque_guard_jtc` 发指令。

### 4.1 仿真模式（Fake `TorqueGuardTestSystem`）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=mit execution:=unified \
  torque_guard_enable:=true torque_guard_scope:=per_arm
```

### 4.2 真机模式（SocketCAN）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false can_fd:=false \
  left_can_interface:=can1 right_can_interface:=can0 \
  control_mode:=mit execution:=unified \
  torque_guard_enable:=true torque_guard_scope:=both_arms \
  torque_guard_trip_ratio:=0.90 torque_guard_release_ratio:=0.85
```

### 4.3 监控力矩护栏实时状态

```bash
ros2 topic echo /openarmx_right_hardware_params/torque_guard_status
```

---

## 五、关键参数一览

| 参数 / 启动参数 | 默认值 | 所属层级 | 说明 |
| --- | --- | --- | --- |
| `torque_guard_enable` | `false` | Bringup | 启用实时硬件护栏 + 协调器 + 受保护 CSP 门控 |
| `scope` / `torque_guard_scope` | `"per_arm"` | 协调器 | `"per_arm"`（单臂隔离）或 `"both_arms"`（双臂联动停机与同步恢复） |
| `torque_guard_trip_ratio` / `release_ratio` | `0.90` / `0.85` | 硬件层 | OB04/OB03/OB00 峰值力矩（`120/60/14 Nm`）的触发/恢复滞回比例 |
| `torque_guard_trip_duration_s` / `release_duration_s` | `0.10` s / `1.0` s | 硬件层 | 持续过载触发时长 / 恢复安全驻留时长 |
| `guard_backend_result_timeout_s` | `2.0` s | `GuardedJTC` | 配置期只读的私有 Action 结果缓存超时（`[0.5, 30.0]` s） |

完整状态机、全量参数、ROS 2 接口、诊断探针与测试命令，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
