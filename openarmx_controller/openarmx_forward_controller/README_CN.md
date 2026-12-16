# openarmx_forward_controller

[English](README.md) | 简体中文

**版本**：`V6.1`

> **完整技术详解**：完整算法原理、实时控制链路、全部参数表、96 维状态遥测结构、适配器机制与测试套件，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)（[English Reference](REFERENCE.md)）。

---

## 一、功能包简介

`openarmx_forward_controller` 是 OpenArmX 自研的 **250 Hz 实时 7 轴关节空间前馈位置/速度控制器插件**（`openarmx_forward_controller/OpenArmXForwardCommandController`），以及配套的 MIT 关节轨迹适配器与夹爪中继节点（`mit_trajectory_adapter`、`mit_trajectory_topic_adapter`、`legacy_gripper_relay.py`、`legacy_position_splitter`）。

它负责驱动 OpenArmX 7 轴机械臂（J1–J2 **OB04**、J3–J4 **OB03**、J5–J7 与 J8 夹爪 **OB00**），原生支持 **MIT**、**CSP**、**Speed** 三种硬件控制模式。

---

## 二、核心架构与运行机制

1. **三通道输入与实时校验**：同时支持简化数组 `~/commands`、完整轨迹参考 `~/joint_reference`（`JointReference7`）与 MIT 全参数直控 `~/mit_full_commands`（`MitFullCommand7`）。所有指令在回调与 250 Hz `update()` 中双重校验限位、速度/加速度与发布者序号；超时自动切回安全位姿保持（MIT/CSP）或零速停机（Speed）。
2. **零堆分配 Pinocchio RNEA 前馈**：在 MIT 模式下实时计算重力与动力学前馈，经 `FeedforwardLimiter`（幅值限幅 + 变化率限速 + 最终 `max_effort` 硬钳位）平滑下发。
3. **无冲击激活与交接**：激活时自动读取硬件上一个有效指令位置（实测值 `±0.15 rad` 内）与前馈力矩作为初值，控制器切换瞬间末端无下坠。
4. **MIT 关节轨迹桥接**：`mit_trajectory_adapter` 接收标准 `FollowJointTrajectory` Action，使用三次/五次样条以 250 Hz 采样并通过 Bernstein 凸包算法压平贴边微过冲，流式下发至控制器执行。

---

## 三、快速启动（仿真与真机）

通常通过 `openarmx_bringup` 启动：

### 3.1 仿真模式（Fake 硬件）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# 四合一统一控制栈（默认 MIT + 仿真，启动后 FPC 默认激活）
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=mit execution:=unified

# 仅启动前馈关节控制器（同样支持 csp / speed）
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=mit execution:=forward
```

### 3.2 真机模式（SocketCAN）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# 双臂真机（can1 = 左臂，can0 = 右臂，CAN 2.0）
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false can_fd:=false \
  left_can_interface:=can1 right_can_interface:=can0 \
  control_mode:=mit execution:=unified
```

### 3.3 快速下发一条关节目标

```bash
# 右臂 7 轴关节目标（单位：rad）
ros2 topic pub --once /right_forward_position_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.3, 0.0, 0.0, 0.0]}"
```

---

## 四、关键参数一览

| 参数名 | 默认值 | 支持动态修改 | 说明 |
| --- | --- | --- | --- |
| `control_mode` | `"mit"` | 否 | 硬件模式：`mit` / `csp` / `speed` |
| `rnea_enable` | `true` | 是 | 开启 Pinocchio RNEA 重力与动力学前馈（MIT） |
| `feedforward_scale` | `0.8` | 是 | 前馈力矩缩放系数（`[0.0, 2.0]`） |
| `feedforward_effort_limit` | `[20, 20, 7, 7, 2, 2, 2]` | 是 | 内部前馈单轴力矩上限（Nm） |
| `feedforward_slew_rate` | `[8, 8, 4, 4, 2, 2, 2]` | 是 | 内部前馈力矩变化率上限（Nm/s） |
| `command_timeout_s` | `0.1` | 是 | 指令看门狗超时（`(0.0, 1.0]` s），超时自动保持 |
| `kp_joint1`..`kp_joint7` | `150`（J1–4），`50`（J5–7） | 是 | MIT 运行时刚度增益（OB04/OB03/OB00） |
| `kd_joint1`..`kd_joint7` | `15`（J1/2/4），`20`（J3），`2.5`（J5–7） | 是 | MIT 运行时阻尼增益 |
| `torque_guard_enable` | `false` | 否 | 绑定硬件 `torque_guard_*` 状态接口并启用保护联锁 |

完整参数、接口定义、样条边界压平原理与测试命令，请查阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
