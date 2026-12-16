# openarmx_controller_mux

[English](README.md) | 简体中文

**版本**：`V6.1`

> **完整技术详解**：完整状态机仲裁规则、零代理实时快路径、`STRICT` 原子切换与失步自愈、方案 A 零下坠无冲击交接、待机 TF2 位姿发布、全量参数/接口表、JSON 状态格式与单元测试，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)（[English Reference](REFERENCE.md)）。

---

## 一、功能包简介

`openarmx_controller_mux` 是 OpenArmX 自研的 **四合一单臂控制器动态仲裁切换节点**（`controller_mux_node`）。用户在 `execution:=unified` 模式下无需手动调用 `ros2 control switch_controllers`，向任意控制通道发布指令即可在四类控制器之间安全切换：

1. **关节实时控制**（`forward_position_controller`）
2. **笛卡尔实时控制**（`cartesian_controller`）
3. **关节轨迹执行**（`FollowJointTrajectory` Action）
4. **笛卡尔轨迹执行**（`FollowCartesianTrajectory` Action / CSP 原始 Topic）

支持 OpenArmX 7 轴机械臂（J1–J2 **OB04**、J3–J4 **OB03**、J5–J7 **OB00**）的 **MIT**、**CSP**、**Speed** 三种硬件模式。

---

## 二、设计背景与核心特性

`ros2_control` 同一时刻仅允许单个控制器独占单臂硬件命令接口。若缺少统一仲裁层，上层 MoveIt2、RViz 面板、VR 遥操作与二次开发脚本并发控制时，易出现手动切换繁琐、轨迹执行中途被其他通道抢占冲突、单发指令在切换窗口丢失以及切换瞬间末端重力下坠等问题。

`openarmx_controller_mux` 针对上述场景提供以下核心能力：

- **零代理实时快路径**：目标实时控制器已激活时，指令直达控制器，**0 µs 转发代理开销**。
- **严格不抢占仲裁**：轨迹 Action 执行中，或另一路实时流仍在 `idle_release_s`（默认 `0.30 s`）活跃期内，竞争通道一律拒收。
- **方案 A 零下坠无冲击交接**：结合单周期 `STRICT` 原子切换 + 就绪栅栏 + 控制器级位置/力矩驻留，即使在高举姿态下切换，末端下坠亦 `< 1 mm`。
- **首帧重放与待机位姿发布**：切换就绪后自动重放触发切换的首帧实时指令，确保单发指令不丢失；在 `cartesian_controller` 待机期间以 50 Hz 通过 TF2 代发 `current_pose`，避免 VR 客户端阻塞等待初始位姿。

---

## 三、核心架构与运行机制

1. **旁路监听与 Action 托管**：以 `ignore_local_publications = true` 旁路监听实时指令话题，并托管对外统一的关节/笛卡尔轨迹 Action Server。
2. **原子切换与失步自愈**：在独立工作线程调用 `controller_manager/switch_controller`（`strictness = STRICT`）；若因故障暂停或手动 CLI 切换导致状态失步，自动调用 `list_controllers` 同步真实活跃列表并重试一次。
3. **就绪栅栏与重放**：等待新激活控制器输出新鲜遥测心跳（`readiness_wait_ms = 40 ms`）后，再重放缓存的触发消息或转发下游 Action 目标。

---

## 四、快速启动（仿真与真机）

通过 `openarmx_bringup` 选择 `execution:=unified` 时，系统自动为每条机械臂启动一个 `controller_mux_node`：

### 4.1 仿真模式（Fake 硬件）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=mit execution:=unified
```

### 4.2 真机模式（SocketCAN）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false can_fd:=false \
  left_can_interface:=can1 right_can_interface:=can0 \
  control_mode:=mit execution:=unified
```

### 4.3 查看切换器实时状态

```bash
ros2 topic echo /right_controller_mux/status
```

---

## 五、关键参数一览

| 参数名 | 默认值 | 说明 |
| --- | --- | --- |
| `arm` | `"left"` | `"left"` 或 `"right"` |
| `control_mode` | `"mit"` | `"mit"` / `"csp"` / `"speed"` |
| `idle_release_s` | `0.30` s | 实时流静默多久后释放通道占用权 |
| `switch_timeout_s` | `1.0` s | `switch_controller` 服务调用超时 |
| `readiness_wait_ms` | `40` ms | 等待新控制器输出就绪心跳的最长时长 |
| `enable_raw_ctc_topic_trigger` | CSP 为 `true`，其余 `false` | 是否监听并自动切换原始 `<ctc>/cartesian_reference` 话题 |

全部 18 项参数、完整话题/Action/服务接线表、JSON 状态结构与单元测试，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
