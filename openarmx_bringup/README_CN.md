# openarmx_bringup

[English](README.md) | 简体中文

**版本**：`V6.1`

> **技术详解**：关于四合一统一架构原理、分阶段安全激活流程、全量启动参数表、模块化单臂/单夹爪启动、ROS 2 话题/Action/服务接口清单、脚本工具与 API 调用示例，请查阅 **[REFERENCE_CN.md](REFERENCE_CN.md)**（[English Reference](REFERENCE.md)）。

## 包简介

`openarmx_bringup` 是 OpenArmX 单臂与双臂机器人的**核心启动编排与控制器配置包**。

核心功能：
- **标准四合一统一控制栈**（`openarmx.control_v2.launch.py`，默认 `execution:=unified`）：基于 `openarmx_controller_mux` 实现**关节实时直控（Joint RT）**、**250 Hz 笛卡尔实时控制（Cartesian RT）**、**关节轨迹（JTC）**与**笛卡尔轨迹（CTC）**四通道并存与无扰自动切换。
- 同时支持**仿真（`GenericSystem` 虚拟硬件）**与**真机（SocketCAN 物理硬件）**，覆盖 `MIT`、`CSP`、`Speed` 三种电机控制模式（支持左右臂混用模式及夹爪独立 `MIT`/`CSP` 模式）。
- 提供可组合模块化启动（`launch/assemblies/bimanual.launch.py`、`launch/modules/{left,right}_{arm,gripper}.launch.py`）、笛卡尔/VR 快捷入口（`openarmx.cartesian.launch.py`、`openarmx.cartesian_vr.launch.py`）以及 MoveIt 兼容入口（`openarmx.bimanual.launch.py`）。

---

## 启动方式

先编译并加载 ROS 2 Humble 工作区：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_bringup
source install/setup.bash
```

### 一、仿真启动（虚拟硬件，无需连接实体机械臂）

#### 默认四合一统一仿真（MIT，双臂 + 夹爪 + RViz）

```bash
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=mit execution:=unified
```

#### CSP 或 Speed 模式仿真

```bash
# CSP 四合一统一仿真（支持关节实时、笛卡尔实时、JTC、CTC）
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=csp execution:=unified

# Speed 四合一统一仿真（支持关节实时与笛卡尔实时速度控制）
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=speed execution:=unified
```

#### 独立单臂或单夹爪仿真

```bash
ros2 launch openarmx_bringup launch/modules/left_arm.launch.py use_fake_hardware:=true
ros2 launch openarmx_bringup launch/modules/left_gripper.launch.py use_fake_hardware:=true
```

---

### 二、真机启动（实体 SocketCAN 硬件）

#### 启动前准备

配置 CAN 2.0 总线（1 Mbps；默认左臂 = `can1`，右臂 = `can0`）：

```bash
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can1 down 2>/dev/null || true
sudo ip link set can0 up type can bitrate 1000000
sudo ip link set can1 up type can bitrate 1000000
```

#### 双臂四合一真机启动（推荐）

```bash
# MIT 四合一统一架构（RNEA 重力前馈 + 250 Hz 笛卡尔实时 + MIT 关节/笛卡尔轨迹）
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false control_mode:=mit execution:=unified \
  left_can_interface:=can1 right_can_interface:=can0 can_fd:=false

# CSP 四合一统一架构
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false control_mode:=csp execution:=unified \
  left_can_interface:=can1 right_can_interface:=can0 can_fd:=false

# Speed 四合一统一架构
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false control_mode:=speed execution:=unified \
  left_can_interface:=can1 right_can_interface:=can0 can_fd:=false
```

#### 单臂真机或双臂混模启动

```bash
# 仅启动右臂（can0）
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false arm_selection:=right right_can_interface:=can0 \
  control_mode:=mit execution:=unified can_fd:=false

# 双臂混模（左臂 MIT + 右臂 CSP）
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false left_control_mode:=mit right_control_mode:=csp \
  execution:=unified can_fd:=false
```

#### 单通道独立模式（不需要四合一调度时）

```bash
# 独立 250 Hz 笛卡尔实时控制器（支持 mit / csp / speed）
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false control_mode:=mit execution:=cartesian_rt \
  cartesian_response_mode:=fast can_fd:=false

# 独立 CSP 笛卡尔轨迹控制器快捷入口
ros2 launch openarmx_bringup openarmx.cartesian.launch.py
```

---

## 常用启动参数（`openarmx.control_v2.launch.py`）

| 参数名 | 默认值 | 可选值与说明 |
| --- | --- | --- |
| `use_fake_hardware` | `true` | `true`（仿真） \| `false`（真机 CAN 硬件） |
| `arm_selection` | `both` | `both` \| `left` \| `right` |
| `control_mode` | `mit` | `mit` \| `csp` \| `speed`（可用 `left_control_mode` / `right_control_mode` 单侧覆写） |
| `execution` | `unified` | `unified`（四合一） \| `forward` \| `trajectory` \| `cartesian`（仅 CSP） \| `cartesian_rt` |
| `hand` | `true` | 是否启用夹爪（`true` \| `false`）；可用 `left_ee_type` / `right_ee_type` 单侧覆写（`openarmx_hand` \| `none`） |
| `left_can_interface` / `right_can_interface` | `can1` / `can0` | SocketCAN 网卡名 |
| `can_fd` | `false` | `false` 为 CAN 2.0（1 Mbps），`true` 为 CAN-FD |
| `update_rate` | `250` | `ros2_control` 控制循环频率（Hz） |
| `gripper_control_mode` | `mit` | J8 夹爪独立模式（`mit` \| `csp`；不受机械臂 `control_mode` 影响） |
| `gripper_control` | `auto` | `auto`（默认走轻量 `topic` 控制器 + `legacy_gripper_relay` Action 桥接） \| `topic` \| `action` |
| `cartesian_solver` | `qp` | 250 Hz 笛卡尔实时求解器：`dls` \| `qp` \| `fd` |
| `cartesian_response_mode` | `precision` | 笛卡尔实时响应预设：`precision` \| `fast` |
| `cartesian_validation_mode` | `''`（继承 YAML `strict`） | 笛卡尔轨迹校验策略（MIT 与 CSP 统一生效）：`strict` \| `best_effort` |
| `launch_rviz` | `true` | 是否启动 RViz（`openarmx_integrated_description/rviz/bimanual.rviz`） |
| `namespace` | `''` | 可选 ROS 2 命名空间（多机部署） |
| `torque_guard_enable` | `false` | 是否开启可选过载扭矩保护（支持 `mit`/`csp`，详见 `torque_guard_*`） |

---

## 核心配置文件一览

| 路径 | 作用 |
| --- | --- |
| `config/controllers/modules/{left,right}_arm_controllers.yaml` | **运行时唯一配置源**：单臂全部控制器参数（FPC、Cartesian RT、JTC、CTC、MIT 默认增益、RNEA/整形器、`validation_mode`） |
| `config/controllers/modules/{left,right}_gripper_controllers.yaml` | 单侧夹爪控制器配置（`ForwardCommandController` + `GripperActionController`） |
| `config/controllers/openarmx_control_v2.yaml` | 供外部工具参考的合并兼容配置快照 |
| `config/controllers/torque_guard.yaml` | 扭矩保护峰值力矩与停机保持参数（仅配置期生效） |
| `rviz/bimanual.rviz` | 双臂 RViz 界面配置 |

---

## 更多文档

- **[技术详解与接口文档 (中文)](REFERENCE_CN.md)** | **[Detailed Technical Reference (EN)](REFERENCE.md)** —— 四合一架构原理、分阶段激活、夹爪桥接方案、全量启动参数、全部 launch 与工具脚本、ROS 2 接口表、API 示例与测试命令。
- [OpenArmX Bimanual MoveIt 配置](../openarmx_bimanual_moveit_config/README_CN.md)
- [OpenArmX ROS 2 仓库总览](../README_CN.md)

## 许可证

采用 [CC BY-NC-SA 4.0](LICENSE) 许可协议。Copyright (c) 2026 成都长数机器人有限公司 (Chengdu Changshu Robotics Co., Ltd.)。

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
