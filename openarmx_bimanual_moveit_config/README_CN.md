# openarmx_bimanual_moveit_config

[English](README.md) | 简体中文

**版本**：`V6.1`

> **技术详解**：关于启动编排原理、全量参数与配置文件、SRDF 全部预设姿态、ROS 2 接口清单以及 C++/Python/命令行 API 调用方法，请查阅 **[REFERENCE_CN.md](REFERENCE_CN.md)**（[English Reference](REFERENCE.md)）。

## 包简介

`openarmx_bimanual_moveit_config` 是 OpenArmX 双臂 7 自由度机器人（14 个机械臂关节 + 2 个夹爪）的 **MoveIt 2 运动规划、运动学求解、碰撞检测与 RViz 可视化配置包**。

核心功能：
- 提供双臂规划组（`left_arm`、`right_arm`、`left_gripper`、`right_gripper`）、KDL 逆运动学配置、SRDF 自碰撞屏蔽矩阵及预定义姿态。
- 提供**仿真（虚拟硬件）**与**真机（SocketCAN）**两种一键启动入口，支持 250 Hz 下的 `CSP` 与 `MIT` 轨迹执行。
- 提供独立的 `move_group_v2.launch.py`，可直接挂载到已运行的 `openarmx_bringup` 控制栈上（包括四合一 `execution:=unified` 架构）。

---

## 启动方式

先编译并加载 ROS 2 Humble 工作区：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_bimanual_moveit_config
source install/setup.bash
```

### 一、仿真启动（虚拟硬件，无需连接实体机械臂）

#### 方式 A：一键启动仿真 + MoveIt

```bash
ros2 launch openarmx_bimanual_moveit_config demo_sim.launch.py
```

- 默认参数：`use_fake_hardware:=true`、`control_mode:=csp`、`update_rate:=250`。
- 如需在仿真下测试 MIT 轨迹模式：

```bash
ros2 launch openarmx_bimanual_moveit_config demo_sim.launch.py control_mode:=mit
```

- 快捷脚本：`./src/openarmx_ros2/openarmx_bimanual_moveit_config/run_bimanual_moveit_sim.sh`

#### 方式 B：先起 `control_v2` 仿真控制栈（四合一 `unified` 或 `trajectory`），再挂载 MoveIt

终端 1 —— 启动仿真控制栈：
```bash
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true execution:=unified control_mode:=mit launch_rviz:=false
```

终端 2 —— 挂载 MoveGroup 与 MoveIt RViz：
```bash
ros2 launch openarmx_bimanual_moveit_config move_group_v2.launch.py
```

---

### 二、真机启动（实体 SocketCAN 硬件）

#### 启动前准备

配置左右臂 CAN 总线（默认 CAN 2.0，1 Mbps；左臂 = `can1`，右臂 = `can0`）：

```bash
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can1 down 2>/dev/null || true
sudo ip link set can0 up type can bitrate 1000000
sudo ip link set can1 up type can bitrate 1000000
```

#### 方式 A：一键启动真机 + MoveIt（`demo.launch.py`）

CSP 模式（默认）：
```bash
ros2 launch openarmx_bimanual_moveit_config demo.launch.py \
  use_fake_hardware:=false control_mode:=csp \
  right_can_interface:=can0 left_can_interface:=can1 can_fd:=false
```

MIT 模式（含动力学重力前馈）：
```bash
ros2 launch openarmx_bimanual_moveit_config demo.launch.py \
  use_fake_hardware:=false control_mode:=mit \
  right_can_interface:=can0 left_can_interface:=can1 can_fd:=false
```

开启可选扭矩过载保护：
```bash
ros2 launch openarmx_bimanual_moveit_config demo.launch.py \
  use_fake_hardware:=false control_mode:=csp torque_guard_enable:=true
```

#### 方式 B：配合四合一 `control_v2` 真机控制栈单独挂载 MoveIt（多模式切换推荐）

终端 1 —— 启动四合一真机控制栈：
```bash
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false execution:=unified control_mode:=mit \
  right_can_interface:=can0 left_can_interface:=can1 can_fd:=false launch_rviz:=false
```

终端 2 —— 挂载 MoveGroup 与 MoveIt RViz：
```bash
ros2 launch openarmx_bimanual_moveit_config move_group_v2.launch.py
```

---

## 常用启动参数

### `demo.launch.py` 与 `demo_sim.launch.py`

| 参数 | 默认值（`demo` / `demo_sim`） | 说明 |
| --- | --- | --- |
| `use_fake_hardware` | `false` / `true` | `true` 为仿真模式，`false` 为真机 CAN 硬件 |
| `control_mode` | `csp` | 机械臂控制模式：`csp` 或 `mit` |
| `right_can_interface` | `can0` | 右臂 SocketCAN 接口 |
| `left_can_interface` | `can1` | 左臂 SocketCAN 接口 |
| `can_fd` | `false` | `false` 为 CAN 2.0（1 Mbps），`true` 为 CAN-FD |
| `update_rate` | `250` | `ros2_control` 控制周期频率（Hz） |
| `max_velocity` | `1.0` | 规划与执行关节速度上限，范围 `(0, 1.5]` rad/s |
| `max_acceleration` | `1.0` | 规划关节加速度上限，范围 `(0, 2.0]` rad/s² |
| `csp_speed_limit` | `''`（默认跟随 `max_velocity`） | CSP 电机限速覆写，范围 `(0, 15.0]` rad/s |
| `allowed_start_tolerance` | `0.02` | 执行起点偏差容差，范围 `(0, 5°]` rad |
| `trajectory_retime_enable` | `true` | 是否启用 MIT 轨迹适配器重定时 |
| `launch_rviz` | `true` | 是否启动 MoveIt RViz（`config/moveit.rviz`） |
| `arm_prefix` | `''` | 可选命名空间前缀（多机部署使用） |
| `description_package` | `openarmx_integrated_description` | URDF/xacro 描述包名 |
| `torque_guard_enable` | `false` | 是否开启可选过载扭矩保护（配合 `torque_guard_*` 参数） |

> **说明**：`demo.launch.py` 和 `demo_sim.launch.py` 强制要求 `robot_controller:=joint_trajectory_controller`（传入 `forward_position_controller` 会直接校验报错）。

### `move_group_v2.launch.py`

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `namespace` | `''` | 与已启动控制栈一致的 ROS 2 命名空间 |
| `launch_rviz` | `true` | 是否启动 MoveIt RViz |
| `max_velocity` | `1.0` | 机械臂规划速度上限，范围 `(0, 1.5]` rad/s |
| `max_acceleration` | `1.0` | 机械臂规划加速度上限，范围 `(0, 2.0]` rad/s² |
| `allowed_start_tolerance` | `0.02` | 执行起点偏差容差，范围 `(0, 5°]` rad |

---

## 核心配置文件一览

| 文件 | 作用 |
| --- | --- |
| `config/openarmx_bimanual.srdf` | 规划组（`left_arm`、`right_arm`、`left_gripper`、`right_gripper`）、末端定义、预定义姿态（`home`、`hands_up`、`open`/`closed` 等）及自碰撞屏蔽矩阵 |
| `config/kinematics.yaml` | KDL 逆解配置（搜索分辨率 `0.005`，超时 `0.05 s`） |
| `config/moveit_controllers.yaml` | MoveIt 控制器映射：`left/right_joint_trajectory_controller`（`FollowJointTrajectory`）与 `left/right_gripper_controller`（`GripperCommand`） |
| `config/joint_limits.yaml` | 基准关节速度/加速度配置（运行时由 `max_velocity`/`max_acceleration` 动态限幅） |
| `config/pilz_cartesian_limits.yaml` | Pilz 工业规划器笛卡尔线速度/加速度限幅 |
| `config/moveit.rviz` | 预配置 MotionPlanning 插件的 RViz 界面布局 |

---

## 更多文档

- **[技术详解与接口文档 (中文)](REFERENCE_CN.md)** | **[Detailed Technical Reference (EN)](REFERENCE.md)** —— 完整原理、26 项全量参数、SRDF 全部姿态表、Action/Service/Topic 接口清单与 C++/Python/CLI 调用示例。
- [OpenArmX Bringup 启动指南](../openarmx_bringup/README_CN.md) | [Bringup Guide (EN)](../openarmx_bringup/README.md)
- [OpenArmX ROS 2 仓库总览](../README_CN.md)

## 许可证

采用 [CC BY-NC-SA 4.0](../LICENSE) 许可协议。Copyright (c) 2026 成都长数机器人有限公司 (Chengdu Changshu Robotics Co., Ltd.)。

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
