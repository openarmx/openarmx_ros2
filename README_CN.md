# OpenArmX ROS 2 核心栈（`openarmx_ros2`）

🌐 [English](README.md) | 简体中文

**版本**：`V6.1`

## 仓库简介

`openarmx_ros2` 是 **OpenArmX V6.1** 双臂机械臂平台的 ROS 2 Humble 核心控制软件栈，涵盖模块化机器人描述模型、基于系统预编译 `openarmx-can` `.deb` 驱动（`OB04` / `OB03` / `OB00`）的解耦 `ros2_control` 硬件接口、实时关节与笛卡尔控制器、四合一控制器热切换 Mux、运行时扭矩保护、统一启动入口以及 MoveIt 2 规划配置，同时支持仿真（`use_fake_hardware:=true`）与真机部署。

## 核心能力

- **模块化双臂与解耦末端架构**：支持双臂 7 自由度及可选独立 J8 夹爪（共享 CAN、独立 CAN 或裸法兰配置），兼容双臂与独立单臂部署。
- **多模式底层控制**：通过系统安装的 `openarmx-can` SocketCAN 运行时 `.deb` 包支持 `MIT`、`CSP`（位置）与 `Speed`（速度）三种硬件模式。
- **四合一统一执行架构（`execution:=unified`）**：集成关节前向控制、关节轨迹控制、250 Hz 实时笛卡尔控制与笛卡尔轨迹控制，由 `openarmx_controller_mux` 按需自动切换活动控制器。
- **双模式笛卡尔轨迹校验**：CSP 与 MIT 笛卡尔轨迹控制器共用统一的 `strict`（整段预检拒收）与 `best_effort`（执行有效前缀并明确报错）双校验模式。
- **动力学与安全防护栈**：内置基于 Pinocchio RNEA 的实时重力/动力学补偿（`openarmx_control_core`）、单电机健康与故障码监控以及可配置扭矩保护（`openarmx_torque_guard`，默认关闭，按现场标定后启用）。

## 功能包与目录结构

```text
openarmx_ros2/
├── openarmx/                                     # 核心栈元包（Metapackage）
├── openarmx_core/                                # 底层接口、动力学核心与硬件插件
│   ├── openarmx_interfaces/                      # 自定义消息、服务与 FollowCartesianTrajectory Action
│   ├── openarmx_control_core/                    # Pinocchio RNEA 动力学与安全限幅核心库
│   └── openarmx_hardware/                        # 解耦的 ArmHardware（7 轴）与 GripperHardware（J8）（链接系统 openarmx-can .deb）
├── openarmx_controller/                          # ROS 2 控制器、Mux、扭矩保护与运动学接口
│   ├── openarmx_forward_controller/              # 实时关节 FPC 与 MIT 关节/笛卡尔轨迹适配器
│   ├── openarmx_cartesian_controller/            # 250 Hz 实时笛卡尔控制器（DLS/QP/FD）
│   ├── openarmx_cartesian_trajectory_controller/ # 双模式笛卡尔轨迹控制器插件
│   ├── openarmx_controller_mux/                  # 四合一统一模式控制器复用切换器
│   ├── openarmx_torque_guard/                    # 扭矩保护协调器、轨迹门控与受保护 JTC
│   └── third_party/                              # 随仓维护的 kinematics_interface{,_kdl,_pinocchio}
├── openarmx_description/                         # 模块化 URDF/xacro 与网格模型
│   ├── openarmx_arm_description/                 # 7 轴机械臂 xacro、限位与惯量参数
│   ├── openarmx_gripper_description/             # 平行夹爪 xacro 与网格资源
│   └── openarmx_integrated_description/          # 双臂/单臂顶层装配与 RViz 预置配置
├── openarmx_bringup/                             # 统一 control_v2 启动入口与原子控制器配置
└── openarmx_bimanual_moveit_config/              # 双臂 MoveIt 2 配置、SRDF 与启动文件
```

## 环境要求

- Ubuntu 22.04 LTS 与 **ROS 2 Humble**。
- 已在本机安装预编译的 `openarmx-can` 运行时 `.deb` 安装包（`sudo dpkg -i openarmx-can_2.0.0_amd64.deb`）。
- `colcon`、`rosdep`、C++17 工具链、Pinocchio 及 Linux SocketCAN 工具。
- 使用规划功能需安装 MoveIt 2（供 `openarmx_bimanual_moveit_config` 使用）。
- 真机环境需配备 OpenArmX `OB04` / `OB03` / `OB00` 电机及已启用的 SocketCAN 接口（默认左臂 `can1`、右臂 `can0`，`can_fd:=false`）。

## 编译

在工作区根目录执行（若路径不同请替换 `OPENARMX_WS`）：

```bash
export OPENARMX_WS="$HOME/openarmx_ws"
cd "$OPENARMX_WS"
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --skip-keys openarmx_can -r -y

# 全量编译核心栈（建议 --parallel-workers 2 以控制内存占用）
colcon build --base-paths src --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF
source "$OPENARMX_WS/install/setup.bash"
```

> **提示**：在 ROS 2 Humble 环境下编译 `openarmx_cartesian_trajectory_controller` 时建议使用 `-DBUILD_TESTING=OFF`。如需运行其他核心包的单元测试（如 `openarmx_control_core`、`openarmx_hardware`、`openarmx_forward_controller`），可对其单独指定 `--packages-select` 并开启 `-DBUILD_TESTING=ON`。

## 快速开始

### 1. 仿真 / Fake Hardware 启动

```bash
source /opt/ros/humble/setup.bash
source "$OPENARMX_WS/install/setup.bash"

# 四合一统一模式（默认 execution:=unified）
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=mit execution:=unified launch_rviz:=true
```

### 2. 仿真 MoveIt 2 轨迹规划

```bash
ros2 launch openarmx_bimanual_moveit_config demo_sim.launch.py \
  control_mode:=csp launch_rviz:=true
```

### 3. 真机运行安全提示

启用 `use_fake_hardware:=false` 前，请确认机械臂安装稳固、工作空间清空、急停开关就绪，且 CAN 接口（`left_can_interface:=can1`、`right_can_interface:=can0`、`can_fd:=false`）已正确配置。首次真机上电测试应采用低速与小幅运动。

### `openarmx.control_v2.launch.py` 常用参数

| 参数名 | 可选值 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `use_fake_hardware` | `true` / `false` | `true` | 切换模拟硬件或真实 SocketCAN 硬件 |
| `control_mode` | `mit` / `csp` / `speed` | `mit` | 底层电机控制模式 |
| `execution` | `unified` / `forward` / `trajectory` / `cartesian` / `cartesian_trajectory` | `unified` | 控制器拓扑（`speed` 模式配合 `forward` 使用） |
| `arm_selection` | `both` / `left` / `right` | `both` | 启用的机械臂配置 |
| `hand` | `true` / `false` | `true` | 是否启用独立 J8 夹爪硬件与控制器 |
| `cartesian_validation_mode` | `strict` / `best_effort` | （YAML 默认） | 覆盖笛卡尔轨迹校验策略 |
| `launch_rviz` | `true` / `false` | `true` | 是否同步启动 RViz2 |

## 文档导航

| 模块 | 总览（中文） | 技术详解（中文） |
| --- | --- | --- |
| **底层核心（`openarmx_core`）** | [openarmx_core/README_CN.md](openarmx_core/README_CN.md) | [interfaces](openarmx_core/openarmx_interfaces/REFERENCE_CN.md) · [control_core](openarmx_core/openarmx_control_core/REFERENCE_CN.md) · [hardware](openarmx_core/openarmx_hardware/REFERENCE_CN.md) |
| **控制层（`openarmx_controller`）** | [openarmx_controller/README_CN.md](openarmx_controller/README_CN.md) | [forward](openarmx_controller/openarmx_forward_controller/REFERENCE_CN.md) · [cartesian](openarmx_controller/openarmx_cartesian_controller/REFERENCE_CN.md) · [ctc](openarmx_controller/openarmx_cartesian_trajectory_controller/REFERENCE_CN.md) · [mux](openarmx_controller/openarmx_controller_mux/REFERENCE_CN.md) · [torque_guard](openarmx_controller/openarmx_torque_guard/REFERENCE_CN.md) · [third_party](openarmx_controller/third_party/REFERENCE_CN.md) |
| **模型描述（`openarmx_description`）** | [openarmx_description/README_CN.md](openarmx_description/README_CN.md) | [arm](openarmx_description/openarmx_arm_description/REFERENCE_CN.md) · [gripper](openarmx_description/openarmx_gripper_description/REFERENCE_CN.md) · [integrated](openarmx_description/openarmx_integrated_description/REFERENCE_CN.md) |
| **启动配置（`openarmx_bringup`）** | [openarmx_bringup/README_CN.md](openarmx_bringup/README_CN.md) | [openarmx_bringup/REFERENCE_CN.md](openarmx_bringup/REFERENCE_CN.md) |
| **MoveIt 2（`openarmx_bimanual_moveit_config`）** | [openarmx_bimanual_moveit_config/README_CN.md](openarmx_bimanual_moveit_config/README_CN.md) | [openarmx_bimanual_moveit_config/REFERENCE_CN.md](openarmx_bimanual_moveit_config/REFERENCE_CN.md) |

## 验证与测试

可在无物理 CAN 硬件环境下构建并运行离线动力学、硬件状态机与控制器单元测试：

```bash
colcon build --base-paths src --packages-select \
  openarmx_control_core openarmx_hardware \
  openarmx_forward_controller openarmx_integrated_description \
  --parallel-workers 2 --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select \
  openarmx_control_core openarmx_hardware \
  openarmx_forward_controller openarmx_integrated_description \
  --event-handlers console_direct+
```

## 许可证

本仓库采用 **CC BY-NC-SA 4.0** 许可证，详情见 [LICENSE](LICENSE) 及各子包中的 `LICENSE` / `package.xml` 文件（`openarmx_controller/third_party/` 下的第三方包保留其原有 Apache-2.0 许可证）。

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
