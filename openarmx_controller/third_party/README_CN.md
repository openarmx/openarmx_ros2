# openarmx_controller/third_party

[English](README.md) | 简体中文

**版本**：`V6.1`

> **完整技术详解**：C++ 虚接口定义、KDL 与 Pinocchio 实现差异、双臂 URDF 单链提取机制、本工作空间本地修复项、插件描述 XML 及 GMock 测试说明，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)（[English Reference](REFERENCE.md)）。

---

## 一、目录概述

`openarmx_controller/third_party` 集中收录了 `openarmx_cartesian_trajectory_controller` 在 ROS 2 Humble 下依赖的 3 个上游 `ros-controls` 运动学接口功能包（`Apache License 2.0`）：

| 功能包名 | 版本 | 定位 | 导出的 `pluginlib` 插件类 |
| --- | --- | --- | --- |
| `kinematics_interface` | `0.4.3` | 运动学插件抽象基类（`kinematics_interface::KinematicsInterface`） | *（基类接口库）* |
| `kinematics_interface_kdl` | `0.4.3` | 基于 Orocos KDL 的单链 FK、雅可比与阻尼最小二乘逆解插件 | `kinematics_interface_kdl/KinematicsInterfaceKDL` |
| `kinematics_interface_pinocchio` | `0.0.1` | 基于 Pinocchio 的整机模型 FK、坐标系雅可比与 LDLT 阻尼逆解插件 | `kinematics_interface_pinocchio/KinematicsInterfacePinocchio` |

上述 3 个功能包的说明与技术详解均统一维护在本目录的 `README*.md` 与 `REFERENCE*.md` 中，子包目录内不再单独重复维护 README。

---

## 二、核心特性

- **ROS 2 Humble 接口一致**：在工作空间内直接提供兼容 Humble 的两参数 `initialize(parameters_interface, end_effector_name)` 基类与插件实现，不依赖高版本 ROS 2 发行版。
- **插件化运动学解耦**：供 `openarmx_cartesian_trajectory_controller` 通过 `pluginlib`（`kinematics.plugin_package` + `kinematics.plugin_name`）按配置动态加载不同运动学后端。
- **单链 KDL 与整机 Pinocchio 互补**：
  - `kinematics_interface_kdl` 从 URDF 根节点提取至 `end_effector_name` 的单条运动链（在 OpenArmX 双臂 URDF 上单臂精准提取为 7 轴），作为 `openarmx_cartesian_trajectory_controller` 的默认后端；
  - `kinematics_interface_pinocchio` 解析完整 URDF 模型并通过 `LDLT` 求解阻尼正规方程，同时包含本工作空间补充的根坐标系初始化顺序修复与 `allFinite()` 数值安全检查。

---

## 三、快速编译与配置

### 3.1 编译全部 3 个功能包

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select kinematics_interface kinematics_interface_kdl kinematics_interface_pinocchio \
  --parallel-workers 2 --event-handlers status-
```

### 3.2 运行 GMock 单元测试

```bash
colcon build --packages-select kinematics_interface kinematics_interface_kdl kinematics_interface_pinocchio \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/kinematics_interface_kdl --output-on-failure
ctest --test-dir build/kinematics_interface_pinocchio --output-on-failure
```

### 3.3 在 `openarmx_cartesian_trajectory_controller` 中配置

```yaml
right_cartesian_trajectory_controller:
  ros__parameters:
    kinematics:
      plugin_package: kinematics_interface
      plugin_name: kinematics_interface_kdl/KinematicsInterfaceKDL
      base: openarmx_body_link0
      tip: openarmx_right_link7_pico
      alpha: 0.01
```

---

## 四、关键参数一览

| 参数名 | 默认值 | 读取方 | 说明 |
| --- | --- | --- | --- |
| `robot_description` | *（必填）* | KDL 与 Pinocchio | 从控制器节点参数接口读取的完整 URDF XML 字符串 |
| `alpha` | `0.000005` | KDL 与 Pinocchio | 阻尼最小二乘逆解 $(J^T J + \alpha I)^{-1} J^T \Delta x$ 中的阻尼项 |
| `base` | `model_.frames[0].name` | 仅 Pinocchio | 可选根坐标系名称（查询该坐标系时返回单位变换） |

完整 C++ 接口定义、算法与选型对比及二次开发调用示例，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
