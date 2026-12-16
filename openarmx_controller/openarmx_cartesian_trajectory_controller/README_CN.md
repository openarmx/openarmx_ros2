# openarmx_cartesian_trajectory_controller

[English](README.md) | 简体中文

**版本**：`V6.1`

> **完整技术详解**：三次 Hermite + SLERP 插值原理、全轨迹微分逆解预检阈值、`strict` / `best_effort` 截断机制、`~/validation_event` 协议、完整参数表与 ROS 2 Humble 编译说明，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)（[English Reference](REFERENCE.md)）。

---

## 一、功能包简介

`openarmx_cartesian_trajectory_controller` 是 OpenArmX 自研的 **CSP 模式笛卡尔轨迹 `ros2_control` 控制器插件**（`openarmx_cartesian_trajectory_controller/CartesianTrajectoryController`），用于 7 轴机械臂（J1–J2 **OB04**、J3–J4 **OB03**、J5–J7 **OB00**）的末端多航点平滑轨迹执行。

它继承自官方 `joint_trajectory_controller::JointTrajectoryController`，在非实时回调中把笛卡尔航点轨迹（`MultiDOFJointTrajectory`）完成全路径插值、逆解与安全预检后，交给 JTC 的 250 Hz 实时 `update()` 循环精准执行。

---

## 二、设计背景与核心特性

传统在线逐周期微分逆解在执行过程中遇到不可达点、奇异点或超限位时，往往在运动中途才触发异常或产生大幅关节跳变；同时普通 Topic 下发缺乏结构化的程序级报错反馈。

`openarmx_cartesian_trajectory_controller` 实现了**执行前全轨迹预检 + 双模式校验 + 结构化事件通知**：

- **`strict` 严格模式（默认）**：执行前先对整段轨迹逐采样点完成逆解与限位/奇异检查；只要任意采样点不合法，整段轨迹拒收（0 点执行）并输出明确英文诊断日志。
- **`best_effort` 尽量运行模式**：若第 `k` 个航点不合法，自动回退对合法前缀 `1..k-1` 重新拟合并再次完成全路径校验，平稳执行全部合法航点后停止，同时仍对第 `k` 点给出明确英文诊断信息。
- **结构化事件回调**：每次收到轨迹均在 `~/validation_event` 发布 `ACCEPTED|...`、`PARTIAL|...` 或 `REJECTED|...`，便于二次开发程序化捕获。

---

## 三、核心架构与运行机制

1. **接收笛卡尔航点**：订阅 `~/cartesian_reference`（`MultiDOFJointTrajectory`）；配置阶段主动销毁基类 JTC 的关节输入接口，避免与笛卡尔轨迹冲突。
2. **平滑插值与时间合成**：自动拼接当前末端位姿作为 `t = 0` 起点，对显式时间戳校验超速（`<= 1.05×` 限速），对无时间戳航点自动按 `max_cartesian_speed` / `max_angular_speed` 合成时长，构建三次 Hermite 平移 + 最短弧 SLERP 姿态样条。
3. **执行前全路径微分逆解预检**：按 `resample_dt`（默认 `0.01 s`）重采样，经 `kinematics_interface`（`KDL` 或 `Pinocchio`）求解微分逆解，逐采样点校验奇异跳变（`0.35 rad`）、URDF 位置/速度限位与正运动学收敛误差。
4. **入队执行与事件广播**：校验通过（或在 `best_effort` 下截断出有效前缀）后写入 JTC 实时轨迹队列执行，并向 `~/validation_event` 发布结果字符串。

---

## 四、快速启动（仿真与真机）

### 4.1 仿真模式（CSP 四合一控制栈）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=csp execution:=unified \
  cartesian_validation_mode:=strict
```

### 4.2 真机模式（CSP + SocketCAN）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false can_fd:=false \
  left_can_interface:=can1 right_can_interface:=can0 \
  control_mode:=csp execution:=unified \
  cartesian_validation_mode:=best_effort
```

### 4.3 监听校验结果事件

```bash
ros2 topic echo /right_cartesian_trajectory_controller/validation_event
```

> **ROS 2 Humble 编译提示**：在 Humble 下请使用 `-DBUILD_TESTING=OFF` 编译本包（其继承自上游的 GMock 测试文件依赖 Jazzy/Rolling 版 `ros2_control` 测试头文件）。

---

## 五、关键参数一览

| 参数名 | 默认值 | 说明 |
| --- | --- | --- |
| `validation_mode` | `"strict"` | `"strict"`（任一点失败整段拒收）或 `"best_effort"`（执行最长合法前缀并报错） |
| `kinematics.plugin_name` | `"kinematics_interface_kdl/KinematicsInterfaceKDL"` | 运动学插件（`KDL` 或 `Pinocchio`） |
| `kinematics.base` / `kinematics.tip` | *（必填）* | 运动链基座坐标系与末端连杆名 |
| `kinematics.alpha` | `0.01` | DLS 奇异阻尼系数 |
| `max_cartesian_speed` / `max_angular_speed` | `0.1` m/s / `0.5` rad/s | 自动时间合成基准与显式时间戳 `1.05×` 超速校验上限 |
| `resample_dt` | `0.01` s | 笛卡尔重采样与微分逆解步长 |

完整校验阈值、`validation_event` 格式、与 MIT/CSP Action 网关的配合方式，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
