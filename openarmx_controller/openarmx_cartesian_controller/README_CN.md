# openarmx_cartesian_controller

[English](README.md) | 简体中文

**版本**：`V6.1`

> **完整技术详解**：完整算法公式、三求解器原理、防抖/防过冲与齿槽自学习抵消机制、全量参数表、35 维诊断帧格式与 20 项单元测试说明，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)（[English Reference](REFERENCE.md)）。

---

## 一、功能包简介

`openarmx_cartesian_controller` 是 OpenArmX 自研的 **250 Hz 进程内实时笛卡尔 `ros2_control` 控制器插件**（`openarmx_cartesian_controller/OpenArmXCartesianController`），用于 7 轴机械臂（J1–J2 **OB04**、J3–J4 **OB03**、J5–J7 **OB00**）的实时末端位姿、速度与柔顺力控。

它直接运行在 `controller_manager` 的 250 Hz 实时主循环内，统一支持 **MIT**、**CSP**、**Speed** 三种硬件控制模式，并原生开放 **Pose（位姿）**、**Twist（速度/视觉伺服）**、**Wrench（力/导纳）** 三个标准二次开发通道。

---

## 二、核心特性

`openarmx_cartesian_controller` 从架构与算法两层提供如下核心能力：

- **250 Hz 进程内零堆分配实时闭环**：无锁 `RealtimeBuffer` 收发，求解后直接写入硬件接口，消除跨进程 Topic 转发延迟。
- **三求解器热切换**：内置 `qp`（默认，带平方根物理制动包络与正交零空间姿态保持）、`dls`（多迭代阻尼最小二乘）、`fd`（虚拟惯量 CRBA 前向动力学）。
- **全模式通用平滑与防超调机制（MIT / CSP / Speed）**：融合 DDS 粘包尖峰抑制、笛卡尔制动曲线、肘部奇异正则化、物理反馈误差约束与二阶临界阻尼 `AxisReference` 输出整形。
- **MIT 专属低噪低速振动抑制**：保持电机底层 20 kHz `Kp/Kd` 于低噪默认值，由上位机 250 Hz 补偿 0–12 Hz 静摩擦、重力残差与空间齿槽谐波（`189`/`140` 周期/圈），并随运行时 `Kp/Kd` 调整双向平滑自适应缩放。

---

## 三、核心架构与运行机制

1. **指令仲裁（`CommandArbiter`）**：对 `~/target_pose` 与 `~/target_twist` 严格互斥仲裁，集成跳变拦截、DDS 粘包保护（`effective_dt >= 4 ms`）与帧间前馈速度保持；独立叠加 `~/target_wrench` 导纳通道。
2. **Pinocchio 建模与三求解器**：共享单个预分配 Pinocchio 模型计算 FK、基座系 6×7 雅可比与肘部几何，按 `solver_type` 求解满足限位与奇异约束的关节增量。
3. **二阶临界阻尼整形（`AxisReference`）**：对 `dls`/`qp` 输出实施带制动距离前瞻的二阶整形，输出连续的 `(q_ref, dq_cmd, ddq_cmd)`，确保零超调与限位边界零反弹。
4. **多模式硬件下发**：`csp` 直写 `position`；`speed` 输出前馈速度叠加外环位置闭环；`mit` 叠加限幅 RNEA 动力学前馈与 `mit_tracking_comp` 闭环补偿，并支持方案 A 无冲击交接。

---

## 四、快速启动（仿真与真机）

在 `execution:=unified` 下该控制器已预加载待命，直接向 `~/target_pose`、`~/target_twist` 或 `~/target_wrench` 发指令即可由 `openarmx_controller_mux` 自动无冲击切入：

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

### 4.3 快速调用与动态切档

```bash
# 右臂沿基座系 +Z 以 0.03 m/s 缓慢抬升（20 Hz，mux 自动切入笛卡尔实时控制器）
ros2 topic pub -r 20 /right_cartesian_controller/target_twist geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: 'openarmx_body_link0'}, twist: {linear: {z: 0.03}}}"

# 运行时切换响应预设：'precision'（高精度平滑，wn=8）或 'fast'（VR 遥操作快响，wn=26）
ros2 param set /right_cartesian_controller response_mode fast

# 运行时热切换求解器（'qp' | 'dls' | 'fd'）
ros2 param set /right_cartesian_controller solver_type qp
```

---

## 五、关键参数一览

| 参数名 | 默认值 | 动态修改 | 说明 |
| --- | --- | --- | --- |
| `control_mode` | `"mit"` | 否 | `mit` / `csp` / `speed` |
| `solver_type` | `"qp"` | 是 | `qp`（默认）、`dls`、`fd` |
| `response_mode` | `"precision"` | 是 | `precision`（平滑，`wn=8`）或 `fast`（快响，`wn=26`） |
| `nonconverged_policy` | `"best_effort"` | 是 | 不可解策略：`best_effort` / `hold_last` / `strict` |
| `output_shaping_enable` | `true` | 是 | 开启二阶临界阻尼关节整形（`dls`/`qp`） |
| `mit_tracking_comp_enable` | `true` | 是 | 开启上位机 250 Hz P+I+V + 摩擦 + 齿槽补偿（MIT） |
| `cogging_comp_enable` | `true` | 是 | 开启 2 次谐波空间齿槽自学习抵消（0–12 Hz，16 Hz 淡出） |
| `wrench_admittance_enable` | `true` | 是 | 开启 `~/target_wrench` 虚拟导纳响应 |
| `kp_joint1`..`kp_joint7` / `kd_joint1`..`kd_joint7` | OB04/OB03/OB00 启动默认值 | 是 | 运行时 MIT 增益（自动联动缩放 `mit_tracking_comp`） |

完整参数表、数学推导、35 维 `~/diagnostics` 字段定义及测试命令，请查阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
