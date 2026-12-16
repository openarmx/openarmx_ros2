# openarmx_hardware

[English](README.md) | 简体中文

**版本**：`V6.1`

> **完整技术详解**：`CanBusScheduler` 两层 250 Hz 仲裁、启动握手协议、`MotorFaultHold`、`TorqueGuardRuntime`、`AdaptiveGrasp`、完整 URDF 与 ROS 2 参数表、全部 14 路遥测格式、7 项服务接口与 6 项 CTest 详情，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)（[English Reference](REFERENCE.md)）。

---

## 一、功能包简介

`openarmx_hardware` 实现 OpenArmX 的**模块化 `ros2_control` `SystemInterface` 硬件接口插件**及离线电机参数服务，通过 Linux SocketCAN 驱动 7 轴双臂（J1–J2 **OB04**、J3–J4 **OB03**、J5–J7 **OB00**）与 J8 **OB00** 平行夹爪：

| 导出插件 / 可执行程序 | 职责说明 |
| --- | --- |
| `openarmx_hardware/ArmHardware` | 严格 7 轴机械臂硬件插件，支持 `mit`、`csp`、`speed` 模式、`TorqueGuardRuntime`、`MotorFaultHold` 与单轴故障恢复 |
| `openarmx_hardware/GripperHardware` | 严格 1 轴 J8 `OB00` 夹爪硬件插件，支持 `shared_can` / `standalone_can`、`mit`（默认）/ 显式 `csp` 及 `AdaptiveGrasp` 堵转泄载 |
| `openarmx_hardware/TorqueGuardTestSystem` | 受环境变量门控（`OPENARMX_GUARD_TESTING=1`）的离线测试硬件插件，不打开 CAN 即运行生产级 `TorqueGuardRuntime` |
| `openarmx_motor_parameter_service` | 独立可执行节点，在 `ros2_control` 停止时直接访问 CAN 读写/保存白名单电机参数 |

---

## 二、核心特性

- **进程内共享 CAN 总线两层仲裁（`CanBusScheduler`）**：同一物理 CAN 接口（`can0` / `can1`）全局单实例复用，Layer 1 以 250 Hz（4 ms）高优先级服务 J1–J7，Layer 2 在尾部时隙按 `bus_divider`（默认 `5` → 50 Hz）轮询调度 J8/末端电机，使 CAN 2.0 总线负载稳定控制在 `60.0% ≤ 65%`。
- **确定性启动握手与非激活写入保护**：通过空队列 `ReceiveEpoch` 确认新鲜反馈，保留并校验电机既有电流限值 `LIMIT_CUR`，使能前核验零故障与 URDF 限位；硬件未激活期间 `write()` 禁止下发任何运动帧。
- **故障暂停、受限保持与单电机隔离恢复**：任一轴故障或非阻塞 CAN 发送失败时跨臂锁存首发根因，停用运动控制器并用受限 RNEA 保持健康关节（`MotorFaultHold`）；通过人工确认的 `~/recover_motor` 实现单轴清错再使能（须连续 3 帧干净 `pattern=2` 反馈）与全局 `REARM_CONTROL`。
- **硬件层实时力矩护栏（`TorqueGuardRuntime`）**：在 `read()`/`write()` 内部执行 8 态过载监测、`StopReference` 减速制动与 MIT 总力矩投影约束（`torque_guard_output_limit_nm`）。
- **完备的遥测与参数服务节点**：后台线程运行 `openarmx_{prefix}hardware_params` 与 `openarmx_{prefix}gripper_hardware_params`，实时发布力矩、温度、电机健康度、总线负载、写周期追踪与安全告警。

---

## 三、快速开始

### 3.1 通过 `openarmx_bringup` 启动（仿真与真机）

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# 仿真模式（GenericSystem 假硬件）
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=mit execution:=unified

# 双臂真机模式（can1 = 左臂，can0 = 右臂，CAN 2.0，MIT）
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false can_fd:=false \
  left_can_interface:=can1 right_can_interface:=can0 \
  control_mode:=mit execution:=unified
```

### 3.2 编译与自动化单元测试（6 项 CTest）

```bash
colcon build --packages-select openarmx_hardware \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarmx_hardware --output-on-failure
```

### 3.3 常用运行时诊断命令

```bash
# 查看电机实时健康状态与安全告警
ros2 topic echo --once /openarmx_right_hardware_params/motor_health
ros2 topic echo --once /openarmx_right_hardware_params/safety_alert

# 查询 CAN 看门狗状态（20000 ticks ≈ 1 s）
ros2 service call /openarmx_right_hardware_params/watchdog \
  openarmx_interfaces/srv/Watchdog "{write: false, enabled: false, timeout_ticks: 0}"
```

---

## 四、关键参数一览（URDF 与运行时默认增益）

| 参数名 | 默认值 | 作用域 | 说明 |
| --- | --- | --- | --- |
| `can_interface` / `can_fd` | `"can1"` / `"false"` | URDF `<hardware>` | SocketCAN 网卡名与 CAN-FD 开关 |
| `control_mode` | `"mit"` | URDF `<hardware>` | 手臂：`mit`/`csp`/`speed`；夹爪：默认 `mit` 或显式 `csp` |
| `transport` / `bus_divider` | `"shared_can"` / `5` | `GripperHardware` | 共享/独立 CAN 与 Layer 2 分频系数（`[1, 50]`） |
| `kp_joint1..4` / `kp_joint5..7` | `150.0` / `50.0` | `hardware_params` | MIT 运行时刚度默认值（OB04/OB03 与 OB00） |
| `kd_joint1,2,4` / `kd_joint3` / `kd_joint5..7` | `15.0` / `20.0` / `2.5` | `hardware_params` | MIT 运行时阻尼默认值 |
| `kp_gripper` / `kd_gripper` | `50.0` / `2.5` | `gripper_hardware_params` | J8 OB00 夹爪 MIT 默认增益（别名 `kp_joint8`/`kd_joint8`） |
| `torque_guard_enable` | `"false"` | URDF `<hardware>` | 开启硬件实时力矩护栏（仅 `mit` / `csp`） |

完整参数表、遥测帧字段定义、服务协议与 6 项 CTest 测试覆盖，请参阅 [REFERENCE_CN.md](REFERENCE_CN.md)。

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
