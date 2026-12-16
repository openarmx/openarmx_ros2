# openarmx_hardware 技术详解

[English Reference](REFERENCE.md) | 简体中文 | [功能概览](README_CN.md)

**版本**：`V6.1`

---

## 一、包信息、导出插件与目录结构

- **功能包名**：`openarmx_hardware`（`V6.1`，`CC-BY-NC-SA-4.0`）
- **导出的 `hardware_interface::SystemInterface` 插件（`openarmx_hardware.xml`）**：
  1. `openarmx_hardware/ArmHardware`（`openarmx_hardware::ArmHardware`）
  2. `openarmx_hardware/GripperHardware`（`openarmx_hardware::GripperHardware`）
  3. `openarmx_hardware/TorqueGuardTestSystem`（`openarmx_hardware::TorqueGuardTestSystem`）
- **安装的可执行节点**：`lib/openarmx_hardware/openarmx_motor_parameter_service`
- **关节电机配置**：J1–J2 **OB04**（120 Nm / 90 A）、J3–J4 **OB03**（60 Nm / 43 A）、J5–J7 与 J8 **OB00**（14 Nm / 16 A）

```text
openarmx_hardware/
├── CMakeLists.txt / package.xml / openarmx_hardware.xml / LICENSE
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── docs/                          # 底层周期追踪与纪元工程说明
├── include/openarmx_hardware/
│   ├── adaptive_grasp.hpp         # 夹爪堵转自适应泄载状态机
│   ├── arm_hardware.hpp           # 7 轴 ArmHardware 硬件插件
│   ├── can_bus_scheduler.hpp      # 进程内共享两层 250 Hz CAN 总线调度器
│   ├── gripper_hardware.hpp       # 1 轴 J8 GripperHardware 硬件插件
│   ├── motor_fault_hold.hpp       # 跨臂故障暂停与受限保持
│   ├── motor_health.hpp           # 逐电机运行健康状态分类
│   ├── startup_handshake.hpp      # 150 ms 启动使能握手逻辑
│   └── torque_guard_runtime.hpp   # 硬件层实时 TorqueGuard 运行时与 MIT 力矩约束
├── src/                           # 插件、运行时与离线参数服务实现
└── test/                          # 6 项 CTest 回归套件 + Fake 故障暂停验证脚本
```

---

## 二、核心架构与运行机制

### 2.1 `CanBusScheduler` 两层 250 Hz 总线调度（`can_bus_scheduler.cpp`）

- 进程级单例注册表（`CanBusScheduler::instance()`）以 `can_interface` 为键持有 `std::weak_ptr<CanBusChannel>`，确保同一物理 CAN 口仅存在一个 `OpenArmX` SocketCAN 实例，并拦截 CAN 2.0 / CAN-FD 配置冲突。
- **Layer 1（优先级 0）**：`ArmHardware`（J1–J7，ID `1..7`）每 4 ms 调用 `begin_arm_tick(now_ns)` 并经非阻塞 `try_send_arm_frame()` 下发。
- **Layer 2（尾部时隙配额）**：末端执行器（`GripperHardware` J8 或多电机灵巧手）注册时校验 CAN ID 唯一性，按 `bus_divider ∈ [1, 50]`（默认 `5` → 50 Hz）与错峰 `phase_offset` 调度。尾部配额 `max_tail_frames_per_tick` 在 CAN 2.0 下为 `1`（`8 TX + 8 RX = 16 × 150 µs / 4000 µs = 60.0% ≤ 65%` 负载红线），在 CAN-FD 下为 `4`；多末端采用轮询（`rr_cursor_`），且 Layer 1 发送失败时自动让渡（`DeferredArmFault`）。
- **定向生命周期接口**：`refresh_motor()`、`disable_motor()` 与 `send_blocking_frame()` 仅操作单个目标电机 ID，手臂与夹爪生命周期互不干扰。

### 2.2 `ArmHardware`（`arm_hardware.cpp`）

- **严格 7 轴边界**：要求 `info.joints.size() == 7` 且不含 `finger`/`gripper`；7 轴方向系数统一为 `-1.0`。
- **控制模式**：
  - `mit`（默认）：5 参数运动控制（`q, v, tau, kp, kd`）；当控制器命令接口传入有限 `kp`/`kd` 时覆盖参数节点值，传入 `NaN` 时交回 `kp_jointN`/`kd_jointN`；
  - `csp`：`RUN_MODE = 5`、`LIMIT_SPD`，写 `LOC_REF`；
  - `speed`：`RUN_MODE = 2`、`ACC_RAD`，按 `speed_velocity_law`（`0` 纯位置 P、`1` P+速度前馈、`2` 直接速度）写 `SPD_REF` 并受 `min(speed_mode_limit, motor vMax)` 钳位。
- **启动握手（`on_configure` + `on_activate`）**：
  1. 建立空队列 `ReceiveEpoch`（`<= 250 ms` 或 `torque_guard_feedback_timeout_s`），刷新 J1–J7 确认新鲜无故障后失能 J1–J7；
  2. `csp`/`speed` 模式下读取并验证电机既有电流限值 `LIMIT_CUR`（安培上限 `90/43/16 A`，绝不覆写），再写入 `RUN_MODE` 与 `LIMIT_SPD`/`ACC_RAD`；
  3. `on_activate()` 复核新鲜状态、零故障及（启用 `torque_guard` 时）URDF 限位（`±0.001 rad`），预置保持目标后运行 150 ms `startup_handshake()`（批量使能一次、流式保持、确认 `pattern == 2` 且零故障；失败则立即失能 J1–J7）。
- **非激活写入保护与突发节流**：`health_expected_active_` 为 `false` 时 `write()` 直接返回 `OK` 不发任何运动帧；并施加最小周期发送间隔（MIT `1.3 ms`，CSP/Speed `2.2 ms`）防止 AF_CAN 补发拥塞。
- **反馈合理性校验**：`validate_motor_state()` 过滤非有限值、超限状态、同时 `>= 99.5%` `vMax & tMax` 尖峰及超过 `max(0.25, vMax * min(dt, 0.2) * 4 + 0.05)` 的单步跳变。
- **`MotorFaultHold` 与单电机恢复**：运行期任一轴故障、`pattern != 2`、反馈超时 `> 500 ms` 或非阻塞发送失败，均在跨臂共享 `FaultPauseGroup` 中锁存首发根因、抑制故障轴、通过 `controller_manager` 停用运动控制器，并对健康轴执行受限 `StopReference` + Pinocchio RNEA 保持（`output_limit = [108,108,54,54,12.6,12.6,12.6]`，`ff_limit = [20,20,7,7,2,2,2]`）。`~/recover_motor`（`CLEAR_AND_ENABLE`、`operator_confirmed=true`）在 `read()` 中执行 6 阶段非阻塞恢复，要求**连续 3 帧干净 `pattern==2`**；全部臂就绪且 `TorqueGuard` 未 `LOCKED` 时方可执行 `REARM_CONTROL` 恢复控制。
- **`TorqueGuardRuntime`**：支持 `mit`/`csp`（启用时拒绝 `speed`）。`read()` 写入 `GuardSample`；阻断态下 `write()` 接管全部命令并实施 MIT 总力矩约束（为 RNEA 与阻尼各预留至多 `output_max/3`，位置指令投影入剩余误差预算与 URDF 限位交集），并导出 `<joint1>/torque_guard_state` 与 `<joint1>/torque_guard_event`。

### 2.3 `GripperHardware` 与 `AdaptiveGrasp`（`gripper_hardware.cpp`、`adaptive_grasp.hpp`）

- 严格单轴 J8 `OB00`（`motor_id ∈ [1, 127]`，默认 `8`），行程 `[0.0, 0.044] m` ↔ 电机角 `[0.0, 1.0472] rad`。
- 支持 `shared_can`（默认，0 µs 读等待、Layer 2 尾部时隙）与 `standalone_can`（500 µs 读等待、自推进节拍）；模式默认 `mit`（`Kp=50, Kd=2.5`），支持显式 `csp`（校验 `LIMIT_CUR`、写 `LIMIT_SPD` 并预置 `LOC_REF`），拒绝 `speed`。
- **`AdaptiveGrasp`**：指令钳位至 `[0.0005, 0.0435]` m；闭合阶段若 `measured - requested > 0.005 m` 且每 `0.01 s` 窗口内 `|measured - observed| < 0.0005 m` 持续 `0.1 s`，即锁定有效目标于 `measured` 降低堵转发热，直至张开请求 `requested > locked + 0.003 m` 解除锁定。张开不触发锁定，反馈过期（`>= 100 ms`）清空稳定窗口不误锁。

### 2.4 `TorqueGuardTestSystem`（`torque_guard_test_system.cpp`）

仅在 `OPENARMX_GUARD_TESTING=1` 且 `ROS_DOMAIN_ID != 0` 时允许加载；永不打开 CAN 套接字，内部运行生产级 `TorqueGuardRuntime` 与速度限幅积分器（`±0.5 rad/s`），提供测试话题 `~/test_feedback`（8 维）、`~/test_motor_state`（2 维）与 `~/test_sent_command`（50 Hz，35 维）。

---

## 三、完整参数表

### 3.1 URDF `<ros2_control><hardware><param>` 标签

**`ArmHardware`**：
| 参数名 | 默认值 | 说明 |
| --- | --- | --- |
| `can_interface` / `can_fd` | `"can1"` / `"false"` | SocketCAN 网卡名与 CAN-FD 标志 |
| `arm_prefix` / `node_namespace` | `""` / `""` | 侧别前缀（开启力矩护栏时必填 `left_`/`right_`）与命名空间 |
| `control_mode` | `"mit"` | `"mit"`、`"csp"` 或 `"speed"` |
| `csp_speed_limit` / `speed_mode_limit` | `0.5` / `0.5` | 速度上限（rad/s，`> 0`） |
| `speed_kout` / `speed_acceleration` / `speed_velocity_law` | `20.0` / `10.0` / `0` | Speed 外环增益、`ACC_RAD`（rad/s²）与控制律（`0..2`） |
| `torque_guard_enable` | `"false"` | 启用 `TorqueGuardRuntime`（仅 `mit`/`csp`） |
| `torque_guard_limit_nm` / `output_limit_nm` | `[120,120,60,60,14,14,14]` / `[108,108,54,54,12.6,12.6,12.6]` | 过载参考上限与 MIT 受限总力矩上限（Nm） |
| `torque_guard_trip_ratio` / `release_ratio` | `0.90` / `0.85` | 过载触发 / 恢复滞回比例 |
| `torque_guard_trip_duration_s` / `release_duration_s` | `0.10` / `1.0` | 触发 / 恢复驻留时长（s） |
| `torque_guard_feedback_timeout_s` / `stop_timeout_s` | `0.05` / `1.0` | 反馈新鲜度上限与制动超时（s） |
| `torque_guard_stopped_velocity_rad_s` | `0.02` | 中位停稳速度与位置漂移阈值（rad/s） |
| `torque_guard_stop_acceleration` / `stop_velocity` | `[2,2,2,2,3,3.5,3.5]` / `[1×7]` | `StopReference` 制动减速度与速度上限 |
| `torque_guard_hold_kp` / `hold_kd` | `[150×4, 50×3]` / `[15,15,20,15,2.5×3]` | 保护保持阶段 MIT 增益 |
| `torque_guard_rnea_enable` / `feedforward_scale` / `feedforward_limit` / `gravity` | `true` / `0.8` / `[20,20,7,7,2,2,2]` / `[0,0,-9.81]` | 力矩护栏与 `MotorFaultHold` RNEA 前馈配置 |

**`GripperHardware`**：`arm_prefix`（`""`）、`node_namespace`（`""`）、`can_interface`（`"can1"`）、`can_fd`（`"false"`）、`transport`（`"shared_can"` | `"standalone_can"`）、`control_mode`（`"mit"` | `"csp"`）、`csp_speed_limit`（`1.0`）、`motor_id`（`8`）、`bus_divider`（`5`）。

### 3.2 运行时 ROS 2 参数

- **`openarmx_<prefix>hardware_params`（`ArmHardware`）**：`kp_joint1..7`（`[150×4, 50×3]`）、`kd_joint1..7`（`[15,15,20,15,2.5×3]`）、`state_polling_divider`（`0`，`[0,100]`）、`mit_write_recv_timeout_us`（`0`，`[0,1000]`）、`csp_speed_limit`、`speed_mode_limit`、`speed_kout`、`speed_acceleration`、`speed_velocity_law`（运行时可写）；上述 18 项 `torque_guard_*` 参数为**只读**。
- **`openarmx_<prefix>gripper_hardware_params`（`GripperHardware`）**：`kp_gripper`/`kp_joint8`（`50.0`，`[0,500]`）、`kd_gripper`/`kd_joint8`（`2.5`，`[0,20]`）、`csp_speed_limit`（`1.0`）、`bus_divider`（`5`，`[1,50]`）、`adaptive_grasp_enable`（`true`）（运行时可写）；`control_mode`（只读）；`gripper_stall_error_m`（`0.005`）、`gripper_stall_movement_m`（`0.0005`）、`gripper_stall_time_s`（`0.1`）、`gripper_release_delta_m`（`0.003`）（配置期只读）。

---

## 四、遥测话题与 ROS 2 服务

### 4.1 `ArmHardware` 发布遥测（`openarmx_<prefix>hardware_params`）

| 话题名 | 类型 | 频率 | 载荷格式摘要 |
| --- | --- | --- | --- |
| `~/kp_kd_state` | `Float64MultiArray` | 10 Hz（`TRANSIENT_LOCAL`） | 20 维 v2：`[2, seq, sec, nsec, kp_1..7, NaN, kd_1..7, NaN]` |
| `~/motor_torque` | `Float64MultiArray` | 50 Hz | 12 维 v1：`[1, seq, sec, nsec, tau_J1..7, tau_co_bus_J8_or_NaN]` |
| `~/motor_temperature` | `Float64MultiArray` | 50 Hz | 12 维 v1：`[1, seq, sec, nsec, temp_J1..7, temp_co_bus_J8_or_NaN]` |
| `~/motor_health` | `Float64MultiArray` | 10 Hz | 61 维 v1：`[1, seq, sec, nsec, expected_active, 8 × (id, present, pattern, fault_mask, age_ms, state_seq, health_code)]` |
| `~/motor_state_trace` | `Float64MultiArray` | 50 Hz | 123 维 v2：帧头 + `7 × (id, rx_sec, rx_nsec, seq, pos, vel, tau, temp, can_id, raw0..7)` |
| `~/velocity_trace` | `Float64MultiArray` | 50 Hz | 19 维 v1：`[1, seq, sec, nsec, mode, target_vel_1..7, meas_vel_1..7]` |
| `~/write_trace` | `Float64MultiArray` | 50 Hz | `[1, dropped, count(<=32), count × 11 写耗时字段]` |
| `~/control_cycle_trace` | `Float64MultiArray` | 50 Hz | `[1, dropped, count(<=32), count × 8 控制周期字段]` |
| `~/bus_stats` | `Float64MultiArray` | 10 Hz | 9 维 v1：`[1, ticks, arm_tx, ee_tx, deferred_quota, deferred_arm_fault, tx_err, last_load_pct, peak_load_pct]` |
| `~/safety_alert` | `std_msgs/String` | 10 Hz + 事件（`TRANSIENT_LOCAL`） | `MOTION_PAUSED ...`、`FAULT_LATCHED ...`、`MOTOR_HEALTH_FAULT ...` 或 `OK ...` |
| `~/torque_guard_status` | `TorqueGuardStatus` | 20 Hz（`TRANSIENT_LOCAL`） | 完整 8 态实时力矩护栏状态 |

### 4.2 `GripperHardware` 发布遥测（`openarmx_<prefix>gripper_hardware_params`，20 Hz）

- `~/gripper_adaptive_state`（`Float64MultiArray`，6 维）：`[1, requested_m, effective_m, measured_m, locked, feedback_age_s]`
- `~/gripper_telemetry`（`Float64MultiArray`，14 维）：`[1, motor_id, bus_divider, torque_Nm, temp_C, tx_sent, tx_deferred, mode, pattern, error_code, age_ms, state_seq, health_code, expected_active]`
- `~/motor_health`（`Float64MultiArray`，12 维 v2）：`[2, seq, sec, nsec, expected_active, motor_id, 1, pattern, error_code, age_ms, state_seq, health_code]`

### 4.3 提供的 ROS 2 服务

| 节点 | 服务名 | 类型 | 功能说明 |
| --- | --- | --- | --- |
| `openarmx_<prefix>hardware_params` | `~/watchdog` | `openarmx_interfaces/srv/Watchdog` | 读写 J1–J7 的 `CAN_TIMEOUT` |
| `openarmx_<prefix>hardware_params` | `~/motor_parameter_directory` | `openarmx_interfaces/srv/MotorParameterDirectory` | 返回 12 项白名单目录及 OB04/OB03/OB00 `limit_spd` 上限 |
| `openarmx_<prefix>hardware_params` | `~/motor_filter_parameter` | `openarmx_interfaces/srv/MotorFilterParameter` | 在 `read()` 线程非阻塞执行 J1–J7 的 `READ`/`WRITE`/`SAVE`（Flash 持久化） |
| `openarmx_<prefix>hardware_params` | `~/recover_motor` | `openarmx_interfaces/srv/RecoverMotor` | 单轴 `CLEAR_AND_ENABLE`（3 帧干净反馈）与全局 `REARM_CONTROL` |
| `openarmx_<prefix>hardware_params` | `~/torque_guard_control` | `openarmx_interfaces/srv/TorqueGuardControl` | `HEARTBEAT`、`LINKED_STOP`、`CLEANUP_CONFIRMED`、`RELEASE` |
| `openarmx_<prefix>gripper_hardware_params` | `~/recover_motor` | `openarmx_interfaces/srv/RecoverMotor` | 隔离的 J8 单轴（`joint_index==8`）清错与再使能 |
| `openarmx_motor_parameter_service` | `/openarmx_{left,right}_hardware_params/{motor_filter_parameter, motor_parameter_directory}` | 同上 | 离线 10 项参数访问（电机保持失能） |

---

## 五、编译与自动化测试（6 项 CTest）

```bash
colcon build --packages-select openarmx_hardware \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarmx_hardware --output-on-failure
```

| CTest 目标 | 覆盖范围 |
| --- | --- |
| `test_feedback_epoch`（3 项） | 空队列纪元认证、积压帧拒收、低力矩积压不可完成恢复 |
| `test_torque_guard_output`（4 项） | 越界位置拒绝使能、`StopTimeout` 单次日志、对侧故障阻塞、MIT 5 字段总力矩约束与线报文校验 |
| `test_startup_handshake`（5 项） | 单次批量使能、新鲜 `pattern==2`、故障/发送失败立即中止、超时截止 |
| `test_motor_health`（4 项） | 无故障意外失能告警、运行/标定状态、逐轴独立超时、故障与缺席码 |
| `test_adaptive_grasp`（4 项） | 100/200/250 Hz 频率无关堵转锁定与释放、过期反馈安全处理 |
| `test_modular_can_scheduler`（10 项） | 离线 `AF_UNIX` 总线调度、60% 带宽预算、6 电机灵巧手公平调度、左 MIT/右 CSP 异构、`GripperHardware` 隔离恢复与插件导出审计 |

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
