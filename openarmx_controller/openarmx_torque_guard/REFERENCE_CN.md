# openarmx_torque_guard 技术详解

[English Reference](REFERENCE.md) | 简体中文 | [快速入门](README_CN.md)

**版本**：`V6.1`

---

## 一、包信息与目录结构

- **包名**：`openarmx_torque_guard`（`V6.1`，Apache-2.0）
- **导出的 `ros2_control` 插件**：`openarmx_torque_guard/GuardedJointTrajectoryController`（C++ 类 `openarmx_torque_guard::GuardedJointTrajectoryController`，动态库 `libopenarmx_guarded_jtc.so`）
- **可执行节点**：`torque_guard_coordinator`、`torque_guard_trajectory_gate`
- **诊断钩子库**：`libopenarmx_update_loop_trace_preload.so`（仅用于受控诊断的 `ControllerManager::update()` `LD_PRELOAD` 计时钩子，非生产组件）
- **适配电机**：J1–J2 **OB04**（峰值 120 Nm）、J3–J4 **OB03**（峰值 60 Nm）、J5–J7 **OB00**（峰值 14 Nm）

```text
openarmx_torque_guard/
├── CMakeLists.txt
├── guarded_jtc_plugins.xml
├── package.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── src/
│   ├── coordinator.cpp      # torque_guard_coordinator（50 Hz 故障闭锁生命周期协调器）
│   ├── guarded_jtc.cpp      # GuardedJointTrajectoryController 插件
│   └── trajectory_gate.cpp  # torque_guard_trajectory_gate（CSP 入口门控与清理栅栏）
└── test/                    # 6 项 CTest 回归测试 + Fake / 真机 / 流式诊断探针
```

---

## 二、架构分层：实时硬件层 vs 非实时协调层

| 层级 | 所属包 | 职责 |
| --- | --- | --- |
| **250 Hz 实时安全核心** | `openarmx_control_core`（`torque_guard.hpp`）+ `openarmx_hardware`（`torque_guard_runtime.cpp`） | 过载与故障检测、`StopReference` 减速刹停曲线、最终硬件命令拦截、MIT 总力矩输出约束（`torque_guard_output_limit_nm`）、不可恢复 `LOCKED` 锁存 |
| **非实时协调与门控层** | `openarmx_torque_guard` | 独立心跳保活、启动就绪门控（`~/startup_ready`）、CSP 轨迹取消与清理完成栅栏、`controller_manager` 停用/重激活、`per_arm` / `both_arms` 双臂联动 |

### 2.1 硬件层 8 态安全状态机与滞回阈值

- **状态（`TorqueGuardStatus.state`）**：`DISABLED(0)`、`NORMAL(1)`、`PENDING(2)`、`STOPPING(3)`、`HOLD(4)`、`RECOVERY(5)`、`READY(6)`、`LOCKED(7)`。阻断条件：`state >= STOPPING && state != READY`。
- **原因（`TorqueGuardStatus.reason`）**：`None(0)`、`Overload(1)`、`Feedback(2)`、`MotorFault(3)`、`StopTimeout(4)`、`Coordinator(5)`、`JointLimit(6)`、`LinkedArm(7)`、`InvalidReference(8)`。
- **滞回触发与恢复规则**：
  - 峰值参考上限 `torque_guard_limit_nm`：`[120, 120, 60, 60, 14, 14, 14]` Nm（OB04 / OB03 / OB00），要求 `0 < release_ratio < trip_ratio <= 1.0`；
  - **过载触发**：任一轴 `|tau[i]| >= limit[i] * trip_ratio`（默认 `0.90` → 108/54/12.6 Nm）进入 `PENDING`，在持续递增反馈下保持 `>= trip_duration_s`（`0.10 s`）即切入 `STOPPING` 并递增 `event_id`；
  - **受控刹停与保持**：`StopReference` 按 `stop_acceleration` / `stop_velocity` 减速；当 `|dq| <= 1e-9` 且全部 7 轴满足停稳窗口（`>= 5` 样本且 `>= 0.08 s`、中位速度 `< 0.02 rad/s` 且位置跨度 `< 0.02 * window`）转入 `HOLD`（超过 `stop_timeout_s = 1.0 s` 仍未停稳则锁存 `LOCKED / StopTimeout`）；
  - **物理恢复就绪**：停稳且全部 7 轴在递增反馈下持续 `|tau[i]| < limit[i] * release_ratio`（`0.85` → 102/51/11.9 Nm）满 `release_duration_s`（`1.0 s`），进入 `RECOVERY` 并置 `physically_ready = true`；
  - **MIT 输出力矩约束**：把理想总力矩 `Kp*Δq + Kd*Δdq + tau_ff` 严格约束在 `torque_guard_output_limit_nm`（`[108, 108, 54, 54, 12.6, 12.6, 12.6]` Nm）以内（为 RNEA 与阻尼各预留至多 `output_max/3`，并将位置指令投影入剩余误差预算与 URDF 限位交集）；
  - **不可恢复 `LOCKED` 锁存**：`MotorFault`、`Feedback`（超时 `> 0.05 s`、非有限、序号倒退）、`Coordinator`（心跳丢失 `> 1.0 s` 或硬件二次激活）、`StopTimeout`、`JointLimit` 或 `InvalidReference`。心跳恢复或服务调用**无法**解除 `LOCKED`，必须重启控制栈。

### 2.2 `torque_guard_coordinator`（`src/coordinator.cpp`）

单线程 50 Hz（`20 ms`）故障闭锁状态机：

```text
Idle ─(收到新的阻断 event_id)─▶ Inspect ─▶ [Ingress] ─▶ [Deactivate ─▶ ConfirmInactive]
  ─▶ Acknowledge (CLEANUP_CONFIRMED) ─▶ WaitPhysical（无超时上限！）
  ─▶ [Activate ─▶ ConfirmActive] ─▶ Release (RELEASE) ─▶ WaitReady (READY) ─▶ Idle
```

- **超时策略**：清理阶段（`Inspect`..`Acknowledge`）与恢复阶段（`Activate`..`WaitReady`）各有 `10.0 s` 总时限；**`WaitPhysical` 刻意不设超时**，持续外力加载期间安全保持不误锁。
- **启动竞态保护**：若保护事件早于启动脚本加载/激活手臂控制器发生，`Inspect` 在 10 s 预算内持续发心跳并保持硬件阻断，等待控制器至少首次激活（`controller_seen_active`）后再执行停用与清理确认，防止后续 spawner 误激活。
- **独立心跳与启动门控**：每 `0.15 s` 发送独立 `HEARTBEAT`（`0.5 s` 响应时限；首次连接宽限 `10.0 s`）。对外提供 `~/startup_ready`（`std_srvs/srv/Trigger`），供 `activate_hardware.py --guard-coordinator` 在使能真机电机前确认协调器就绪。
- **`per_arm` 与 `both_arms` 联动范围**：
  - `per_arm`：单臂独立清理与恢复；
  - `both_arms`：任一臂触发保护时向其余健康臂发送 `LINKED_STOP` 联动停机，并在 `WaitPhysical` 阶段要求全部臂均满足 `READY` 或 `(physically_ready && cleanup_confirmed)` 后才同步恢复。
- **安全析构**：订阅回调仅持有弱引用 `Arm`，析构函数在执行器停止后先调用 `prune_pending_requests()`，避免退出时循环引用泄漏。

### 2.3 `torque_guard_trajectory_gate`（`src/trajectory_gate.cpp`）

- 在开启力矩护栏时保留公开 CSP `FollowJointTrajectory` Action 与 `JointTrajectory` Topic 名称（`{side}_joint_trajectory_controller/*`），把两路输入统一转化为 `{side}_torque_guard_jtc` 上的可追踪后端 Action。
- 未完成后端请求上限为 `8`；突发 Topic 流期间只保留最新一条未发送 `pending_topic_`（遇保护事件、空轨迹或新公开 Action 时清空）；满载时新的公开 Action 直接拒收/中止。
- 收到空 `JointTrajectory` 话题立即取消全部活跃请求（"Empty trajectory requested hold"）。
- **取消顺序保护**：等待所有已发出的 `send_goal` 响应返回（`responses_complete()`）后，才对每个请求最多发送一次 `async_cancel_goal()`；`ResultCode::UNKNOWN` 永不标记完成（故障闭锁）。
- 维护恢复后 ROS 时间边界 `boundary_` 与 `instance_id`，当 `torque_guard_status` 离开 `{NORMAL, PENDING, READY}` 或过期（`>= 0.2 s`）时立即取消全部活跃请求并屏蔽过期时间戳；同步中继 `{backend}/controller_state` 到 `{external}/controller_state` 和 `{external}/state`。

### 2.4 `GuardedJointTrajectoryController`（`src/guarded_jtc.cpp`）

- 轻量继承 `joint_trajectory_controller::JointTrajectoryController`，完全不修改系统 APT 包。
- 在 `on_configure()` 中读取 `guard_backend_result_timeout_s`（默认 `2.0`，范围 `[0.5, 30.0]`），调用基类 `on_configure()` 后仅重建 `action_server_` 并收紧 `options.result_timeout = 2.0 s`，彻底避免 250 Hz Topic→Action 流式执行下 Action 结果缓存无限增长。
- 运行时修改 `guard_backend_result_timeout_s` 一律拒绝（仅配置期生效，需卸载重载控制器修改）。

---

## 三、完整参数表

### 3.1 `torque_guard_coordinator`

| 参数名 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `arms` | `string[]` | `["left", "right"]` | 纳管臂名列表 |
| `scope` | `string` | `"per_arm"` | `"per_arm"` 或 `"both_arms"` |
| `{side}_controller` | `string` | `"{side}_forward_position_controller"` | 单臂主控制器名 |
| `{side}_controllers` | `string[]` | `[]` | 单臂全部候选控制器列表（适配 `execution:=unified` 四合一） |
| `{side}_ingress` | `string` | `""` | 可选 CSP 轨迹门控节点名（用于调用 `{gate}/cleanup_ready`） |

### 3.2 `torque_guard_trajectory_gate`

| 参数名 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `arm` | `string` | `"left"` | `"left"` 或 `"right"` |
| `backend` | `string` | `"{arm}_torque_guard_jtc"` | 私有受保护 JTC 后端命名空间 |
| `external` | `string` | `"{arm}_joint_trajectory_controller"` | 对外公开 Action/Topic 命名空间 |

### 3.3 `GuardedJointTrajectoryController`

| 参数名 | 类型 | 默认值 | 动态修改 | 说明 |
| --- | --- | --- | :---: | --- |
| `guard_backend_result_timeout_s` | `double` | `2.0` | 否（运行时拒绝） | 后端 Action 结果缓存保留时间（`[0.5, 30.0]` s） |
| *（继承自 JTC 参数）* | — | 继承 | 继承 | 标准 `JointTrajectoryController` 全部参数 |

### 3.4 配套硬件/启动参数（`openarmx_bringup/config/safety/torque_guard.yaml`）

- **启动参数**：`torque_guard_enable`（`false`）、`torque_guard_config`（`""`）、`torque_guard_trip_ratio`（`0.90`）、`torque_guard_release_ratio`（`0.85`）、`torque_guard_trip_duration_s`（`0.10`）、`torque_guard_release_duration_s`（`1.0`）、`torque_guard_scope`（`per_arm`）。
- **硬件 YAML**：`torque_guard_limit_nm`（`[120,120,60,60,14,14,14]`）、`torque_guard_output_limit_nm`（`[108,108,54,54,12.6,12.6,12.6]`）、`torque_guard_feedback_timeout_s`（`0.05`）、`torque_guard_stopped_velocity_rad_s`（`0.02`）、`torque_guard_stop_timeout_s`（`1.0`）、`torque_guard_stop_acceleration`（`[2,2,2,2,3,3.5,3.5]`）、`torque_guard_stop_velocity`（`[1,1,1,1,1,1,1]`）、`torque_guard_hold_kp`（`[150,150,150,150,50,50,50]`）、`torque_guard_hold_kd`（`[15,15,20,15,2.5,2.5,2.5]`）、`torque_guard_rnea_enable`（`true`）、`torque_guard_feedforward_scale`（`0.8`）、`torque_guard_feedforward_limit`（`[20,20,7,7,2,2,2]`）。

---

## 四、完整 ROS 2 接口表

| 节点 | 接口名 | 方向 | 类型 |
| --- | --- | --- | --- |
| `torque_guard_coordinator` | `openarmx_{side}_hardware_params/torque_guard_status` | 订阅（`TRANSIENT_LOCAL`） | `openarmx_interfaces/msg/TorqueGuardStatus` |
| `torque_guard_coordinator` | `~/startup_ready` | 服务服务端 | `std_srvs/srv/Trigger` |
| `torque_guard_coordinator` | `openarmx_{side}_hardware_params/torque_guard_control` | 服务客户端 | `openarmx_interfaces/srv/TorqueGuardControl`（`HEARTBEAT=0`, `CLEANUP_CONFIRMED=1`, `RELEASE=2`, `LINKED_STOP=3`） |
| `torque_guard_coordinator` | `controller_manager/{list_controllers, switch_controller}` | 服务客户端 | `controller_manager_msgs/srv/{ListControllers, SwitchController}` |
| `torque_guard_coordinator` | `{side_ingress}/cleanup_ready` | 服务客户端 | `std_srvs/srv/Trigger` |
| `torque_guard_trajectory_gate` | `{external}/follow_joint_trajectory` ↔ `{backend}/follow_joint_trajectory` | Action 服务端 ↔ 客户端 | `control_msgs/action/FollowJointTrajectory` |
| `torque_guard_trajectory_gate` | `{external}/joint_trajectory` | 订阅 | `trajectory_msgs/msg/JointTrajectory` |
| `torque_guard_trajectory_gate` | `~/cleanup_ready` | 服务服务端 | `std_srvs/srv/Trigger` |
| `torque_guard_trajectory_gate` | `{backend}/controller_state` → `{external}/{controller_state, state}` | 订阅 → 发布 | `control_msgs/msg/JointTrajectoryControllerState` |

---

## 五、编译、自动化测试与诊断工具

```bash
colcon build --packages-select openarmx_torque_guard \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarmx_torque_guard --output-on-failure
```

| 测试项 / 工具 | 类型 | 用途 |
| --- | --- | --- |
| `test_coordinator_lifetime` | GTest / CTest | 3 项生命周期析构 + 4 项启动竞态回归测试 |
| `test_trajectory_gate_lifetime` | GTest / CTest | 门控生命周期、突发流量、取消顺序与 `UNKNOWN` 闭锁测试 |
| `test_guarded_jtc` | GTest / CTest | `guard_backend_result_timeout_s` 范围校验与运行时不可变测试 |
| `test_paired_cycle_trace.py`、`test_probe_metrics.py`、`test_probe_safety.py` | unittest / CTest | 离线周期配对分析、停稳时间窗口统计与探针安全边界测试 |
| `test/fake_matrix.py`、`fake_faults.py`、`coordinator_unavailable.py`、`coordinator_shutdown_stress.py`、`topic_stream_probe.py` | Fake 集成探针 | 隔离域全假硬件矩阵与压力测试（`OPENARMX_GUARD_TESTING=1`，永不打开 CAN） |
| `test/real_probe.py` 与 `libopenarmx_update_loop_trace_preload.so` | 受控诊断工具 | 经授权的现场真机探针（每 200 ms 扫描竞争进程）与受控 `ControllerManager::update()` 计时钩子 |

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
