# openarmx_forward_controller 技术详解

[English Reference](REFERENCE.md) | 简体中文 | [快速入门](README_CN.md)

**版本**：`V6.1`

---

## 一、包信息与目录结构

- **包名**：`openarmx_forward_controller`（`V6.1`，Apache-2.0）
- **导出的 `ros2_control` 插件**：`openarmx_forward_controller/OpenArmXForwardCommandController`（C++ 类 `openarmx_forward_controller::ForwardController`，动态库 `libopenarmx_forward_controller.so`）
- **可执行节点**：`mit_trajectory_adapter`、`mit_trajectory_topic_adapter`、`legacy_position_splitter`、`legacy_gripper_relay.py`
- **适配电机**：J1–J2 **OB04**（峰值 120 Nm）、J3–J4 **OB03**（峰值 60 Nm）、J5–J7 与 J8 夹爪 **OB00**（峰值 14 Nm）

```text
openarmx_forward_controller/
├── CMakeLists.txt
├── package.xml
├── plugin.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── include/openarmx_forward_controller/
│   ├── command.hpp          # 7 轴 Command 结构、限幅校验、StreamOrder 防乱序、fresh() 看门狗
│   ├── controller.hpp       # ForwardController 插件类与 Settings 参数结构体
│   ├── dynamics.hpp         # 基于 openarmx_control_core::Dynamics 的 pImpl 封装
│   ├── feedforward.hpp      # FeedforwardLimiter（幅值限幅 + 变化率限速 + 最终力矩钳位）
│   └── spline_limits.hpp    # Bernstein 凸包细分极值估计与贴边样条导数压平
├── scripts/
│   └── legacy_gripper_relay.py
├── src/
│   ├── controller.cpp       # 实时控制器插件核心实现
│   ├── dynamics.cpp         # 调用 Pinocchio RNEA 动力学前馈
│   ├── legacy_adapter.cpp   # legacy_position_splitter 节点
│   ├── trajectory_adapter.cpp       # mit_trajectory_adapter 节点
│   └── trajectory_topic_adapter.cpp # mit_trajectory_topic_adapter 节点
└── test/                    # CTest 单元测试、零堆分配探针与 Fake 合约测试套件
```

---

## 二、核心原理与机制详解

### 2.1 按模式声明硬件接口

`ForwardController` 配置阶段根据 `control_mode`（支持 `mit` / 别名 `mit_pos`、`mit_full`；`csp`；`speed` / 别名 `vel`）按需申请硬件接口：

| `control_mode` | 申请的命令接口 | 申请的状态接口 |
| --- | --- | --- |
| `mit` | 共 35 个：`{joint}/{position, velocity, effort, kp, kd}` × 7 | `{joint}/position` × 7（若开启 `torque_guard_enable`，追加 J1 的 `torque_guard_{state,event}`） |
| `csp` | 共 7 个：`{joint}/position` × 7 | 同上 |
| `speed` | 共 7 个：`{joint}/velocity` × 7 | 同上 |

### 2.2 无冲击激活与交接机制

- **`on_activate()`**：先读取实测位置 `q_meas`。在 `mit`/`csp` 模式下，若硬件命令接口中保留的上一个目标 `prev_cmd_q` 有限、与 `q_meas` 之差在 `±0.15 rad`（`kMaxBumplessPosDeltaRad`）以内且在 URDF 限位容差（`±1e-3 rad`）内，则直接继承钳位后的 `prev_cmd_q` 作为内部目标 `q_`（完整保留重力下垂补偿偏置）。MIT 模式下同时以钳位后的 `prev_cmd_tau` 初始化 `FeedforwardLimiter`，将速度接口清零，并写入当前配置的 `kp`/`kd`。
- **`on_deactivate()`**：`speed` 模式输出 `0.0` 速度；`mit` 模式**只清零速度接口**，保留 `position`、`effort`、`kp`、`kd`，让接管控制器或硬件驻留无缝承接，消除切换瞬间的末端下坠。

### 2.3 三通道输入校验、防乱序与看门狗

三条订阅通道均采用 `QoS(1).best_effort()`，经互斥校验后写入无锁 `realtime_tools::RealtimeBuffer<Command>`：

1. **`~/commands`（`Input::Simple`，`Float64MultiArray`）**：
   - 7 维手臂数组（MIT/CSP 为位置，Speed 为速度）；当 `legacy_gripper_enable == true`（仅 MIT/CSP）时接受 8 维 `[q1..q7, gripper_m]`，夹爪经 `[0, 0.044]` m 限幅后通过非实时话题 `~/legacy_gripper_command` 转发。
   - 手臂目标按轴钳位至 URDF 限位；开启 `velocity_limit_enable` 时按 `±vmax[i] * dt` 斜坡限速。`q_only_derivatives` 默认 `"zero"`（`v=0, a=0`，使 RNEA 输出纯重力补偿）；设为 `"difference"` 时差分估算速度与加速度。
2. **`~/joint_reference`（`Input::Reference`，`JointReference7`）**：
   - 原子下发 7 轴 `{position, velocity, acceleration}` 与 `joint_names`、`source_stamp`、`sequence`、`active`、`validity_timeout_s`。
   - 若任意关节超出 URDF 位置限位或违背速度/加速度上限，整包拒收；且在每个 250 Hz `update()` 中二次复检（保证动态收紧限幅立刻生效）。
3. **`~/mit_full_commands`（`Input::Full`，`MitFullCommand7`）**：
   - 仅限 MIT 模式，直接指定 `{position, velocity, kp, kd, effort}`，**旁路内部 RNEA 与 `FeedforwardLimiter`**，但仍强制受 `max_effort` 和电机增益范围校验（OB04/OB03：`kp ∈ [0, 5000]`、`kd ∈ [0, 100]`；OB00：`kp ∈ [0, 500]`、`kd ∈ [0, 5]`）。

- **按发布者独立防乱序（`StreamOrder`）**：以 `(stream_id, RMW publisher_gid)` 为键（最多缓存 64 路，自动清理超过 `1.0 s` 的过期发布者）。拒绝 `sequence <= last` 或 `stamp < last` 的重复/乱序包，除非前序流已超时且新包时间戳严格递增。
- **指令看门狗（`fresh()`）**：有效 TTL 为 `min(command_timeout_s, c.validity_timeout_s)`，要求 `active == true`、`arrival >= activation_`、`0 <= steady_now - arrival <= ttl`，且对 `Reference`/`Full` 校验 ROS 时间戳未超期。超时后 MIT/CSP 保持上一帧 `q_` 且 `v=0, a=0`（MIT 恢复配置 `kp`/`kd` 与重力补偿）；Speed 归零。

### 2.4 Pinocchio RNEA 与 `FeedforwardLimiter` 链路（MIT 模式）

`openarmx_control_core::Dynamics` 在 `on_configure()` 阶段解析 `robot_description` 构建 Pinocchio 模型，校验连杆质量非负、惯性张量半正定（`min_eigenvalue >= -1e-10`），预分配 `pinocchio::Data` 并预热缓存，保证 250 Hz `update()` 全程**零堆内存分配**。

每轴前馈力矩计算链路如下：

```text
Input::Full（外部直控）:  c.effort -> clamp(±max_effort[i]) -> 同步刷新 limiter previous[i]
内部 RNEA 前馈:           RNEA(q, v, a) * feedforward_scale
                           -> [开启 ff_limit] clamp(±ff_max[i])                  (ff_capped)
                           -> [开启 ff_slew]  prev + clamp(Δ, ±ff_rate[i]*dt)
                           -> [开启 ff_limit] 二次 clamp(±ff_max[i])              (ff_shaped，硬限幅优先于变化率)
                           -> clamp(±max_effort[i])                              (最终下发力矩并存入 previous[i])
```

### 2.5 Speed 模式外环控制律

- `velocity_law == "direct"`（默认）：直接输出目标速度 `v[i]`（超时归零）。
- `velocity_law == "reference_plus_position_error"`：收到新鲜 `JointReference7` 时输出 `v[i] + speed_kout * (q_[i] - measured_q[i])`，并受 `±vmax[i]` 钳位。

### 2.6 `TorqueGuard` 联锁与原子参数更新

- `torque_guard_enable == true` 时，`update()` 每控制周期读取硬件 `torque_guard_state`：只要状态非有限或处于 `STOPPING(3)`、`HOLD(4)`、`RECOVERY(5)`、`LOCKED(7)`，立即置位阻断，将内部目标与前馈复位到 `measured_q`，刷新 `activation_` 与 `guard_source_boundary_`，并在退出保护后丢弃恢复前的时间戳旧包。
- 动态调参回调先拷贝 `Settings` 整批校验，**任一参数非法则整批拒绝**，杜绝半更新状态；开启 `torque_guard_enable` 时禁止运行时动态修改 `gravity`。

### 2.7 `mit_trajectory_adapter` 与 Bernstein 样条防越界原理（`spline_limits.hpp`）

`mit_trajectory_adapter` 为 MIT 模式提供标准 `FollowJointTrajectory` Action 接口，内部调用官方 `joint_trajectory_controller::Trajectory`（`VARIABLE_DEGREE_SPLINE`：仅位置走线性、位置+速度走三次 Hermite、位置+速度+加速度走五次 Hermite），按 `control_rate`（默认 250 Hz）采样并发布 `JointReference7`：

1. **起始边界容差与回拉前缀（`start_state_bound_tolerance`，默认 `0.2°`，上限 `0.5°`）**：允许真机起步编码器微小漂移以及单调回归限位内的前缀点，但终点必须严格在 URDF 限位内。
2. **Bernstein 凸包细分贴边微过冲压平（`clamp_segment_boundary_derivatives`）**：将每段三次/五次多项式转为 Bernstein 基，通过深度 `8` 的 de Casteljau 递归细分精确判定区间内部是否鼓出限位。当贴边航点产生 `<= 5e-3 rad` 的微小样条鼓包时，逐级清零端点加速度、外向端点速度乃至双端速度（最多 3 轮），从数学上保证连续曲线严格留在 `[lower, upper]` 内。
3. **可选均匀时间重参数化（`trajectory_retime_enable`，默认 `false`）**：基于 Bernstein 导数上界统一拉长轨迹时长（拉长超过 `1.2*T + 0.25 s` 则返回 `INVALID_GOAL`），不改变几何路径。
4. **运行期多重守护**：监控 FPC `~/state` 心跳与模式、`/joint_states` 新鲜度、`safety_alert` 故障锁存与 `torque_guard_status`，任一异常立即中止当前轨迹。

### 2.8 配套辅助节点

- **`mit_trajectory_topic_adapter`**：将 `{arm}_joint_trajectory_controller/joint_trajectory` 话题桥接到同名 `follow_joint_trajectory` Action，连续抢占时只保留最新一条待发轨迹。
- **`legacy_gripper_relay.py`**：100 Hz 多线程非实时夹爪中继。默认 `backend:="topic"` 转发 8 维兼容指令并可托管外部 `GripperCommand` Action Server（支持到位判定与堵转检测）；`backend:="action"` 转发至下游夹爪 Action 并带频率限制与死区过滤。
- **`legacy_position_splitter`**：可选节点，将旧版 8 维 `legacy/{left,right}/commands` 拆分为 7 维手臂 + 1 维夹爪指令。

---

## 三、完整参数表

### 3.1 `OpenArmXForwardCommandController` 插件参数

| 参数名 | 类型 | 默认值 | 动态修改 | 约束与说明 |
| --- | --- | --- | --- | --- |
| `joints` | `string[]` | `{}` | 否 | 7 个不重复的手臂关节名（J1–J7） |
| `control_mode` | `string` | `"mit"` | 否 | `mit`（`mit_pos`/`mit_full`）、`csp`、`speed`（`vel`） |
| `robot_description` | `string` | `""` | 否 | 用于 Pinocchio RNEA 与 URDF 限位的 XML 字符串 |
| `velocity_law` | `string` | `"direct"` | 否 | `direct` \| `reference_plus_position_error`（Speed 模式） |
| `q_only_derivatives` | `string` | `"zero"` | 否 | `zero` \| `difference`（`~/commands` 速度/加速度求法） |
| `legacy_gripper_enable` | `bool` | `false` | 否 | 允许 8 维 `[q1..q7, gripper_m]` 输入（仅 MIT/CSP） |
| `torque_guard_enable` | `bool` | `false` | 否 | 申请硬件 `torque_guard_{state,event}` 并启用联锁 |
| `max_effort` | `double[7]` | `[120, 120, 60, 60, 14, 14, 14]` | 否 | 最终硬力矩钳位（Nm，有限且 `> 0`） |
| `rnea_enable` | `bool` | `true` | 是 | MIT 模式开启 Pinocchio RNEA 前馈 |
| `feedforward_scale` | `double` | `0.8` | 是 | RNEA 前馈缩放倍数，`[0.0, 2.0]` |
| `feedforward_effort_limit_enable` | `bool` | `true` | 是 | 开启内部前馈幅值上限 |
| `feedforward_slew_rate_enable` | `bool` | `true` | 是 | 开启内部前馈变化率限速 |
| `feedforward_effort_limit` | `double[7]` | `[20, 20, 7, 7, 2, 2, 2]` | 是 | 内部前馈单轴上限（Nm） |
| `feedforward_slew_rate` | `double[7]` | `[8, 8, 4, 4, 2, 2, 2]` | 是 | 内部前馈变化率上限（Nm/s） |
| `command_timeout_s` | `double` | `0.1` | 是 | 指令看门狗 TTL，`(0.0, 1.0]` s |
| `speed_kout` | `double` | `5.0` | 是 | Speed 模式外环位置误差增益（`s^-1`，`[0, 100]`） |
| `gravity` | `double[3]` | `[0.0, 0.0, -9.81]` | 是* | 模型系重力加速度（`m/s²`）；*`torque_guard_enable` 为真时锁定 |
| `velocity_limit_enable` | `bool` | `true` | 是 | 启用 `max_velocity` 限速 |
| `acceleration_limit_enable` | `bool` | `false` | 是 | 启用 `max_acceleration` 限加速度 |
| `max_velocity` | `double[7]` | `[4.5, 4.5, 6.0, 6.0, 9.9, 9.9, 9.9]` | 是 | 关节速度上限（rad/s） |
| `max_acceleration` | `double[7]` | `[2.0, 2.0, 2.0, 2.0, 3.0, 3.5, 3.5]` | 是 | 关节加速度上限（rad/s²） |
| `kp_joint1`..`kp_joint4` | `double` | 各 `150.0` | 是 | J1–J4（OB04/OB03）MIT 刚度，`[0, 5000]` |
| `kp_joint5`..`kp_joint7` | `double` | 各 `50.0` | 是 | J5–J7（OB00）MIT 刚度，`[0, 500]` |
| `kd_joint1`, `kd_joint2`, `kd_joint4` | `double` | 各 `15.0` | 是 | J1/J2/J4 MIT 阻尼，`[0, 100]` |
| `kd_joint3` | `double` | `20.0` | 是 | J3 MIT 阻尼，`[0, 100]` |
| `kd_joint5`..`kd_joint7` | `double` | 各 `2.5` | 是 | J5–J7 MIT 阻尼，`[0, 5]` |

### 3.2 `mit_trajectory_adapter` 参数

| 参数名 | 类型 | 默认值 | 说明与范围 |
| --- | --- | --- | --- |
| `arm` | `string` | `"left"` | `left` \| `right` |
| `torque_guard_enable` | `bool` | `false` | 订阅 `torque_guard_status` 并启用保护联锁 |
| `control_rate` | `double` | `250.0` | 样条采样与发布频率（Hz），`[60, 250]` |
| `joint_state_timeout_s` | `double` | `0.05` | `/joint_states` 最大允许延迟（s），`(0, 0.2]` |
| `start_state_bound_tolerance` | `double` | `0.0034906585`（`0.2°`） | 只读起始边界容差（rad），`[0, 0.5°]` |
| `max_velocity` | `double[7]` | `[0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5]` | 航点与采样速度上限（rad/s） |
| `max_acceleration` | `double[7]` | `[2.0, 2.0, 2.0, 2.0, 3.0, 3.5, 3.5]` | 航点与采样加速度上限（rad/s²） |
| `acceleration_limit_enable` | `bool` | `false` | 启用加速度校验 |
| `trajectory_retime_enable` | `bool` | `false` | 开启基于 Bernstein 导数上界的均匀时间拉长 |
| `executor_controller` | `string` | `"{arm}_forward_position_controller"` | 下游 FPC 节点名 |
| `action_name` | `string` | `"{arm}_joint_trajectory_controller/follow_joint_trajectory"` | 对外 Action 服务名 |

### 3.3 `legacy_gripper_relay.py` 参数

| 参数名 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `backend` | `string` | `"topic"` | `topic` \| `action` |
| `command_timeout_s` | `double` | `0.1` | 指令超时（s） |
| `action_min_interval_s` / `action_deadband_m` | `double` | `0.04` / `0.0005` | action 后端最小发送间隔（s）与位置死区（m） |
| `cancel_timeout_s` / `pending_timeout_s` | `double` | `0.25` / `1.0` | action 后端取消 / RPC 超时（s） |
| `action_server_enable` | `bool` | `true` | `topic` 模式下托管 `GripperCommand` Action Server |
| `goal_tolerance` | `double` | `0.001` | Action 到位容差（m） |
| `stall_velocity_threshold` / `stall_timeout` | `double` | `0.0001` / `1.0` | 堵转速度阈值（m/s）与持续时长（s） |
| `action_max_duration_s` | `double` | `5.0` | 单次夹爪动作最大执行时间（s） |
| `arm_selection` | `string` | `"both"` | `both` \| `left` \| `right` |
| `target_topic_suffix` | `string` | `"gripper_controller"` | `gripper_controller` \| `gripper_forward_position_controller` |

---

## 四、ROS 2 接口与 96 维遥测定义

### 4.1 `OpenArmXForwardCommandController`

| 接口名 | 方向 | 消息类型 | 说明 |
| --- | --- | --- | --- |
| `~/commands` | 订阅 | `std_msgs/msg/Float64MultiArray` | 7 维手臂目标（或 8 维含夹爪） |
| `~/joint_reference` | 订阅 | `openarmx_interfaces/msg/JointReference7` | 原子 `{q, dq, ddq}` + 序号/时间戳/TTL |
| `~/mit_full_commands` | 订阅 | `openarmx_interfaces/msg/MitFullCommand7` | 仅 MIT，直控 `{q, dq, kp, kd, effort}` |
| `~/state` | 发布（50 Hz） | `std_msgs/msg/Float64MultiArray` | 96 维 schema 1 实时诊断帧（见下表） |
| `~/legacy_gripper_command` | 发布 | `std_msgs/msg/Float64MultiArray` | 3 维 `[target_m, rx_steady_s, validity_s]` |

**96 维 `~/state` 字段布局（`schema = 1`）**：

| 索引区间 | 含义 |
| --- | --- |
| `0..7` | `schema(1)`、`mode(0=MIT,1=CSP,2=Speed)`、`fresh(0/1)`、`input_type(0..3)`、`sequence`、`arrival_age_s`、`rejected_count`、`feedforward_scale` |
| `8..35` | `q_[0..6]`、`v[0..6]`、`a[0..6]`、限幅前 `tau[0..6]` |
| `36..56` | `measured_q[0..6]`、实际写入 `kp[0..6]`、实际写入 `kd[0..6]` |
| `57..63` | `tau_source(0=关,1=外部Full,2=RNEA)`、`dt`、触发 `max_effort` 钳位轴数、`c.stamp`、`ros_time_s`、`update_steady_s`、`arrival_steady_s` |
| `64..79` | 限幅后实际写入 `effort[0..6]`、`0`、实际下发速度 `velocity[0..6]`、`0` |
| `80..95` | `ff_capped[0..6]`、`ff_shaped[0..6]`、`ff_limit_enable`、`ff_slew_enable` |

### 4.2 适配器与中继节点

| 节点 | 接口名 | 方向 | 类型 |
| --- | --- | --- | --- |
| `mit_trajectory_adapter` | `{action_name}` | Action 服务端 | `control_msgs/action/FollowJointTrajectory` |
| `mit_trajectory_adapter` | `{executor_controller}/joint_reference` | 发布（250 Hz） | `openarmx_interfaces/msg/JointReference7` |
| `mit_trajectory_topic_adapter` | `{arm}_joint_trajectory_controller/joint_trajectory` | 订阅 | `trajectory_msgs/msg/JointTrajectory` |
| `legacy_gripper_relay.py` | `{side}_gripper_controller/gripper_cmd` | Action 服务端（`topic`）/ 客户端（`action`） | `control_msgs/action/GripperCommand` |
| `legacy_gripper_relay.py` | `{side}_gripper_controller/legacy_relay_state` | 发布（100 Hz） | `std_msgs/msg/Float64MultiArray`（4 维） |
| `legacy_position_splitter` | `legacy/{left,right}/commands` | 订阅 | `std_msgs/msg/Float64MultiArray`（8 维） |

---

## 五、命令行调参与调用示例

```bash
# 1. 运行时动态调整右臂 MIT 刚度与前馈比例
ros2 param set /right_forward_position_controller kp_joint1 120.0
ros2 param set /right_forward_position_controller feedforward_scale 0.85

# 2. 下发单帧 JointReference7
ros2 topic pub --once /right_forward_position_controller/joint_reference \
  openarmx_interfaces/msg/JointReference7 \
  "{joint_names: ['openarmx_right_joint1','openarmx_right_joint2','openarmx_right_joint3','openarmx_right_joint4','openarmx_right_joint5','openarmx_right_joint6','openarmx_right_joint7'], sequence: 1, active: true, validity_timeout_s: 0.1, position: [0.0,0.0,0.0,0.3,0.0,0.0,0.0], velocity: [0,0,0,0,0,0,0], acceleration: [0,0,0,0,0,0,0]}"

# 3. 查看 96 维实时诊断遥测
ros2 topic echo --once /right_forward_position_controller/state
```

---

## 六、编译与自动化测试

```bash
colcon build --packages-select openarmx_forward_controller \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarmx_forward_controller --output-on-failure
```

| 测试项 | 覆盖范围 |
| --- | --- |
| `test_command`（gtest / CTest） | `Command` 校验、OB04/OB03/OB00 增益范围、`StreamOrder`、`fresh()` |
| `test_feedforward`（gtest / CTest） | `FeedforwardLimiter` 幅值/变化率优先级与外部直控旁路 |
| `test_spline_limits`（gtest / CTest） | Bernstein 位置/导数极值估计与贴边样条导数压平 |
| `test_legacy_gripper_relay.py`（pytest / CTest） | 话题/Action 状态机、死区、堵转与超时恢复 |
| `update_probe`、`dynamics_probe` | 实时路径零堆分配审计（启用 `EIGEN_RUNTIME_NO_MALLOC`） |
| `test/run_fake_suite.py`、`run_compatibility_suite.py` | GenericSystem Fake 与 MoveIt2 端到端兼容性回归套件 |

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
