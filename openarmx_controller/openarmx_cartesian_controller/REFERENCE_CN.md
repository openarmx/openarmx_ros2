# openarmx_cartesian_controller 技术详解

[English Reference](REFERENCE.md) | 简体中文 | [快速入门](README_CN.md)

**版本**：`V6.1`

---

## 一、包信息与目录结构

- **包名**：`openarmx_cartesian_controller`（`V6.1`，CC-BY-NC-SA-4.0）
- **导出的 `ros2_control` 插件**：`openarmx_cartesian_controller/OpenArmXCartesianController`（C++ 类 `openarmx_cartesian_controller::OpenArmXCartesianController`，动态库 `libopenarmx_cartesian_controller.so`）
- **适配电机**：J1–J2 **OB04**（峰值 120 Nm）、J3–J4 **OB03**（峰值 60 Nm）、J5–J7 **OB00**（峰值 14 Nm）

```text
openarmx_cartesian_controller/
├── CMakeLists.txt
├── package.xml
├── plugin.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── include/openarmx_cartesian_controller/
│   ├── command_arbiter.hpp     # Pose/Twist 互斥仲裁、DDS 粘包保护、Wrench 独立看门狗
│   ├── controller.hpp          # OpenArmXCartesianController 插件类定义
│   ├── kinematics_dynamics.hpp # 共享 Pinocchio FK/雅可比/RNEA + FD 虚拟惯量 CRBA 模型
│   ├── shaper.hpp              # AxisReference 二阶临界阻尼关节整形器
│   ├── solvers.hpp             # DLS / QP (PGS + Active-Set LDLT) / FD 求解引擎
│   └── types.hpp               # 参数结构体、response_mode 预设、前馈限幅与自适应缩放函数
├── src/
│   ├── controller.cpp          # 250 Hz 实时主循环、MIT 低速跟踪/齿槽补偿、无冲击交接
│   ├── kinematics_dynamics.cpp # Pinocchio 模型校验与预热
│   └── solvers.cpp             # 三求解器数学实现、刹车曲线、肘部奇异正则、正交零空间
└── test/
    └── test_cartesian_controller.cpp  # 20 项 GTest 单元测试
```

---

## 二、架构原理与四层防抖机制详解

### 2.1 250 Hz 进程内实时主循环与共享 Pinocchio 模型

完成 `on_configure()` 后，`update()` 全程在 `controller_manager` 的 250 Hz 实时线程中以**零堆内存分配**运行：
- 非实时订阅回调通过无锁 `realtime_tools::RealtimeBuffer` 传入 `PoseCommand`、`TwistCommand`、`WrenchCommand` 和 `CartesianSettings`；
- `KinematicsDynamics` 从 `robot_description` 构建单个 Pinocchio 模型（校验各连杆惯性张量半正定），一次预分配完成 FK、基座系 6×7 几何雅可比、`ElbowGeometry`（肩/肘/TCP 坐标）及 RNEA 逆动力学计算；
- 为 `fd` 求解器额外构建零重力虚拟惯量模型 `fd_model`/`fd_data` 计算 CRBA 惯量矩阵 $H(q)$；
- 遥测话题 `~/current_pose` 与 `~/diagnostics` 通过 `RealtimePublisher` 每 5 个控制周期（50 Hz）发布。

### 2.2 第一层：指令仲裁与前馈滤波（`CommandArbiter`，`command_arbiter.hpp`）

- **Pose 与 Twist 严格互斥**：两路均校验 `arrival >= activation_time_s_` 且未超过 `command_timeout_s`（默认 `0.20 s`）。若同时活跃，拒绝混合，累计 `conflict_count_`，速度归零并安全保持（`MotionSource::NONE`）。
- **单帧跳变拦截（Pose Jump Guard）**：单帧位置跳变超过 `max_pose_jump_pos_m`（`0.35 m`）或姿态跳变超过 `max_pose_jump_rot_rad`（`1.50 rad`）直接拒收并累计 `jump_reject_count_`。
- **DDS 粘包尖峰抑制与帧间前馈保持**：由连续位姿差分估算前馈速度时，强制 `effective_dt = max(input_dt, 0.004)`，防止两帧 DDS 包因系统调度在 0.4 ms 内密集到达算出 `> 10 m/s` 虚假尖峰；对极端尖峰硬钳位（`5.0 m/s`、`15.0 rad/s`），经一阶低通滤波（`input_velocity_cutoff_hz`：`precision` 6 Hz / `fast` 18 Hz）后，在 50–90 Hz 上游帧间隔内保持前馈速度连续输出，仅在断流超过 `max(1.5 * last_input_dt, 0.035)` 时指数衰减。
- **Twist 与叠加 Wrench 通道**：支持 `base_frame` 与 `tip_frame`（自动旋转至基座系）。Twist 超时按 `exp(-twist_decay_rate * dt)` 平滑制动；Wrench 拥有独立看门狗 `wrench_timeout_s`（`0.15 s`）与硬幅值钳位（`30.0 N` / `8.0 Nm`）。

### 2.3 第二层：三求解器与奇异/超调抑制机制（`solvers.cpp`）

1. **`qp`（默认，带制动包络与正交零空间的盒约束速度级 QP）**：
   - **平方根物理制动曲线**：由关节加速度上限 `amax` 推导末端可制动减速度（`a_lin_brake = 0.25 * min(amax[0..3])`、`a_ang_brake = 0.45 * min(amax[4..6])`），将期望速度钳位在物理制动曲线内：
     $$v_{\text{cmd}} = \min\!\left(K_p \|e_{\text{eff}}\|,\; \sqrt{2 \, a_{\text{brake}} \, \|e\|}\right)$$
     大行程保持全速，临近终点自动贴合最大减速度收敛，急停超调降为 `0`。
   - **同向安全前馈**：仅保留与当前位姿误差同向的前馈分量 `max(0, v_ff · dir)`，经细误差门控 `fine_gate` 并再次受 $v_{\text{brake}}$ 封顶，高速反向切换瞬间立刻截断滞后反向分量，有效消除反向过冲。
   - **肘部奇异正则化**：手臂接近完全伸直（`J4 -> 0`）时，`regularize_elbow_singularity_jacobian()`（`kEffectiveFlexionScale = 0.55`）向 J4 注入内收杠杆分量，使肘部平滑屈曲脱奇异。
   - **正交动态锚点零空间稳定器**：在良态区间（$\sigma_{\min} > 0.025$）构造精确任务空间投影 $P_{\text{task}} = J_w^T(J_w J_w^T + 10^{-8} I)^{-1} J_w$，将 `prev_dq` 投影入任务空间以消除快速往复运动中 J2 的单向累积棘轮漂移，施加正交零空间速度阻尼（`0.25 * N^T N`），并围绕运动速度门控的动态跟随锚点 `qp_anchor_`（每次起手对齐当前姿态、运动中仅积分任务空间分量 $P_{\text{task}}\dot{q}$、触碰限位裕量自动顺应）抑制高频 VR 招手漂移，绝不向任何写死默认姿势强拉，也不向 6-DOF 末端精度泄漏。
   - **零堆分配求解**：先尝试无约束 `LDLT`；若触发边界约束，执行投影 Gauss-Seidel（最多 40 轮）并在有效集稳定时调用栈上 `7×7` Active-Set `LDLT` 精修。
   - **可实现性门控**：在 `nonconverged_policy = hold_last | strict` 下由 `strict_step_realizable()`（`kMinAlongRatio = 0.92`、`kMaxOrthoRatio = 0.035`）拦截不可行步进。
2. **`dls`**：6 轮（`fast` 10 轮）位置级 Gauss-Newton 阻尼最小二乘（自适应奇异阻尼 `sigma_thresh = 0.045`、`max_extra = 0.14`）叠加导纳速度偏移；Twist/纯 Wrench 下采用速度级 DLS。
3. **`fd`**：基于虚拟惯量 CRBA $H(q)^{-1}$ 的 Scherzinger 前向动力学，由虚拟弹簧力矩 + 原生外部 Wrench 驱动，带任务空间速度跟踪、零空间阻尼与频率无关阻尼衰减；因本身具备二阶动力学特性，直接输出不再叠加 `AxisReference`。

- **物理反馈误差约束（Tracking Leash）**：对 `dls`/`qp` 强制将 `q_solver_` 约束在 `measured_q ± tracking_leash_rad` 与 URDF 限位交集内，防止求解器参考状态偏离实际关节位置。

### 2.4 第三层：二阶临界阻尼关节整形器（`AxisReference`，`shaper.hpp`）

对 `dls` 与 `qp` 的 7 个关节逐轴运行，**MIT / CSP / Speed 三模式完全共用**：

$$a = \omega_n^2 (q_{\text{target}} - q) - 2 \zeta \omega_n \dot{q}$$

- **离散制动距离前瞻**：每控制周期按最大减速度约束速度不超过 $v_{\text{brake}} = \min\!\left(\frac{|e|}{\Delta t},\, \frac{-a_{\max}\Delta t + \sqrt{(a_{\max}\Delta t)^2 + 8 a_{\max}|e|}}{2}\right)$，保证任意大幅阶跃零超调、无回弹。
- **速度 / 加速度 / 可选加加速度三重硬钳位** + 控制器级单周期最大步长拦截 `max_single_tick_step_rad`（`0.15 rad`）。
- **终点精确落位与限位边界速度重同步**：末周期误差在 `amax`/`jmax` 范围内直接精确收敛至目标位置以消除离散微幅振荡；位置钳位到 `[lo, hi]` 后反算 `dq = (next - q)/dt`，触及限位边界时速度自动归零，杜绝边界反弹振荡。

**两套动态响应预设（`apply_response_mode_preset`）**：

| 参数 | `precision`（默认，高精度平滑） | `fast`（VR 遥操作快响） |
| --- | --- | --- |
| `shaping_frequency`（`wn`）/ `shaping_damping`（`zeta`） | `8.0` / `1.0` | `26.0` / `0.90` |
| `input_velocity_cutoff_hz` | `6.0` Hz | `18.0` Hz |
| `max_velocity`（J1–J7） | `[2.5, 2.5, 3, 3, 3.5, 3.5, 3.5]` | `[4.5, 4.5, 6, 6, 9.9, 9.9, 9.9]` |
| `max_acceleration`（J1–J7） | `[10, 10, 12, 12, 14, 14, 14]` | `[25, 25, 30, 30, 35, 35, 35]` |
| `pose_kp_linear` / `pose_kp_angular` | `8.0` / `6.0` | `18.0` / `15.0` |
| `qp_smooth_weight` / `dls_iterations` | `0.08` / `6` | `0.02` / `10` |
| `fd_stiffness_linear` / `angular` / `damping_250hz` | `160` / `120` / `0.96` | `240` / `180` / `0.94` |

### 2.5 第四层（MIT 专用）：低速消抖、齿槽自学习抵消与双向自适应缩放

`csp` 模式直接写平滑后的 `q_ref_`（摩擦与齿槽由电机 20 kHz 内部伺服环抑制）；`speed` 模式输出 `clamp(dq_cmd + speed_kout*(q_ref_ - measured_q), ±vmax)`。

`mit` 模式将电机底层 20 kHz `Kp/Kd` 保持在安静默认值（零高频啸叫），由上位机 250 Hz 叠加：

1. **限幅 RNEA 动力学前馈**：输入限幅后的 `ddq_cmd` 计算 `RNEA * feedforward_scale`（开启 `wrench_effort_feedforward_enable` 时再叠加 `J^T F * wrench_ff_scale`），经 `FeedforwardLimiter` 限幅与变化率限速。
2. **带宽受限闭环追踪补偿（`mit_tracking_comp`）**：
   - **低通 P + V**（10 Hz 截止）：消除重力残差与稳态滞后，不放大高频编码器噪声；
   - **衰减积分 I（Leaky Integral）**（`tracking_i_leak_s = 4.0 s`）：有效抑制积分饱和；
   - **平滑库仑摩擦前馈**：`eff_friction_coulomb * tanh(dq_cmd / friction_vel_eps)`，消除低速静摩擦粘滑（Stick-Slip）效应；
   - **在线 2 次谐波 SPR Lyapunov 空间齿槽抵消器**：基于无噪 `q_ref_` 与空间周期 `cogging_cycles_per_rev = [189, 189, 189, 189, 140, 140, 140]`（OB04/OB03 为 `189`，OB00 为 `140`），在 `[0.25, 11.0]` Hz 频段在线辨识 1/2 次谐波权重（`cogging_leak_s = 15.0 s`、径向幅值限幅），输出采用**次声包络**：`0–12 Hz` 100% 抵消，`12–16 Hz` 线性淡出，`>= 16 Hz` 归零，绝不激发电机高频啸叫。
3. **双向平滑自适应增益缩放（`comp_gain_scale_`，时间常数 `0.15 s`）**：实时对比当前 `(kp, kd)` 与启动标称值 `(nominal_kp_, nominal_kd_)`：
   - **下调保护（`< 1.0`）**：`min(clamp((kd_ratio - 0.25)/0.75, 0, 1), clamp(kp_ratio, 0, 1))`，当通过 `KpKdPanel` 把电机 `Kd` 降到 `<= 25%` 时平滑衰减到 `0`，杜绝 250 Hz 相位裕度不足导致的自激振荡；
   - **上调增强（`> 1.0`）**：仅当 `kp_ratio >= 1.0` **且** `kd_ratio >= 1.0` 时才平滑提升至最高 `1.5×`（摩擦与齿槽上限封顶于 `min(1.0, g_scale)`）。

### 2.6 方案 A 无下坠交接与 `TorqueGuard` 联锁

- **激活**：读取上一个硬件命令 `prev_cmd_q`（与 `measured_q` 差值 `<= 0.15 rad` 且在 URDF 限位内）初始化 `q_solver_` / `q_ref_`，MIT 模式同时将 `prev_cmd_tau` 无缝拆分给 `ff_limiter_` 与 `tracking_i_`，高举姿态切换下坠 `< 1 mm`。
- **停用**：MIT 模式下只清零速度接口，完整保留 `position`、`effort`、`kp`、`kd`。
- **TorqueGuard**：开启 `torque_guard_enable` 后监测 `<joints[0]>/torque_guard_{state,event}`，阻断期间将目标、整形器、积分与齿槽权重全部安全复位至 `measured_q`。

---

## 三、完整参数表

*（“动态”列表示支持 `ros2 param set` 运行时热修改；批量设置时先应用 `response_mode` 预设，再叠加同批次显式参数覆盖。）*

| 参数名 | 类型 | 默认值 | 动态 | 说明 |
| --- | --- | --- | :---: | --- |
| `joints` | `string[]` | `{}` | 否 | 7 个不重复手臂关节名 |
| `control_mode` | `string` | `"mit"` | 否 | `mit`（`mit_pos`/`mit_full`）、`csp`、`speed`（`vel`） |
| `robot_description` | `string` | `""` | 否 | Pinocchio 用 URDF XML |
| `base_frame` / `tip_frame` | `string` | `"openarmx_body_link0"` / `"openarmx_left_link7_pico"` | 否 | 运动链基座系与末端系 |
| `solver_type` | `string` | `"qp"` | 是 | `dls` \| `qp` \| `fd` |
| `response_mode` | `string` | `"precision"` | 是 | `precision` \| `fast` |
| `nonconverged_policy` | `string` | `"best_effort"` | 是 | `best_effort` \| `hold_last` \| `strict` |
| `max_fallback_cycles` | `int` | `8` | 是 | `hold_last` 连续不可解升级为严格保持的周期数 |
| `torque_guard_enable` | `bool` | `false` | 否 | 绑定硬件 `torque_guard_*` 状态接口 |
| `rnea_enable` / `rnea_acceleration_enable` | `bool` | `true` / `true` | 是 | 开启 RNEA 及限幅加速度项（MIT） |
| `feedforward_scale` | `double` | `0.8` | 是 | RNEA 前馈缩放（`[0, 2]`） |
| `feedforward_effort_limit_enable` / `slew_rate_enable` | `bool` | `true` / `true` | 否 | 开启 RNEA 幅值/变化率限幅 |
| `feedforward_effort_limit` / `slew_rate` | `double[7]` | `[20,20,7,7,2,2,2]` / `[8,8,4,4,2,2,2]` | 是 | RNEA 上限（Nm）/ 变化率上限（Nm/s） |
| `gravity` | `double[3]` | `[0.0, 0.0, -9.81]` | 否 | 重力加速度矢量（`m/s²`） |
| `mit_tracking_comp_enable` | `bool` | `true` | 是 | 开启上位机 250 Hz MIT 跟踪补偿 |
| `tracking_kp` | `double[7]` | `[280,280,180,160,70,70,70]` | 是 | 低通位置误差增益（Nm/rad） |
| `tracking_ki` / `tracking_i_limit` | `double[7]` | `[400,400,260,240,90,90,90]` / `[6,6,3.5,3.5,1.2,1.2,1.2]` | 是 | 衰减积分增益 / 积分限幅（Nm） |
| `tracking_i_leak_s` | `double` | `4.0` | 是 | 积分泄漏时间常数（s） |
| `tracking_kv` / `tracking_kv_cutoff_hz` | `double[7]` / `double` | `[14,14,6,0,0,0,0]` / `10.0` | 是 | 低通速度误差增益 / 截止频率（Hz） |
| `friction_coulomb` / `friction_vel_eps` | `double[7]` / `double` | `[0.45,0.30,0.22,0.35,0.08,0.10,0.08]` / `0.015` | 是 | 库仑摩擦前馈（Nm）/ `tanh` 过渡速度（rad/s） |
| `cogging_comp_enable` | `bool` | `true` | 是 | 开启 2 次谐波空间齿槽抵消 |
| `cogging_cycles_per_rev` | `double[7]` | `[189,189,189,189,140,140,140]` | 是 | 每转齿槽空间周期数（OB04/OB03=189，OB00=140） |
| `cogging_adapt_gain` | `double[7]` | `[120,100,60,60,25,25,35]` | 是 | SPR Lyapunov 在线学习增益 |
| `cogging_torque_limit` / `cogging_leak_s` | `double[7]` / `double` | `[1.8,1.5,0.8,0.8,0.25,0.25,0.40]` / `15.0` | 是 | 基波力矩上限（Nm，2 次谐波为 0.5×）/ 泄漏时间（s） |
| `kp_joint1`..`kp_joint7` | `double` | `150,150,150,150,50,50,50` | 是 | 运行时 MIT Kp（`[0, 2000]`） |
| `kd_joint1`..`kd_joint7` | `double` | `15,15,20,15,2.5,2.5,2.5` | 是 | 运行时 MIT Kd（`[0, 80]`） |
| `speed_kout` | `double` | `10.0` | 否 | Speed 模式外环位置反馈增益（1/s） |
| `velocity_limit_enable` / `acceleration_limit_enable` / `jerk_limit_enable` | `bool` | `true` / `true` / `false` | 是 | 速度 / 加速度 / 加加速度限幅开关 |
| `max_velocity` / `max_acceleration` / `max_jerk` | `double[7]` | `[2.5..3.5]` / `[10..14]` / `[50..50]` | 是 | 关节运动学上限（`rad/s`、`rad/s²`、`rad/s³`） |
| `max_effort` | `double[7]` | `[120,120,60,60,14,14,14]` | 否 | 电机硬力矩上限（Nm，OB04/OB03/OB00） |
| `position_margin` | `double` | `0.02` | 否 | 软限位保护裕度（rad） |
| `output_shaping_enable` / `shaping_frequency` / `shaping_damping` | `bool`/`double`/`double` | `true` / `8.0` / `1.0` | 是 | 二阶整形开关、固有频率 `wn`、阻尼比 `zeta` |
| `tracking_leash_enable` / `tracking_leash_rad` | `bool` / `double[7]` | `true` / `[0.22,0.22,0.25,0.25,0.32,0.32,0.32]` | 是 | 物理反馈误差约束半宽（rad） |
| `max_single_tick_step_rad` | `double` | `0.15` | 是 | 单周期最大角度跳变拦截阈值（rad） |
| `command_timeout_s` / `wrench_timeout_s` | `double` | `0.20` / `0.15` | 是 | 运动 / 力通道看门狗超时（s，`[0.02, 2.0]`） |
| `pose_jump_guard_enable` / `max_pose_jump_pos_m` / `rot_rad` | `bool`/`double`/`double` | `true` / `0.35` / `1.50` | 是 | 单帧位姿瞬移拦截 |
| `max_cartesian_linear_speed` / `angular_speed` / `twist_decay_rate` | `double` | `0.50` / `1.50` / `12.0` | 是/是/否 | Twist 速度限幅与超时衰减速率 |
| `pose_feedforward_enable` / `input_velocity_cutoff_hz` | `bool` / `double` | `true` / `6.0` | 是 | 位姿前馈速度与低通截止频率（Hz） |
| `max_pos_fb_err_m` / `max_rot_fb_err_rad` | `double` | `0.08` / `0.35` | 是 | QP 位姿反馈误差饱和值 |
| `elbow_singularity_reg_enable` | `bool` | `true` | 是 | 肘部伸直奇异雅可比正则化 |
| `pose_kp_linear` / `pose_kp_angular` | `double` | `8.0` / `6.0` | 是 | QP 位姿误差比例增益（1/s） |
| `dls_damping` / `iterations` / `step` / `tolerance` / `max_iter_joint_step` | `double`/`int` | `0.02` / `6` / `0.5` / `1e-4` / `0.15` | 是 | DLS 求解参数 |
| `qp_position_weight` / `rotation_weight` / `smooth_weight` / `damping` | `double` | `1.0` / `0.35` / `0.08` / `0.001` | 是 | QP 代价权重 |
| `qp_step` / `qp_tolerance` / `qp_max_iterations` | `double`/`int` | `0.8` / `1e-4` / `40` | 否 | QP PGS 求解器控制参数 |
| `qp_nullspace_posture_enable` / `weight` / `kp` | `bool`/`double` | `true` / `0.12` / `2.5` | 是 | 正交动态锚点零空间稳定与阻尼参数 |
| `qp_posture_nominal` / `qp_posture_weights` | `double[7]` | `[0,0.08,0,1.4,0,0,0]` / `[0.4,3,0,0.8,0.4,1,0.4]` | 是 | 旧版兼容参数（动态锚点下不再使用写死姿态） |
| `fd_stiffness_linear` / `angular` / `damping_250hz` | `double` | `160.0` / `120.0` / `0.96` | 是 | FD 虚拟弹簧刚度与阻尼系数 |
| `fd_virtual_inertia` / `max_pos_err_m` / `max_rot_err_rad` | `double` | `0.10` / `0.08` / `0.35` | 否 | FD 虚拟惯量与误差上限 |
| `fd_velocity_tracking_gain` / `velocity_reg` / `nullspace_damping_gain` | `double` | `12.0` / `0.02` / `18.0` | 是 | FD 速度跟踪与零空间阻尼增益 |
| `wrench_admittance_enable` / `wrench_effort_feedforward_enable` | `bool` | `true` / `false` | 是 | 虚拟导纳 / 可选 MIT 直接 `J^T F` 力矩前馈 |
| `admittance_linear_gain` / `angular_gain` | `double` | `0.004` / `0.02` | 是 | 导纳系数（`m/s per N`、`rad/s per Nm`） |
| `max_wrench_force` / `max_wrench_torque` / `wrench_ff_scale` | `double` | `30.0` / `8.0` / `1.0` | 是/是/否 | 外力/外力矩钳位与直接前馈系数 |

---

## 四、ROS 2 接口与 35 维 `~/diagnostics` 字段定义

| 话题名 | 方向 | 消息类型 | QoS / 频率 |
| --- | --- | --- | --- |
| `~/target_pose` | 订阅 | `geometry_msgs/msg/PoseStamped` | `KeepLast(1)` `BEST_EFFORT`（`base_frame` 或留空） |
| `~/target_twist` | 订阅 | `geometry_msgs/msg/TwistStamped` | `KeepLast(1)` `BEST_EFFORT`（`base_frame` 或 `tip_frame`） |
| `~/target_wrench` | 订阅 | `geometry_msgs/msg/WrenchStamped` | `KeepLast(1)` `BEST_EFFORT`（`base_frame` 或 `tip_frame`） |
| `~/current_pose` | 发布 | `geometry_msgs/msg/PoseStamped` | `KeepLast(1)`，50 Hz（`base_frame`） |
| `~/diagnostics` | 发布 | `std_msgs/msg/Float64MultiArray` | `KeepLast(1)`，50 Hz（35 维见下表） |

**35 维 `~/diagnostics` 布局（`data[0] = 1.0`）**：

| 索引区间 | 含义 |
| --- | --- |
| `0..5` | `version(1.0)`、`solver_type(0=DLS,1=QP,2=FD)`、`active_source(0=NONE,1=POSE,2=TWIST)`、`pose_fresh`、`twist_fresh`、`wrench_fresh` |
| `6..9` | `pos_error_m`、`rot_error_rad`、`solver_iterations`、`cycle_us`（实时循环耗时） |
| `10..15` | `conflict_count`、`jump_reject_count`、`rejected_msgs`、`guard_blocked`、`dt`、`converged` |
| `16..20` | `response_mode(0=PRECISION,1=FAST)`、`step_jump_guards`、`nonconverged_policy(0..2)`、`step_blocked \|\| strict_hold`、`control_mode(0=mit,1=csp,2=speed)` |
| `21..27` | 硬件接口实时回读 `kp[0..6]`（CSP/Speed 模式为 `0.0`） |
| `28..34` | 硬件接口实时回读 `kd[0..6]`（CSP/Speed 模式为 `0.0`） |

---

## 五、编译与自动化测试（20 项 GTest）

```bash
colcon build --packages-select openarmx_cartesian_controller \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarmx_cartesian_controller --output-on-failure
```

`test/test_cartesian_controller.cpp` 共包含 **20 项单元测试**，覆盖：
- Pinocchio 基座系雅可比差分校验与 FD CRBA 正定性；
- `dls` / `qp` / `fd` 三求解器位姿、视觉伺服速度与导纳力控收敛；
- `CommandArbiter` 冲突锁存、看门狗、跳变拦截与力钳位；
- 250 Hz 实时性能基准（远低于 4 ms 预算）；
- 限位边界防反弹、75 Hz VR 阶梯整形与平滑 RNEA、肘部奇异逃逸、QP Active-Set LDLT 精修、`strict_step_realizable` 尺度不变性、零空间防累积漂移、平方根制动包络零超调与突发 3 Hz 剧烈振荡回归；
- `MitTrackingCompScaleTest.BidirectionalAttenuationAndBoostWithDampingProtection`（低 `Kp/Kd` 平滑衰减与高 `Kp/Kd` 阻尼保护增幅）。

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
