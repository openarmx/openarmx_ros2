# openarmx_cartesian_controller Technical Reference

English | [简体中文](REFERENCE_CN.md) | [Quick Start](README.md)

**Version**: `V6.1`

---

## 1. Package Overview & Directory Layout

- **Package**: `openarmx_cartesian_controller` (`V6.1`, CC-BY-NC-SA-4.0)
- **Exported `ros2_control` Plugin**: `openarmx_cartesian_controller/OpenArmXCartesianController` (`openarmx_cartesian_controller::OpenArmXCartesianController`, `libopenarmx_cartesian_controller.so`)
- **Hardware Motors**: J1–J2 **OB04** (120 Nm peak), J3–J4 **OB03** (60 Nm peak), J5–J7 **OB00** (14 Nm peak)

```text
openarmx_cartesian_controller/
├── CMakeLists.txt
├── package.xml
├── plugin.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── include/openarmx_cartesian_controller/
│   ├── command_arbiter.hpp     # Pose/Twist mutual exclusion, DDS guard, Wrench watchdog
│   ├── controller.hpp          # OpenArmXCartesianController class definition
│   ├── kinematics_dynamics.hpp # Shared Pinocchio FK/Jacobian/RNEA + FD virtual-inertia CRBA
│   ├── shaper.hpp              # AxisReference 2nd-order critically damped shaper
│   ├── solvers.hpp             # DLS, QP (PGS + Active-Set LDLT), FD solver engine
│   └── types.hpp               # Settings, presets, FeedforwardLimiter, comp_gain_scale helpers
├── src/
│   ├── controller.cpp          # 250 Hz RT loop, MIT tracking/cogging comp, bumpless handoff
│   ├── kinematics_dynamics.cpp # Pinocchio model validation & pre-warming
│   └── solvers.cpp             # Solver math, braking curve, elbow reg, orthogonal nullspace
└── test/
    └── test_cartesian_controller.cpp  # 20 GTest cases
```

---

## 2. Architecture, Principles & Anti-Jitter Mechanisms

### 2.1 Real-Time 250 Hz Pipeline & Shared Pinocchio Model

After `on_configure()`, `update()` runs strictly inside `controller_manager`'s 250 Hz thread with **zero heap allocations**:
- Non-RT subscribers write `PoseCommand`, `TwistCommand`, `WrenchCommand`, and `CartesianSettings` into lock-free `realtime_tools::RealtimeBuffer` slots.
- `KinematicsDynamics` builds a single Pinocchio model from `robot_description` (validating PSD link inertias), extracts 7 arm joints + URDF limits + `base_frame` / `tip_frame`, and computes FK, base-frame 6×7 geometric Jacobian, `ElbowGeometry` (`p_shoulder`, `p_elbow`, `p_tcp`), and RNEA inverse dynamics.
- For the `fd` solver, a second zero-gravity virtual-inertia Pinocchio model (`fd_model`/`fd_data`) computes the CRBA inertia matrix $H(q)$ (proximal links mass `max(0.01, fd_virtual_inertia)`, tip link augmented with unit inertia at `tip_frame`).
- Telemetry (`~/current_pose`, `~/diagnostics`) is published every 5 ticks (50 Hz) via `realtime_tools::RealtimePublisher`.

### 2.2 Stage 1 — `CommandArbiter` (`command_arbiter.hpp`)

- **Pose vs Twist Mutual Exclusion**: Both channels are checked against `activation_time_s_` and `command_timeout_s` (`0.20 s`). If both arrive fresh simultaneously, the arbiter refuses blending, increments `conflict_count_`, zeros twists, and holds safely (`MotionSource::NONE`).
- **Pose Jump Guard**: Rejects any single-frame pose teleport exceeding `max_pose_jump_pos_m` (`0.35 m`) or `max_pose_jump_rot_rad` (`1.50 rad`), incrementing `jump_reject_count_`.
- **DDS Packet-Bunching Guard & Inter-Frame Velocity Hold**: When deriving Cartesian feedforward velocity from consecutive poses, clamps `effective_dt = max(input_dt, 0.004)` so OS/DDS sub-ms packet bunching can never fabricate `> 10 m/s` spikes; clamps physically impossible spikes (`5.0 m/s`, `15.0 rad/s`), filters via 1st-order LPF (`input_velocity_cutoff_hz`: `6.0 Hz` precision / `18.0 Hz` fast), and holds the feedforward twist across normal 50–90 Hz inter-frame gaps (decaying via `exp(-dt / 0.02)` only when `sample_age > max(1.5 * last_input_dt, 0.035)`).
- **Twist & Additive Wrench**: Supports `base_frame` or `tip_frame` (auto-rotated to base frame). Twist decays smoothly on timeout via `exp(-twist_decay_rate * dt)`. Wrench has an independent `wrench_timeout_s` (`0.15 s`) auto-zero watchdog and hard norm clamps (`max_wrench_force = 30.0 N`, `max_wrench_torque = 8.0 Nm`).

### 2.3 Stage 2 — Pluggable Solvers (`solvers.cpp`)

1. **`qp` (Default — Box-Constrained Velocity QP with Braking Envelope & Orthogonal Nullspace)**:
   - **Square-Root Physical Braking Curve**: Derives Cartesian braking deceleration from joint `amax` (`a_lin_brake = 0.25 * min(amax[0..3])`, `a_ang_brake = 0.45 * min(amax[4..6])`) and caps commanded velocity at $v_{\text{cmd}} = \min(K_p \|e_{\text{eff}}\|, \sqrt{2 a_{\text{brake}} \|e\|})$ for **zero overshoot** on sudden stops.
   - **Same-Direction Safe Feedforward**: Projects `pose_feedforward_twist` onto the current pose-error direction `max(0, v_ff · dir)` with fine-error gating (`fine_gate`), immediately cutting reverse thrust on rapid reversals, then re-clamps under $v_{\text{brake}}$.
   - **Elbow Singularity Regularization**: Near full arm extension (`J4 -> 0`), `regularize_elbow_singularity_jacobian()` (`kEffectiveFlexionScale = 0.55`) provides inward radial leverage on J4 so the elbow bends smoothly instead of snapping.
   - **Orthogonal Dynamic Nullspace Stabilizer**: Computes exact task-space projector $P_{\text{task}} = J_w^T (J_w J_w^T + 10^{-8} I)^{-1} J_w$ (gated smoothly off near singularities for $\sigma_{\min} \le 0.025$). Projects `prev_dq` into task space to eliminate 1-way J2 swivel ratcheting, applies orthogonal nullspace velocity damping (`0.25 * N^T N`), and stabilizes high-frequency VR waving around a motion-gated dynamic anchor `qp_anchor_` that initializes at the current posture (`0` initial error) and integrates purely task-space motion $P_{\text{task}} \dot{q}$ (yielding at joint-limit margins) without pulling toward any hardcoded sitting pose or leaking into 6-DOF TCP accuracy.
   - **Zero-Allocation Solver**: Solves unconstrained `LDLT` first; if bounds are active, runs Projected Gauss-Seidel (up to `qp_max_iterations = 40`) + stack-allocated (`7×7`) Active-Set `LDLT` polish when the active bound set stabilizes.
   - **Realizability Gate**: Under `nonconverged_policy = hold_last | strict`, `strict_step_realizable()` (`kMinAlongRatio = 0.92`, `kMaxOrthoRatio = 0.035`) blocks unachievable steps (after `max_fallback_cycles = 8` for `hold_last`, escalates to strict hold).
2. **`dls`**: 6-iteration (`10` in `fast`) position-level Gauss-Newton Damped Least Squares with adaptive singularity damping (`sigma_thresh = 0.045`, `max_extra = 0.14`) and additive admittance velocity offset; velocity-level DLS for Twist/wrench-only.
3. **`fd`**: Scherzinger virtual-mass CRBA forward dynamics using $H(q)^{-1}$, virtual Cartesian spring wrench (`fd_stiffness_linear/angular`), native additive external wrench, task-space velocity tracking, nullspace damping, and frequency-independent velocity retention (`pow(fd_damping_250hz, dt * 250)`). Because `fd` is inherently 2nd-order, it bypasses `AxisReference`.

- **Physical Tracking Leash**: For `dls` and `qp`, `q_solver_` is always clamped within `measured_q ± tracking_leash_rad` intersected with URDF limits so the solver can never run away ahead of the physical arm.

### 2.4 Stage 3 — 2nd-Order Critically Damped Shaper (`AxisReference`, `shaper.hpp`)

Applied to all 7 joints for `dls` and `qp` across **MIT, CSP, and Speed**:

$$a = \omega_n^2 (q_{\text{target}} - q) - 2 \zeta \omega_n \dot{q}$$

- **Discrete Braking-Distance Lookahead**: Bounds velocity to $v_{\text{brake}} = \min\!\left(\frac{|e|}{\Delta t},\, \frac{-a_{\max}\Delta t + \sqrt{(a_{\max}\Delta t)^2 + 8 a_{\max}|e|}}{2}\right)$ so large steps decelerate along the physical `amax` envelope with zero overshoot.
- **Triple Physical Clamps**: Velocity (`vmax`), acceleration (`amax`), optional jerk (`jmax`), plus a controller-level `max_single_tick_step_rad` (`0.15 rad`) jump guard.
- **Exact Final-Tick Snap & Limit-Wall Sync**: Cleanly snaps to `target` on the final tick when within `amax`/`jmax` (eliminating discrete micro-chatter), and recomputes `dq = (next - q)/dt` after clamping to `[lo, hi]` so pinning against a joint limit yields exact `dq == 0` with zero wall bounce.

**Response Mode Presets (`apply_response_mode_preset`)**:

| Parameter | `precision` (default) | `fast` (VR / dynamic) |
| --- | --- | --- |
| `shaping_frequency` (`wn`) / `shaping_damping` (`zeta`) | `8.0` / `1.0` | `26.0` / `0.90` |
| `input_velocity_cutoff_hz` | `6.0` Hz | `18.0` Hz |
| `max_velocity` (J1–J7) | `[2.5, 2.5, 3, 3, 3.5, 3.5, 3.5]` | `[4.5, 4.5, 6, 6, 9.9, 9.9, 9.9]` |
| `max_acceleration` (J1–J7) | `[10, 10, 12, 12, 14, 14, 14]` | `[25, 25, 30, 30, 35, 35, 35]` |
| `pose_kp_linear` / `pose_kp_angular` | `8.0` / `6.0` | `18.0` / `15.0` |
| `qp_smooth_weight` / `dls_iterations` | `0.08` / `6` | `0.02` / `10` |
| `fd_stiffness_linear` / `angular` / `damping_250hz` | `160` / `120` / `0.96` | `240` / `180` / `0.94` |

### 2.5 Stage 4 — MIT Output, Low-Speed Tracking/Cogging Canceller & Adaptive Scaling

In `csp` mode, the controller writes `q_ref_` directly (motor internal 20 kHz servo rejects friction/cogging). In `speed` mode, it writes `clamp(dq_cmd + speed_kout * (q_ref_ - measured_q), ±vmax)`.

In `mit` mode, motor-side 20 kHz `Kp/Kd` remain at quiet startup defaults (zero audible coil whine), while the 250 Hz host loop computes:

1. **Bounded RNEA Feedforward**: `compute_rnea(q_ref_, dq_cmd, clamp(ddq_cmd, ±amax)) * feedforward_scale` (+ opt-in `J^T * wrench * wrench_ff_scale` if `wrench_effort_feedforward_enable == true`), filtered by `FeedforwardLimiter` (`ff_max`, `ff_rate`).
2. **Band-Limited Host-Side Compensation (`mit_tracking_comp`)**:
   - **Low-pass P & V** (cutoff `tracking_kv_cutoff_hz = 10 Hz`): eliminates gravity residual & tracking drag without amplifying high-frequency encoder noise.
   - **Leaky Integral**: `tracking_i_ * exp(-dt / tracking_i_leak_s) + eff_ki * q_err * dt` (`tracking_i_leak_s = 4.0 s`), preventing integrator windup.
   - **Smooth Coulomb Friction FF**: `eff_friction_coulomb * tanh(dq_cmd / friction_vel_eps)` eliminates low-speed stick-slip staircases.
   - **Online 2-Harmonic SPR Lyapunov Spatial Cogging Canceller**: Evaluated on noiseless `q_ref_` at `cogging_cycles_per_rev = [189, 189, 189, 189, 140, 140, 140]` (OB04/OB03 = `189`, OB00 = `140`). Adapts 1st and 2nd harmonic weights from `vel_err_filt_` when fundamental/2nd frequency lies in `[0.25, 11.0]` Hz (with `cogging_leak_s = 15.0 s` and radial norm caps), and applies a **sub-audible output envelope**: `100%` active from `0–12 Hz`, linearly fading to `0%` by `16 Hz` so it never excites audible motor whine.
3. **Bidirectional Smooth Gain Scaling (`comp_gain_scale_`, `tau = 0.15 s`)**: Tracks live `(kp, kd)` vs startup `(nominal_kp_, nominal_kd_)`:
   - **Downward (`< 1.0`)**: `min(clamp((kd_ratio - 0.25)/0.75, 0, 1), clamp(kp_ratio, 0, 1))` — smoothly attenuates to `0.0` once `kd_ratio <= 0.25`, preventing 250 Hz phase-margin oscillation when motor `Kp/Kd` is lowered via `KpKdPanel`.
   - **Upward (`> 1.0`)**: Smoothly boosts up to `1.5×` **only** when BOTH `kp_ratio >= 1.0` AND `kd_ratio >= 1.0` (friction/cogging remain capped at `min(1.0, g_scale)`).

### 2.6 Plan A Bumpless Handoff & `TorqueGuard`

- **Activation**: Seeds `q_solver_` and `q_ref_` from `prev_cmd_q` if within `±0.15 rad` of `measured_q` and URDF limits; in MIT mode, seeds `ff_limiter_` + `tracking_i_` from `prev_cmd_tau` so controller switching incurs `< 1 mm` drop even at `Hands Up`.
- **Deactivation**: In MIT mode, zeros velocity only while preserving held `position`, `effort`, `kp`, `kd`.
- **TorqueGuard**: When `torque_guard_enable == true`, claims `<joints[0]>/torque_guard_{state,event}` and holds cleanly whenever `!isfinite(state) || (state >= 3 && state != 6)`, resetting integrators, cogging weights, shaper, and solver to `measured_q`.

---

## 3. Complete ROS 2 Parameter Table

*(Dyn = modifiable at runtime via `ros2 param set`; `response_mode` is applied first inside a multi-parameter batch so explicit overrides in the same call take precedence.)*

| Parameter | Type | Default | Dyn | Meaning |
| --- | --- | --- | :---: | --- |
| `joints` | `string[]` | `{}` | No | 7 distinct arm joint names |
| `control_mode` | `string` | `"mit"` | No | `mit` (`mit_pos`/`mit_full`), `csp`, `speed` (`vel`) |
| `robot_description` | `string` | `""` | No | URDF XML for Pinocchio |
| `base_frame` / `tip_frame` | `string` | `"openarmx_body_link0"` / `"openarmx_left_link7_pico"` | No | Kinematic chain base & tip frames |
| `solver_type` | `string` | `"qp"` | Yes | `dls` \| `qp` \| `fd` |
| `response_mode` | `string` | `"precision"` | Yes | `precision` \| `fast` |
| `nonconverged_policy` | `string` | `"best_effort"` | Yes | `best_effort` \| `hold_last` \| `strict` |
| `max_fallback_cycles` | `int` | `8` | Yes | Cycles before `hold_last` escalates to strict hold |
| `torque_guard_enable` | `bool` | `false` | No | Claim hardware `torque_guard_*` state interfaces |
| `rnea_enable` / `rnea_acceleration_enable` | `bool` | `true` / `true` | Yes | Enable Pinocchio RNEA & bounded `ddq` term (MIT) |
| `feedforward_scale` | `double` | `0.8` | Yes | RNEA multiplier (`[0, 2]`) |
| `feedforward_effort_limit_enable` / `slew_rate_enable` | `bool` | `true` / `true` | No | Enable RNEA amplitude & slew limiters |
| `feedforward_effort_limit` / `slew_rate` | `double[7]` | `[20,20,7,7,2,2,2]` / `[8,8,4,4,2,2,2]` | Yes | RNEA cap (Nm) / slew rate (Nm/s) |
| `gravity` | `double[3]` | `[0.0, 0.0, -9.81]` | No | World gravity vector (`m/s²`) |
| `mit_tracking_comp_enable` | `bool` | `true` | Yes | Enable host 250 Hz MIT tracking compensation |
| `tracking_kp` | `double[7]` | `[280,280,180,160,70,70,70]` | Yes | Filtered position-error gain (Nm/rad) |
| `tracking_ki` / `tracking_i_limit` | `double[7]` | `[400,400,260,240,90,90,90]` / `[6,6,3.5,3.5,1.2,1.2,1.2]` | Yes | Leaky integral gain / cap (Nm) |
| `tracking_i_leak_s` | `double` | `4.0` | Yes | Integral leak time constant (s) |
| `tracking_kv` / `tracking_kv_cutoff_hz` | `double[7]` / `double` | `[14,14,6,0,0,0,0]` / `10.0` | Yes | Filtered velocity-error gain / LPF cutoff (Hz) |
| `friction_coulomb` / `friction_vel_eps` | `double[7]` / `double` | `[0.45,0.30,0.22,0.35,0.08,0.10,0.08]` / `0.015` | Yes | Coulomb friction FF (Nm) / `tanh` width (rad/s) |
| `cogging_comp_enable` | `bool` | `true` | Yes | Enable online 2-harmonic spatial cogging canceller |
| `cogging_cycles_per_rev` | `double[7]` | `[189,189,189,189,140,140,140]` | Yes | Spatial cogging cycles per output rev |
| `cogging_adapt_gain` | `double[7]` | `[120,100,60,60,25,25,35]` | Yes | SPR Lyapunov adaptation gain |
| `cogging_torque_limit` / `cogging_leak_s` | `double[7]` / `double` | `[1.8,1.5,0.8,0.8,0.25,0.25,0.40]` / `15.0` | Yes | 1st-harmonic cap (Nm; 2nd = 0.5×) / leak (s) |
| `kp_joint1`..`kp_joint7` | `double` | `150,150,150,150,50,50,50` | Yes | Runtime MIT Kp (`[0, 2000]`) |
| `kd_joint1`..`kd_joint7` | `double` | `15,15,20,15,2.5,2.5,2.5` | Yes | Runtime MIT Kd (`[0, 80]`) |
| `speed_kout` | `double` | `10.0` | No | Speed-mode outer position feedback gain (1/s) |
| `velocity_limit_enable` / `acceleration_limit_enable` / `jerk_limit_enable` | `bool` | `true` / `true` / `false` | Yes | Enable joint velocity / accel / jerk limits |
| `max_velocity` / `max_acceleration` / `max_jerk` | `double[7]` | `[2.5..3.5]` / `[10..14]` / `[50..50]` | Yes | Joint kinematic limits (`rad/s`, `rad/s²`, `rad/s³`) |
| `max_effort` | `double[7]` | `[120,120,60,60,14,14,14]` | No | Hard motor torque limits (Nm, OB04/OB03/OB00) |
| `position_margin` | `double` | `0.02` | No | Soft joint-limit margin (rad) |
| `output_shaping_enable` / `shaping_frequency` / `shaping_damping` | `bool`/`double`/`double` | `true` / `8.0` / `1.0` | Yes | 2nd-order shaper enable, `wn` (rad/s), `zeta` |
| `tracking_leash_enable` / `tracking_leash_rad` | `bool` / `double[7]` | `true` / `[0.22,0.22,0.25,0.25,0.32,0.32,0.32]` | Yes | Physical feedback leash half-width (rad) |
| `max_single_tick_step_rad` | `double` | `0.15` | Yes | Single-tick step jump guard threshold (rad) |
| `command_timeout_s` / `wrench_timeout_s` | `double` | `0.20` / `0.15` | Yes | Motion / wrench watchdog TTL (s, `[0.02, 2.0]`) |
| `pose_jump_guard_enable` / `max_pose_jump_pos_m` / `rot_rad` | `bool`/`double`/`double` | `true` / `0.35` / `1.50` | Yes | Single-frame pose teleport guard |
| `max_cartesian_linear_speed` / `angular_speed` / `twist_decay_rate` | `double` | `0.50` / `1.50` / `12.0` | Yes/Yes/No | Twist speed clamps & timeout decay rate |
| `pose_feedforward_enable` / `input_velocity_cutoff_hz` | `bool` / `double` | `true` / `6.0` | Yes | Pose-derived FF velocity & LPF cutoff (Hz) |
| `max_pos_fb_err_m` / `max_rot_fb_err_rad` | `double` | `0.08` / `0.35` | Yes | QP pose feedback error saturation |
| `elbow_singularity_reg_enable` | `bool` | `true` | Yes | J4 straight-arm Jacobian regularization |
| `pose_kp_linear` / `pose_kp_angular` | `double` | `8.0` / `6.0` | Yes | QP pose error proportional gains (1/s) |
| `dls_damping` / `iterations` / `step` / `tolerance` / `max_iter_joint_step` | `double`/`int` | `0.02` / `6` / `0.5` / `1e-4` / `0.15` | Yes | DLS solver tuning |
| `qp_position_weight` / `rotation_weight` / `smooth_weight` / `damping` | `double` | `1.0` / `0.35` / `0.08` / `0.001` | Yes | QP cost weights |
| `qp_step` / `qp_tolerance` / `qp_max_iterations` | `double`/`int` | `0.8` / `1e-4` / `40` | No | QP PGS solver controls |
| `qp_nullspace_posture_enable` / `weight` / `kp` | `bool`/`double` | `true` / `0.12` / `2.5` | Yes | Orthogonal dynamic-anchor nullspace stabilizer & damping |
| `qp_posture_nominal` / `qp_posture_weights` | `double[7]` | `[0,0.08,0,1.4,0,0,0]` / `[0.4,3,0,0.8,0.4,1,0.4]` | Yes | Legacy compatibility parameters (unused by dynamic anchor) |
| `fd_stiffness_linear` / `angular` / `damping_250hz` | `double` | `160.0` / `120.0` / `0.96` | Yes | FD virtual spring & damping |
| `fd_virtual_inertia` / `max_pos_err_m` / `max_rot_err_rad` | `double` | `0.10` / `0.08` / `0.35` | No | FD virtual mass & error caps |
| `fd_velocity_tracking_gain` / `velocity_reg` / `nullspace_damping_gain` | `double` | `12.0` / `0.02` / `18.0` | Yes | FD velocity & nullspace damping gains |
| `wrench_admittance_enable` / `wrench_effort_feedforward_enable` | `bool` | `true` / `false` | Yes | Virtual admittance / opt-in direct MIT `J^T F` FF |
| `admittance_linear_gain` / `angular_gain` | `double` | `0.004` / `0.02` | Yes | Admittance gains (`m/s per N`, `rad/s per Nm`) |
| `max_wrench_force` / `max_wrench_torque` / `wrench_ff_scale` | `double` | `30.0` / `8.0` / `1.0` | Yes/Yes/No | Wrench clamps & direct FF scale |

---

## 4. ROS 2 Interfaces & 35-Float `~/diagnostics` Schema

| Topic | Kind | Type | QoS / Rate |
| --- | --- | --- | --- |
| `~/target_pose` | Sub | `geometry_msgs/msg/PoseStamped` | `KeepLast(1)` `BEST_EFFORT` (`base_frame` or empty) |
| `~/target_twist` | Sub | `geometry_msgs/msg/TwistStamped` | `KeepLast(1)` `BEST_EFFORT` (`base_frame` or `tip_frame`) |
| `~/target_wrench` | Sub | `geometry_msgs/msg/WrenchStamped` | `KeepLast(1)` `BEST_EFFORT` (`base_frame` or `tip_frame`) |
| `~/current_pose` | Pub | `geometry_msgs/msg/PoseStamped` | `KeepLast(1)`, 50 Hz (`base_frame`) |
| `~/diagnostics` | Pub | `std_msgs/msg/Float64MultiArray` | `KeepLast(1)`, 50 Hz (35 floats below) |

**35-Float `~/diagnostics` Schema (`data[0] = 1.0`)**:

| Index | Meaning |
| --- | --- |
| `0..5` | `version(1.0)`, `solver_type(0=DLS,1=QP,2=FD)`, `active_source(0=NONE,1=POSE,2=TWIST)`, `pose_fresh`, `twist_fresh`, `wrench_fresh` |
| `6..9` | `pos_error_m`, `rot_error_rad`, `solver_iterations`, `cycle_us` (RT execution time) |
| `10..15` | `conflict_count`, `jump_reject_count`, `rejected_msgs`, `guard_blocked`, `dt`, `converged` |
| `16..20` | `response_mode(0=PRECISION,1=FAST)`, `step_jump_guards`, `nonconverged_policy(0..2)`, `step_blocked \|\| strict_hold`, `control_mode(0=mit,1=csp,2=speed)` |
| `21..27` | Live RT readback `kp[0..6]` from `command_interfaces_` (`0.0` in CSP/Speed) |
| `28..34` | Live RT readback `kd[0..6]` from `command_interfaces_` (`0.0` in CSP/Speed) |

---

## 5. Build & Automated Tests (20 GTest Cases)

```bash
colcon build --packages-select openarmx_cartesian_controller \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarmx_cartesian_controller --output-on-failure
```

`test/test_cartesian_controller.cpp` contains **20 unit & oracle tests** covering:
- Pinocchio base-frame Jacobian vs finite differences & FD CRBA positive-definiteness;
- Pose, Twist (visual servoing), and Wrench admittance convergence across `dls`, `qp`, and `fd`;
- `CommandArbiter` conflict lock, watchdog, pose jump guard, and wrench clamp;
- 250 Hz RT benchmark (`cycle_us` well below 4 ms budget);
- Anti-bounce limit wall, 75 Hz VR stepped input shaper & smooth RNEA, elbow singularity escape, QP active-set LDLT polish, `strict_step_realizable` scale invariance, nullspace posture anti-ratchet, square-root braking envelope zero-overshoot & bursty 3 Hz shake;
- `MitTrackingCompScaleTest.BidirectionalAttenuationAndBoostWithDampingProtection`.

---

## 📞 Contact Us

### Chengdu Changshu Robotics Co., Ltd.
**成都长数机器人有限公司**

| Contact | Information |
|---------|-------------|
| 📧 Email | openarmrobot@gmail.com |
| 📱 Phone / WeChat | +86-17746530375 |
| 🌐 Website | https://openarmx.com/ |
| 🌐 Documentation | http://docs.openarmx.com/ |
| 📍 Address | Daochao Robotics Experience Base (Tomorrow City), Tianjin Humanoid Robot Center, Xiqing District, Tianjin, China |
| 👤 Contact | Mr. Wang |
