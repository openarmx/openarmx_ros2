# openarmx_control_core 技术详解

[English Reference](REFERENCE.md) | 简体中文 | [功能概览](README_CN.md)

**版本**：`V6.1`

---

## 一、包信息与目录结构

- **功能包名**：`openarmx_control_core`（`V6.1`，`Apache-2.0`）
- **导出目标**：`openarmx_control_core::openarmx_control_core`（共享库 `libopenarmx_control_core.so`，C++17）
- **依赖项**：`Eigen3`、`pinocchio`（测试依赖 `ament_cmake_gtest`）
- **电机峰值参考**：J1–J2 **OB04**（120 Nm）、J3–J4 **OB03**（60 Nm）、J5–J7 **OB00**（14 Nm）

```text
openarmx_control_core/
├── CMakeLists.txt
├── package.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── include/openarmx_control_core/
│   ├── dynamics.hpp          # Pinocchio RNEA PIMPL 封装（Dynamics）
│   └── torque_guard.hpp      # 纯头文件 TorqueGuard、StopReference、GuardConfig/State/Reason
├── src/
│   └── dynamics.cpp          # 启用 -DEIGEN_RUNTIME_NO_MALLOC -UNDEBUG 编译
└── test/
    └── test_torque_guard.cpp # 13 项 GTest 单元测试
```

---

## 二、预分配逆动力学封装（`Dynamics`）

定义于 `include/openarmx_control_core/dynamics.hpp` 与 `src/dynamics.cpp`（命名空间 `openarmx_control_core`，`using Values = std::array<double, 7>;`）。

### 2.1 公开接口

| 方法 | 签名与功能说明 |
| --- | --- |
| `configure` | `void configure(const std::string &xml, const std::vector<std::string> &joints, const std::array<double, 3> &gravity)` — 调用 `pinocchio::urdf::buildModelFromXML()` 构建模型，校验连杆质量与半正定惯性张量，定位 7 个 1 自由度关节（`nq()==1 && nv()==1`），预分配 `pinocchio::Data` 与 `q`/`v`/`a` 缓冲，设置重力并执行一次预热 `compute(0, 0, 0)`。 |
| `gravity` | `void gravity(const std::array<double, 3> &g)` — 就地更新 `model.gravity.linear()`。 |
| `compute` | `Values compute(const Values &q, const Values &dq, const Values &ddq)` — 将 7 轴位置/速度/加速度拷贝至预分配向量缓存槽位，调用 `pinocchio::rnea()` 并提取 7 轴关节力矩。 |
| `lower` / `upper` | `const Values &lower() const` / `const Values &upper() const` — 返回 7 轴 URDF 位置下限与上限。 |

### 2.2 惯性校验与零堆分配保障

- **惯性张量半正定校验**：遍历 `model.inertias`，拒绝非有限或负质量、非有限质心偏移、非有限惯性矩阵，以及 `Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>` 求解失败或最小特征值 `< -1e-10` 的模型。
- **零堆分配编译期约束**：`CMakeLists.txt` 对 `src/dynamics.cpp` 启用 `EIGEN_RUNTIME_NO_MALLOC` 与 `-UNDEBUG`，确保 `compute()` 内部任何意外 Eigen 堆分配立即触发断言。

---

## 三、固定尺寸力矩安全状态机（`TorqueGuard` 与 `StopReference`）

纯头文件定义于 `include/openarmx_control_core/torque_guard.hpp`（`using Seven = std::array<double, 7>;`）。

### 3.1 枚举与配置校验

- **`GuardState : uint8_t`**：`Disabled(0)`、`Normal(1)`、`Pending(2)`、`Stopping(3)`、`Hold(4)`、`Recovery(5)`、`Ready(6)`、`Locked(7)`。
  - `blocked()` 定义为 `state >= Stopping && state != Ready`（在 `Stopping`、`Hold`、`Recovery`、`Locked` 为真）。
- **`GuardReason : uint8_t`**：`None(0)`、`Overload(1)`、`Feedback(2)`、`MotorFault(3)`、`StopTimeout(4)`、`Coordinator(5)`、`JointLimit(6)`、`LinkedArm(7)`、`InvalidReference(8)`。
- **`GuardConfig::validate()`**：要求全部参数有限为正，`limit[i] <= {120, 120, 60, 60, 14, 14, 14}`，`trip <= 1.0`，`release < trip`，`feedback_s <= 0.5`，`trip_s <= 10.0`，`release_s <= 60.0`，`stop_s <= 10.0`，`heartbeat_s <= 10.0`。

### 3.2 `TorqueGuard::update(sample, now, reference_done)` 核心规则

1. **单调时钟检查**：`now` 非有限或出现倒退（`now < last_now_`）立即锁存 `Locked`（`Feedback`）。
2. **逐轴反馈与故障完整性检查**（`i = 0..6`）：
   - `sample.fault[i] || !sample.running[i]` → `lock(now, MotorFault, i, tau)`（保留首故障关节索引）；
   - `q/dq/tau/received` 非有限、`sequence == 0`、`now < received`、`now - received > feedback_s` 或 `sequence`/`received` 倒退 → `lock(now, Feedback)`。
3. **32 样本中位速度与位置跨度停稳窗口（`kVelocityWindow = 32`）**：
   - 在序号递增且时间间隔 `>= 4 ms` 时入队 `(|dq|, q, received)`；
   - `stop_observations()[i]`（只读诊断接口，与恢复逻辑共用同一判据）计算：
     - `history_ready = (samples >= 5 && duration_s >= 0.08)`
     - `stopped = history_ready && median_abs_velocity < stopped_velocity && position_range < stopped_velocity * duration_s`
   - 中位滤波可滤除孤立单帧速度毛刺，同时 `position_range` 可拦截“速度读数为零但位置持续漂移”的伪静止状态。
4. **协调器心跳超时检查**：`now - heartbeat_ > heartbeat_s` 锁存 `Locked`（`Coordinator`）。
5. **滞回过载触发**：仅在逐轴序号推进时累计过载时长；单轴 `|tau[i]| >= limit[i] * trip` 持续 `>= trip_s` 进入 `Stopping` 并递增 `event`；短时尖峰或不同关节间不累加。
6. **制动 → 保持 → 恢复 → 就绪握手**：
   - `Stopping` 状态下满足 `reference_done && all_stopped` 转入 `Hold`；超时 `stop_s` 则锁存 `Locked`（`StopTimeout`，保留原过载关节号）；
   - 停稳且 7 轴均在递增样本下严格满足 `|tau[i]| < limit[i] * release` 满 `release_s` → 进入 `Recovery` 并置 `physically_ready = true`；
   - 协调器按匹配 `event` 依次调用 `acknowledge(event)` 与 `release(event)`，转入 `Ready`。
7. **不可恢复 `Locked` 锁存**：进入 `Locked` 后后续 `lock()` 调用立即返回，保留首次不可恢复根因与 `event` 编号，直至重建运行时实例。

### 3.3 `StopReference` 制动参考生成器

- `kPositionTolerance = 0.001` rad；默认 `amax = {2, 2, 2, 2, 3, 3.5, 3.5}` rad/s²，`vmax = {1×7}` rad/s。
- **`reset(p, v)`**：若非有限、超出 `[lower - 0.001, upper + 0.001]` 或 `|dq| > vmax + 1e-9`，置 `valid = false`；有效时将量化反馈钳位入 `[lower, upper]` 并将 `<= 0.02 rad/s` 的外向边界速度归零。
- **`step(dt)`**：若 `!valid` 或 `dt` 不在 `(0, 0.05]` 则失效；逐轴按 `v = dq - clamp(dq, -amax*dt, amax*dt)` 减速，梯形积分 `p = q + 0.5*(dq + v)*dt` 并计算 `ddq = (v - dq)/dt`；越界时钳位位置、速度加速度归零并置 `valid = false`。
- **`done()`**：7 轴均满足 `|dq[i]| <= 1e-9` 时返回 `true`。

---

## 四、编译与自动化测试（`test_torque_guard`，13 项 GTest）

```bash
colcon build --packages-select openarmx_control_core \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarmx_control_core --output-on-failure
```

`test/test_torque_guard.cpp` 完整覆盖：
- 滞回触发/恢复（`90%/100 ms` 与 `85%/1 s`）及匹配 `event` 编号的 `acknowledge`/`release` 握手；
- 短尖峰与跨关节不累加、重复样本不推进计时、非法 `GuardConfig` 拒收；
- 反馈超时、电机故障、心跳超时、时钟倒退、序号倒退锁存及首发根因保留；
- 中位速度抗毛刺、持续低速移动拒绝、零速度位置漂移拒绝、`StopTimeout` 精准分离首发过载关节（`J1`）与未停稳关节（`J7`）；
- `StopReference` 边界量化钳位（`±0.001 rad`）、外向微速归零与受限减速验证。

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
