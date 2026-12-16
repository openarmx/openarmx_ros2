# openarmx_cartesian_trajectory_controller 技术详解

[English Reference](REFERENCE.md) | 简体中文 | [快速入门](README_CN.md)

**版本**：`V6.1`

---

## 一、包信息与目录结构

- **包名**：`openarmx_cartesian_trajectory_controller`（`V6.1`，Apache-2.0）
- **导出的 `ros2_control` 插件**：`openarmx_cartesian_trajectory_controller/CartesianTrajectoryController`（C++ 类 `openarmx_cartesian_trajectory_controller::CartesianTrajectoryController`，继承 `joint_trajectory_controller::JointTrajectoryController`）
- **参数库**：由 `generate_parameter_library` 从 `config/openarmx_cartesian_trajectory_controller_parameters.yaml` 自动生成
- **适配电机**：J1–J2 **OB04**（峰值 120 Nm）、J3–J4 **OB03**（峰值 60 Nm）、J5–J7 **OB00**（峰值 14 Nm）

```text
openarmx_cartesian_trajectory_controller/
├── CMakeLists.txt
├── package.xml
├── openarmx_cartesian_trajectory_controller.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── config/
│   └── openarmx_cartesian_trajectory_controller_parameters.yaml
├── doc/
│   └── userdoc.rst
├── include/openarmx_cartesian_trajectory_controller/
│   ├── cartesian_trajectory.hpp
│   └── cartesian_trajectory_controller.hpp
├── src/
│   ├── cartesian_trajectory.cpp
│   └── cartesian_trajectory_controller.cpp
└── test/
    ├── cartesian_trajectory_controller_params.yaml
    ├── test_cartesian_trajectory.cpp
    ├── test_cartesian_trajectory_controller.cpp
    └── test_load_cartesian_trajectory_controller.cpp
```

---

## 二、核心原理与校验机制详解

### 2.1 基于 JTC 继承与非实时预处理架构

`CartesianTrajectoryController` 继承自 `joint_trajectory_controller::JointTrajectoryController`：
- 在 `on_configure()` 中显式销毁基类的关节输入入口（`joint_command_subscriber_.reset(); action_server_.reset();`），同时完整保留 JTC 的 250 Hz 实时 `update()` 插值循环与 `~/controller_state` 发布器；
- 所有笛卡尔样条拟合、全路径微分逆解与限位/奇异校验均在非实时 `reference_callback()` 中随轨迹接收完成预处理，不阻塞 250 Hz 实时线程。

### 2.2 运动学接口加载与 URDF 限位提取

- 通过 `pluginlib` 动态加载 `kinematics_interface::KinematicsInterface`（默认 `kinematics_interface_kdl/KinematicsInterfaceKDL`，也可配置为 `kinematics_interface_pinocchio/KinematicsInterfacePinocchio`）；
- 采用 Humble 两参数接口 `kinematics_->initialize(get_node()->get_node_parameters_interface(), ctc_params_.kinematics.tip)` 完成初始化；
- 解析 `robot_description` URDF，校验 `params_.joints` 与 `base -> tip` 运动链顺序严格一致，并提取每轴的 `joint_lower_`、`joint_upper_`、`joint_has_limits_` 与 `joint_max_velocity_`。

### 2.3 执行前四步全轨迹预检（`build_joint_trajectory`）

1. **消息头与起点检查**：拒绝空航点、`frame_id` 非空且不等于 `kinematics.base`、未来 `header.stamp`、非有限 `last_commanded_state_` 起点 `q_seed` 或起点 FK 失败。
2. **航点合法性与时间规划（`build_cartesian_waypoints`）**：
   - 自动在 `t = 0` 插入当前末端位姿，检查每点位置有限且四元数非零；
   - **显式时间戳轨迹**：强制 `time_from_start` 严格递增（跳过 `i == 0 && t == 0.0`），并校核每段速度不超过 `1.05 * max_cartesian_speed` 与 `1.05 * max_angular_speed`；
   - **无时间戳轨迹**：通过 `min_segment_duration()` 自动合成时长（`peak_speed_ratio = 1.5`，下限为 `resample_dt`）。
3. **笛卡尔样条插值（`CartesianTrajectory`）**：
   - 使用内置兼容 Humble 的 `fill_cubic_spline_velocities()` 构建 $C^1$ 连续三次 Hermite 平移样条，姿态沿四元数最短弧做共享时间剖面的 SLERP，并以当前实际末端速度作为初始切线。
4. **全路径微分逆解预检（`solve_ik_along_path`）**：
   - 按 `resample_dt` 等步长重采样（末尾采样点对齐至 `path.duration()`），调用 `convert_cartesian_deltas_to_joint_deltas()`，对**每一个采样点**依次执行 5 项校验条件：

| 校验门禁 | 阈值 | 拦截原因 |
| --- | --- | --- |
| 奇异 / 单步跳变 | `\|delta_q[i]\| <= 0.35 rad`（`kMaxStepJumpRad`） | 靠近奇异点导致关节瞬间大幅甩动 |
| 关节速度上限 | `\|delta_q[i]\| / dt <= 1.25 * joint_max_velocity_[i]` | 超出 URDF 关节最大角速度 |
| 关节位置上限 | `[joint_lower_[i] - 1e-3, joint_upper_[i] + 1e-3]`（钳位入 `[lo, hi]`） | 超出 URDF 关节活动范围 |
| 途中 FK 可达性 | `pos_err <= 0.05 m`，`rot_err <= 0.25 rad` | 轨迹中途偏离可达空间或逆解发散 |
| 终点 FK 收敛性 | `pos_err <= 0.015 m`，`rot_err <= 0.08 rad` | 最终目标位姿未能精确到达 |

### 2.4 双校验模式（`strict` vs `best_effort`）与 MIT/CSP 统一协同

- **全部航点通过**：将生成的 `JointTrajectory` 注入 JTC 执行，并在 `~/validation_event` 发布 `ACCEPTED|<total_points>|`。
- **`validation_mode == "strict"`（默认）**：任一航点/采样失败则整段拒收（0 点执行），终端打印含具体航点号、关节名与越界数值的英文日志，并发布 `REJECTED|0|<total_points>|<diagnostic>`。
- **`validation_mode == "best_effort"`**：从 `candidate = first_failed_wp - 1` 向下递减至 `1`，对前缀 `1..candidate` 重新拟合样条并完整复跑逆解预检。找到最长有效前缀后平稳执行至该航点停止，并发布 `PARTIAL|<candidate>|<total_points>|<diagnostic>`；若无有效前缀则发布 `REJECTED|0|<total_points>|<diagnostic>`。
- **与 Action 层的双模式统一**：在 `execution:=unified` 中，启动参数 `cartesian_validation_mode`（`strict` | `best_effort`）同时配置 CSP 的本控制器/Action 网关与 MIT 的 `openarmx_cartesian_trajectory_adapter`，保证两种硬件模式下笛卡尔轨迹双模式语义完全一致。

---

## 三、完整参数表

定义于 `config/openarmx_cartesian_trajectory_controller_parameters.yaml`：

| 参数名 | 类型 | 默认值 | 约束与说明 |
| --- | --- | --- | --- |
| `kinematics.plugin_name` | `string` | `"kinematics_interface_kdl/KinematicsInterfaceKDL"` | 非空；`KDL` 或 `Pinocchio` 插件类名 |
| `kinematics.plugin_package` | `string` | `"kinematics_interface"` | 非空；导出运动学基类的包名 |
| `kinematics.base` | `string` | *（必填）* | 非空；运动链基座坐标系 / 输入轨迹参考系 |
| `kinematics.tip` | `string` | *（必填）* | 非空；末端 TCP 连杆名 |
| `kinematics.alpha` | `double` | `0.01` | `>= 0.0`；DLS 阻尼因子 |
| `max_cartesian_speed` | `double` | `0.1` | `> 0.0`；最大线速度（m/s） |
| `max_angular_speed` | `double` | `0.5` | `> 0.0`；最大角速度（rad/s） |
| `resample_dt` | `double` | `0.01` | `> 0.0`；重采样与微分逆解步长（s） |
| `validation_mode` | `string` | `"strict"` | `"strict"` \| `"best_effort"` |
| `robot_description` | `string` | *（必填）* | 从控制器节点读取的 URDF XML |
| *（继承自 JTC 参数）* | — | — | `joints`、`command_interfaces`、`state_interfaces`、`state_publish_rate`、`constraints.*` 等 |

---

## 四、ROS 2 接口

| 接口名 | 方向 | 类型 | 格式与说明 |
| --- | --- | --- | --- |
| `~/cartesian_reference` | 订阅 | `trajectory_msgs/msg/MultiDOFJointTrajectory` | `SystemDefaultsQoS().keep_last(1)`；读取 `header.frame_id`、`header.stamp`、`points[k].transforms[0]`、`points[k].time_from_start` |
| `~/validation_event` | 发布 | `std_msgs/msg/String` | `ACCEPTED\|<total>\|`、`PARTIAL\|<prefix>\|<total>\|<diag>` 或 `REJECTED\|0\|<total>\|<diag>` |
| `~/controller_state` | 发布 | `control_msgs/msg/JointTrajectoryControllerState` | 继承自 JTC 的实时轨迹跟踪状态 |

*（基类 JTC 的 `~/joint_trajectory` 订阅与 `~/follow_joint_trajectory` Action Server 已在 `on_configure()` 中显式关闭。）*

---

## 五、编译与测试说明（ROS 2 Humble）

```bash
# ROS 2 Humble 推荐编译命令
colcon build --packages-select openarmx_cartesian_trajectory_controller \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=OFF
```

**为何在 ROS 2 Humble 下需传 `-DBUILD_TESTING=OFF`**：
控制器本体代码已完整适配 ROS 2 Humble（内置 `fill_cubic_spline_velocities`、`#if RCLCPP_VERSION_GTE(29, 0, 0)` URDF 宏分支、两参数 `kinematics_->initialize`）。而 `test/` 下的 3 个上游衍生 GMock 目标（共 36 个测试用例）仍调用 Jazzy/Rolling 版 `ros2_control` 测试 API（如 `controller_interface/test_utils.hpp`、`ControllerInterfaceParams`、三参数 `initialize`）。在 Humble 下建议通过 `openarmx_cartesian_trajectory_adapter` 单元测试与 CSP 仿真/真机实测验证。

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
