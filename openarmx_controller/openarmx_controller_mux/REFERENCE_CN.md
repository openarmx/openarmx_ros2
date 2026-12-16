# openarmx_controller_mux 技术详解

[English Reference](REFERENCE.md) | 简体中文 | [快速入门](README_CN.md)

**版本**：`V6.1`

---

## 一、包信息与目录结构

- **包名**：`openarmx_controller_mux`（`V6.1`，Apache-2.0）
- **可执行节点**：`controller_mux_node`（安装至 `lib/openarmx_controller_mux/controller_mux_node`；ROS 节点名 `"openarmx_controller_mux"`，4 线程 `MultiThreadedExecutor`）
- **内部静态库**：`openarmx_controller_mux_lib`（依赖 `rclcpp`、`rclcpp_action`、`controller_manager_msgs`、`control_msgs`、`openarmx_interfaces`、`tf2_ros`）

```text
openarmx_controller_mux/
├── CMakeLists.txt
├── package.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── include/openarmx_controller_mux/
│   ├── controller_mux_node.hpp   # ROS 2 节点、4 回调组、旁路监听/重放/Action 托管
│   └── mux_state_machine.hpp     # 纯 C++ 四通道仲裁状态机
├── src/
│   ├── controller_mux_node.cpp   # 原子切换工作线程、失步自愈、就绪栅栏、TF2 待机位姿
│   └── main.cpp                  # 4 线程 MultiThreadedExecutor 入口
└── test/
    └── test_mux_state_machine.cpp  # 3 项 GTest 状态机回归测试
```

---

## 二、核心原理与机制详解

### 2.1 三种硬件模式下的四通道映射

`MuxStateMachine` 为单臂管理 4 条逻辑通道（`FORWARD_RT`、`CARTESIAN_RT`、`JOINT_TRAJ`、`CARTESIAN_TRAJ`）：

| 逻辑通道 | `mit` 后端控制器 | `csp` 后端控制器 | `speed` 后端控制器 |
| --- | --- | --- | --- |
| `FORWARD_RT` | `<arm>_forward_position_controller` | `<arm>_forward_position_controller` | `<arm>_forward_position_controller` |
| `CARTESIAN_RT` | `<arm>_cartesian_controller` | `<arm>_cartesian_controller` | `<arm>_cartesian_controller` |
| `JOINT_TRAJ` | `<arm>_mit_joint_trajectory_controller`（隔离 FPC 实例） | `<arm>_jtc_backend`（JTC / Guarded JTC） | *（不支持，返回 `REJECT_UNSUPPORTED`）* |
| `CARTESIAN_TRAJ` | `<arm>_mit_cartesian_trajectory_controller`（隔离 FPC 实例） | `<arm>_cartesian_trajectory_controller` | *（不支持，返回 `REJECT_UNSUPPORTED`）* |

> **为什么 MIT 模式为关节轨迹与笛卡尔轨迹分配两个隔离的 FPC 实例**：彻底隔离轨迹通道与实时 `forward_position_controller` 通道，确保运行轨迹期间不会混入残余的实时 `~/commands`，并让 `controller_manager` 的生命周期切换清晰可观测。

### 2.2 零代理实时快路径与严格不抢占仲裁

- **零代理快路径**：旁路订阅采用 `BEST_EFFORT` QoS（同时兼容 `BEST_EFFORT` 与 `RELIABLE` 发布者）并开启 `ignore_local_publications = true`。当目标实时控制器已经激活（`READY_DIRECT`）时，回调仅刷新活跃时间戳即立刻返回——实时指令直达控制器，**0 µs 转发代理开销**。
- **严格不抢占规则**：
  - 当任一 Action 目标正在执行（`action_busy_ == true`）时，**所有**竞争实时消息与新 Action 目标一律拒收（`REJECT_BUSY`），直至 Action 退出（由 RAII `ScopeExit` 保证所有返回路径必释放锁）；
  - 当另一路实时流仍在 `idle_release_s`（默认 `0.30 s`）活跃窗口内时，竞争通道拒收（`REJECT_BUSY`）；
  - 切换过程中到达的同通道新实时消息（`ALREADY_SWITCHING_SAME`）直接刷新重放槽位，不计入拒绝次数。

### 2.3 `STRICT` 原子切换、失步自愈、就绪栅栏与首帧重放

节点将回调拆分到 4 个回调组（`service_cb_group_`、`monitor_cb_group_`、`observer_cb_group_`、`action_cb_group_`）并在专用工作线程执行切换，杜绝执行器死锁：

1. **原子切换**：调用 `<controller_manager>/switch_controller`，使用 `strictness = STRICT`、`activate_asap = true`、`timeout = switch_timeout_s`。
2. **失步自愈（Desync Resync）**：若 `switch_controller` 返回失败（例如故障暂停或外部 CLI 手动切过控制器导致内部状态失步），自动查询 `<controller_manager>/list_controllers`，筛出当前单臂真实活跃的受管控制器，重新构造 `deactivate_controllers` / `activate_controllers` 并重试一次。
3. **就绪栅栏（Readiness Barrier）**：在 `ready_cv_` 上等待新激活控制器输出新鲜遥测心跳（最长 `readiness_wait_ms = 40 ms`，超时回退 `8 ms`；实时触发与 CSP JTC 需 `1` 个心跳周期，MIT JTC、CSP/MIT 笛卡尔 Action 与原始 CTC 话题需 `2` 个心跳周期）。
4. **单次可靠重放**：就绪后使用 `RELIABLE` 发布器重放缓存的最新触发消息一次（因旁路监听设置了 `ignore_local_publications = true`，不会自激循环），确保单发指令永不丢失。

### 2.4 方案 A 零下坠无冲击交接机制

零下坠切换由 `controller_mux_node` 与底层控制器插件协同完成：
- `STRICT` 原子切换在同一个 250 Hz 实时周期内完成旧控制器停用与新控制器激活；
- 退出控制器在 `on_deactivate()` 中只清零速度接口，完整保留 `command_interfaces_` 中当前保持的 `position`、`effort`（重力与补偿力矩）、`kp`、`kd`；
- 接管控制器在 `on_activate()` 中继承上一个有效 `prev_cmd_q`（距实测 `q` `±0.15 rad` 内）与 `prev_cmd_tau`，在 `Hands Up` 等高重力姿态下 MIT / CSP / Speed 切换下坠均 `< 1 mm`。

### 2.5 待机 TF2 `current_pose` 代发机制

当 `cartesian_controller` 未激活且未处于切换中时，50 Hz（20 ms）定时器查询 TF2 `base_frame -> tip_frame` 并向 `<cartesian_controller>/current_pose` 发布当前末端位姿，避免 VR 遥操作或上位机脚本因无法获取初始位姿而阻塞等待。

---

## 三、完整参数表

| 参数名 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `arm` | `string` | `"left"` | `"left"` 或 `"right"` |
| `control_mode` | `string` | `"mit"` | `"mit"`（`mit_pos`/`mit_full`）、`"csp"`、`"speed"`（`vel`） |
| `controller_manager` | `string` | `"controller_manager"` | `controller_manager` 节点前缀 |
| `base_frame` | `string` | `"openarmx_body_link0"` | 待机位姿查询基座系 |
| `tip_frame` | `string` | `"openarmx_<arm>_link7_pico"` | 待机位姿查询末端系 |
| `forward_controller` | `string` | `"<arm>_forward_position_controller"` | 通道 1（关节实时）控制器名 |
| `cartesian_controller` | `string` | `"<arm>_cartesian_controller"` | 通道 2（笛卡尔实时）控制器名 |
| `joint_trajectory_backend_controller` | `string` | CSP：`<arm>_jtc_backend`；MIT：`<arm>_mit_joint_trajectory_controller`；Speed：`""` | 通道 3（关节轨迹）控制器名 |
| `cartesian_trajectory_backend_controller` | `string` | CSP：`<arm>_cartesian_trajectory_controller`；MIT：`<arm>_mit_cartesian_trajectory_controller`；Speed：`""` | 通道 4（笛卡尔轨迹）控制器名 |
| `initial_active_controller` | `string` | `<forward_controller>` | 启动假设的初始激活控制器 |
| `joint_trajectory_public_action` | `string` | Speed：`""`；其余 `<arm>_joint_trajectory_controller/follow_joint_trajectory` | 对外托管关节轨迹 Action 名 |
| `joint_trajectory_backend_action` | `string` | CSP：`<jtc_backend>/follow_joint_trajectory`；MIT：`<arm>_mit_trajectory_backend/follow_joint_trajectory`；Speed：`""` | 下游关节轨迹 Action 名 |
| `cartesian_trajectory_public_action` | `string` | Speed：`""`；其余 `<arm>_joint_trajectory_controller/follow_cartesian_trajectory` | 对外托管笛卡尔轨迹 Action 名 |
| `cartesian_trajectory_backend_action` | `string` | CSP：`<arm>_ctc_action_backend/follow_cartesian_trajectory`；MIT：`<arm>_mit_ctc_backend/follow_cartesian_trajectory`；Speed：`""` | 下游笛卡尔轨迹 Action 名 |
| `idle_release_s` | `double` | `0.30` | 实时通道空闲释放超时（s，`[0.02, 10.0]`） |
| `switch_timeout_s` | `double` | `1.0` | `switch_controller` RPC 超时（s，`[0.05, 10.0]`） |
| `readiness_wait_ms` | `int` | `40` | 就绪栅栏最大等待时间（ms，`[4, 500]`） |
| `enable_raw_ctc_topic_trigger` | `bool` | CSP 为 `true`，其余 `false` | 监听并重放原始 `<ctc_backend>/cartesian_reference` |

---

## 四、完整 ROS 2 接口与状态 JSON 格式

### 4.1 服务与 Action

| 接口名 | 角色 | 类型 |
| --- | --- | --- |
| `<controller_manager>/switch_controller` | 服务客户端 | `controller_manager_msgs/srv/SwitchController` |
| `<controller_manager>/list_controllers` | 服务客户端 | `controller_manager_msgs/srv/ListControllers` |
| `<joint_trajectory_public_action>` ↔ `<joint_trajectory_backend_action>` | Action 服务端 ↔ 客户端 | `control_msgs/action/FollowJointTrajectory` |
| `<cartesian_trajectory_public_action>` ↔ `<cartesian_trajectory_backend_action>` | Action 服务端 ↔ 客户端 | `openarmx_interfaces/action/FollowCartesianTrajectory` |

### 4.2 话题（旁路监听、重放、就绪监控与状态）

| 话题名 | 方向 | 消息类型 | 用途 |
| --- | --- | --- | --- |
| `<forward_controller>/{commands, joint_reference, mit_full_commands}` | 订阅（`BEST_EFFORT`）+ 发布（`RELIABLE`） | `Float64MultiArray` / `JointReference7` / `MitFullCommand7` | 通道 1 实时监听与首帧重放 |
| `<cartesian_controller>/{target_pose, target_twist, target_wrench}` | 订阅（`BEST_EFFORT`）+ 发布（`RELIABLE`） | `PoseStamped` / `TwistStamped` / `WrenchStamped` | 通道 2 实时监听与首帧重放 |
| `<ctc_backend>/cartesian_reference` | 订阅 + 发布*（开启 `enable_raw_ctc_topic_trigger` 时）* | `trajectory_msgs/msg/MultiDOFJointTrajectory` | 原始 CSP 笛卡尔轨迹监听与重放 |
| `<forward_controller>/state`、`<cartesian_controller>/diagnostics`、`<jtc/ctc_backend>/{state,controller_state}` | 订阅（`BEST_EFFORT`） | `Float64MultiArray` / `JointTrajectoryControllerState` | 就绪栅栏心跳监控 |
| `<cartesian_controller>/current_pose` | 发布（待机 50 Hz） | `geometry_msgs/msg/PoseStamped` | 待机 TF2 末端位姿代发 |
| `<arm>_controller_mux/status` | 发布（10 Hz + 状态变更，`TRANSIENT_LOCAL`） | `std_msgs/msg/String` | JSON 运行状态（见下） |

**状态 JSON 格式（`<arm>_controller_mux/status`）**：

```json
{
  "arm": "left",
  "control_mode": "mit",
  "active_controller": "left_forward_position_controller",
  "owner_channel": "idle",
  "busy": false,
  "action_busy": false,
  "switching": false,
  "switch_count": 0,
  "last_switch_ms": 0.00,
  "max_switch_ms": 0.00,
  "rejected_count": 0,
  "last_reject_reason": ""
}
```

`owner_channel` 取值为 `"idle"`、`"forward_rt"`、`"cartesian_rt"`、`"joint_trajectory"` 或 `"cartesian_trajectory"`。

---

## 五、编译与自动化测试

```bash
colcon build --packages-select openarmx_controller_mux \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarmx_controller_mux --output-on-failure
```

`test/test_mux_state_machine.cpp` 覆盖 CSP 四通道自动切换与严格不抢占、MIT 隔离轨迹控制器切换以及 Speed 模式拒绝轨迹通道等核心逻辑。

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
