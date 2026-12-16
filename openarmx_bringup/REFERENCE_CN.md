# openarmx_bringup —— 技术详解与接口参考

[English](REFERENCE.md) | 简体中文 | [快速上手 (README_CN)](README_CN.md)

**版本**：`V6.1`

---

## 一、架构与工作原理

### 1.1 分阶段安全激活与启动诊断

`openarmx.control_v2.launch.py`、`launch/assemblies/bimanual.launch.py` 以及 `launch/modules/{left,right}_arm.launch.py` 共享 `launch/_internal/modular_launch_common.py` 的统一编排引擎：

```text
1. 展开 xacro（openarmx_integrated_description / arm / gripper）并深度合并原子模块 YAML
2. 启动 robot_state_publisher + ros2_control_node（250 Hz，硬件初始为 UNCONFIGURED）
3. 执行 scripts/activate_hardware.py
   ├── 先对所有硬件组件统一执行 configure，再对任何电机执行 activate（杜绝双臂半使能）
   └── 按固定顺序激活各硬件并校验每次状态跃迁
4. 加载并激活核心控制器（joint_state_broadcaster、臂默认控制器、夹爪控制器）
   └── Spawner 正常退出作为就绪信号节点：openarmx_controllers_ready
5. 若为 execution:=unified：预加载其余待机控制器为 INACTIVE 状态
   └── Spawner 正常退出作为完成信号节点：openarmx_standby_controllers_preloaded
6. 启动非实时适配节点（mit_trajectory_adapter、cartesian_trajectory_node/action、
   controller_mux_node、legacy_gripper_relay、可选 torque_guard 协调器）及可选 RViz2
```

- **启动失败快速熔断（`StartupDiagnostics`）**：全程监控关键进程（`robot_state_publisher`、`ros2_control_node`、硬件激活脚本与控制器 Spawner），一旦任一关键阶段失败即打印结构化错误摘要并干净终止整条 launch，防止后续适配层或 MoveIt 挂到残缺控制栈上。
- **拒绝误接管已有控制栈**：启动前检测同命名空间是否存在冲突的 `controller_manager`。

### 1.2 四合一统一控制架构（`execution:=unified`）

在默认 `execution:=unified` 模式下，每条启用的机械臂会预加载全部所需的 `ros2_control` 控制器插件，并运行独立的 C++ `openarmx_controller_mux/controller_mux_node`（`<side>_controller_mux`）：

| 机械臂 `control_mode` | 通道 1：关节实时直控（Joint RT） | 通道 2：250 Hz 笛卡尔实时（Cartesian RT） | 通道 3：关节轨迹 Action | 通道 4：笛卡尔轨迹 Action |
| --- | --- | --- | --- | --- |
| **`mit`** | `<side>_forward_position_controller`（`OpenArmXForwardCommandController`） | `<side>_cartesian_controller`（`OpenArmXCartesianController`） | 独立 `<side>_mit_joint_trajectory_controller`（`OpenArmXForwardCommandController`）+ `mit_trajectory_adapter` | 独立 `<side>_mit_cartesian_trajectory_controller`（`OpenArmXForwardCommandController`）+ `mit_trajectory_adapter` + `cartesian_trajectory_node`（KDL CLIK） |
| **`csp`** | `<side>_forward_position_controller`（`OpenArmXForwardCommandController`） | `<side>_cartesian_controller`（`OpenArmXCartesianController`） | `<side>_jtc_backend`（`joint_trajectory_controller`）或 `<side>_torque_guard_jtc` | `<side>_cartesian_trajectory_controller`（`openarmx_cartesian_trajectory_controller`）+ `cartesian_trajectory_action_node`*（开启扭矩保护时禁用）* |
| **`speed`** | `<side>_forward_position_controller`（或 `forward_velocity_controller`） | `<side>_cartesian_controller`（`OpenArmXCartesianController`） | *不支持（显式拒绝）* | *不支持（显式拒绝）* |

核心运行特性：
- **稳态零代理延迟**：实时指令直接送达当前激活控制器；只有当原通道静默超过 `idle_release_s = 0.30 s` 且无轨迹 Action 运行时，`controller_mux_node` 才会发起 `STRICT` 原子切换并回放单发触发消息。
- **Plan A 无扰切换**：`OpenArmXForwardCommandController` 与 `OpenArmXCartesianController` 停用时仅将速度命令归零，保留 `position`、`effort`、`kp`、`kd`；新控制器激活时无缝继承 `prev_cmd_q` 与 `prev_cmd_tau`，在 `Hands Up` 重载姿态下切换跌落 `< 1 mm`。
- **MIT 与 CSP 统一双模式笛卡尔轨迹校验**：通过同一参数 `validation_mode: strict | best_effort`（可用启动参数 `cartesian_validation_mode` 覆写）统一控制 MIT（`cartesian_trajectory_node`）与 CSP（`openarmx_cartesian_trajectory_controller` + `~/validation_event`）。

### 1.3 五种 `execution` 模式支持矩阵（`openarmx.control_v2.launch.py`）

| `execution` | `mit` | `csp` | `speed` | 说明 |
| --- | :---: | :---: | :---: | --- |
| `unified` *（默认）* | 支持（四合一） | 支持（四合一） | 支持（双通道实时） | 预加载全部控制器 + `controller_mux_node` |
| `forward` | 支持 | 支持 | 支持 | 仅启动 `<side>_forward_position_controller`（或 `forward_velocity_controller`） |
| `trajectory` | 支持（`mit_trajectory_adapter` + FPC） | 支持（`joint_trajectory_controller`） | 拒绝 | 关节轨迹执行模式（兼容 MoveIt） |
| `cartesian` | 拒绝*（MIT 笛卡尔请用 `unified`）* | 支持（`openarmx_cartesian_trajectory_controller` + Action 节点） | 拒绝 | 独立 CSP 笛卡尔轨迹栈*（要求 `torque_guard_enable:=false`）* |
| `cartesian_rt` | 支持 | 支持 | 支持 | 独立 250 Hz `OpenArmXCartesianController`（`~/target_pose` / `~/target_twist` / `~/target_wrench`） |

### 1.4 夹爪独立模式与 Plan B 桥接方案

- **独立电机模式**：`gripper_control_mode` 默认始终为 `mit`（可显式指定 `csp`），**永不**受机械臂 `control_mode` 牵连（即便机械臂在 `speed` 或 `csp` 模式，J8 仍保持独立指定模式）。
- **Plan B 夹爪桥接（`gripper_control:=auto`）**：默认在 `ros2_control_node` 内部采用极轻量的 Topic `ForwardCommandController`（高频 VR/遥操作零 Action 抢占风暴），同时由 `legacy_gripper_relay.py` 对外提供 `GripperCommand` Action 桥接与 8 维旧指令拆分，兼顾 MoveIt、示教与 RViz 面板；也可显式传入 `gripper_control:=action` 直接使用 `GripperActionController`。
- **共享总线 / 独立总线**：`left/right_gripper_transport` 支持 `shared_can`（与机械臂共用 CAN 口，默认 `bus_divider:=5` 即 50 Hz 调度）或 `standalone_can`（通过 `left/right_gripper_can_interface` 绑定独立 CAN 口）。

---

## 二、包目录结构

```text
openarmx_bringup/
├── CMakeLists.txt
├── LICENSE
├── package.xml
├── README.md                                  # 快速上手（英文）
├── README_CN.md                               # 快速上手（中文）
├── REFERENCE.md                               # 技术详解（英文）
├── REFERENCE_CN.md                            # 本文档（中文）
├── config/controllers/
│   ├── modules/
│   │   ├── left_arm_controllers.yaml          # 左臂四合一控制器与 MIT 增益唯一配置源
│   │   ├── right_arm_controllers.yaml         # 右臂四合一控制器与 MIT 增益唯一配置源
│   │   ├── left_gripper_controllers.yaml      # 左夹爪 topic/action 控制器配置
│   │   └── right_gripper_controllers.yaml     # 右夹爪 topic/action 控制器配置
│   ├── openarmx_control_v2.yaml               # 供外部工具参考的合并兼容配置快照
│   └── torque_guard.yaml                      # 过载扭矩保护阈值与停机保持参数
├── launch/
│   ├── openarmx.control_v2.launch.py          # 主启动入口（四合一 unified 及单通道模式）
│   ├── openarmx.bimanual.launch.py            # 旧入口兼容封装（供 MoveIt demo 调用）
│   ├── openarmx.cartesian.launch.py           # 快捷入口（CSP + execution:=cartesian）
│   ├── openarmx.cartesian_vr.launch.py        # CSP 笛卡尔 + openarmx_cartesian_vr_adapter
│   ├── assemblies/
│   │   └── bimanual.launch.py                 # 可组合模块化双臂 / humanoid_stub 启动入口
│   ├── modules/
│   │   ├── left_arm.launch.py                 # 独立 7 轴左臂启动（无夹爪耦合）
│   │   ├── right_arm.launch.py                # 独立 7 轴右臂启动（无夹爪耦合）
│   │   ├── left_gripper.launch.py             # 独立 J8 左夹爪启动
│   │   └── right_gripper.launch.py            # 独立 J8 右夹爪启动
│   └── _internal/
│       ├── modular_launch_common.py           # 公共 YAML 合并、控制器装配与分阶段激活引擎
│       └── torque_guard_config.py             # 公共扭矩保护参数校验与 URDF 注入模块
├── rviz/bimanual.rviz
├── scripts/
│   ├── activate_hardware.py                   # 两阶段硬件 configure -> activate 工具
│   ├── activate_controllers.py                # 控制器激活辅助脚本
│   ├── cartesian_demo.py                      # CSP 笛卡尔单步测试脚本
│   ├── mit_trajectory_demo.py                 # MIT 轨迹 Action 测试脚本
│   └── random_fk_cartesian_probe.py           # 确定性随机 FK 笛卡尔轨迹探针
└── test/
    ├── test_unified_4in1_bringup.py
    ├── test_cartesian_rt_bringup.py
    ├── test_modular_bringup.py
    ├── test_guarded_startup.py
    ├── test_startup_diagnostics.py
    └── test_torque_guard_launch.py
```

---

## 三、全量启动参数详解（`openarmx.control_v2.launch.py`）

### 3.1 基础架构与硬件参数

| 参数名 | 默认值 | 可选值 / 范围 | 说明 |
| --- | --- | --- | --- |
| `use_fake_hardware` | `true` | `true` \| `false` | `GenericSystem` 仿真或实体 SocketCAN 硬件 |
| `fake_sensor_commands` | `false` | `true` \| `false` | 仿真下将命令接口镜像到传感器状态接口 |
| `arm_selection` | `both` | `both` \| `left` \| `right` | 启用的手臂 |
| `control_mode` | `mit` | `mit` \| `csp` \| `speed` | 机械臂默认电机控制模式 |
| `left_control_mode` | `''` | `''` \| `mit` \| `csp` \| `speed` | 左臂独立控制模式覆写 |
| `right_control_mode` | `''` | `''` \| `mit` \| `csp` \| `speed` | 右臂独立控制模式覆写 |
| `execution` | `unified` | `unified` \| `forward` \| `trajectory` \| `cartesian` \| `cartesian_rt` | 控制器拓扑模式 |
| `update_rate` | `250` | 正整数（Hz） | `controller_manager` 实时循环频率 |
| `left_can_interface` | `can1` | SocketCAN 网卡名 | 左臂 CAN 接口 |
| `right_can_interface` | `can0` | SocketCAN 网卡名 | 右臂 CAN 接口 |
| `can_fd` | `false` | `false` \| `true` | CAN 2.0（`false`）或 CAN-FD（`true`） |
| `namespace` | `''` | 字符串 | 多机部署 ROS 2 命名空间前缀 |
| `launch_rviz` | `true` | `true` \| `false` | 是否启动 RViz2 |
| `description_package` | `openarmx_integrated_description` | 包名 | URDF/xacro 描述包 |
| `description_file` | `openarmx.urdf.xacro` | 文件名 | 顶层 xacro 文件 |
| `arm_type` | `openarmx` | `openarmx` | 机械臂型号 |
| `lower_body_slot` | `none` | `none` \| `humanoid_stub` | 基座挂载方式（`world` 或 `pelvis_upper_mount`） |
| `config_file` | `''` | YAML 路径 | 可选用户自定义覆写 YAML（深度合并到模块配置） |

### 3.2 末端执行器与夹爪参数

| 参数名 | 默认值 | 可选值 | 说明 |
| --- | --- | --- | --- |
| `hand` | `true` | `true` \| `false` | 是否全局启用夹爪 |
| `left_ee_type` / `right_ee_type` | `''` | `''` \| `openarmx_hand` \| `none` | 单侧末端类型覆写 |
| `gripper_control` | `auto` | `auto` \| `topic` \| `action` | 夹爪控制器类型（`auto` → `topic` + `legacy_gripper_relay`） |
| `gripper_control_mode` | `mit` | `mit` \| `csp` | J8 独立电机模式 |
| `left_gripper_control_mode` / `right_gripper_control_mode` | `''` | `''` \| `mit` \| `csp` | 单侧 J8 电机模式覆写 |
| `gripper_csp_speed_limit` | `1.0` | `> 0`（rad/s） | J8 CSP 限速 |
| `left_gripper_transport` / `right_gripper_transport` | `shared_can` | `shared_can` \| `standalone_can` | 与臂共用 CAN 或独立 CAN |
| `left_gripper_can_interface` / `right_gripper_can_interface` | `''` | SocketCAN 网卡名 | `standalone_can` 时使用的独立 CAN 接口 |
| `gripper_bus_divider` | `5` | 正整数 | 共享总线分频系数（250 Hz / 5 = 50 Hz） |
| `left_gripper_bus_divider` / `right_gripper_bus_divider` | `''` | 正整数 | 单侧分频覆写 |

### 3.3 动力学、速度与笛卡尔参数

| 参数名 | 默认值 | 可选值 / 范围 | 说明 |
| --- | --- | --- | --- |
| `enable_forward_effort` | `true` | `true` \| `false` | 是否开启 MIT RNEA 重力/动力学前馈 |
| `feedforward_scale` | `''`（YAML `0.8`） | `''` 或 `[0.0, 2.0]` | 全局前馈缩放系数覆写 |
| `left_feedforward_scale` / `right_feedforward_scale` | `''` | `''` 或 `[0.0, 2.0]` | 单臂前馈缩放系数覆写 |
| `csp_speed_limit` | `1.0` | `> 0`（rad/s） | CSP 电机侧限速 |
| `speed_limit` | `0.5` | `> 0`（rad/s） | Speed 模式电机限速 |
| `speed_acceleration` | `10.0` | `> 0`（rad/s²） | Speed 模式电机加速度斜坡 |
| `speed_kout` | `''` | `''` 或 `[0, 100]` | Speed 外环位置误差增益覆写 |
| `max_velocity` | `''` | `''` 或 `(0, 1.5]` rad/s | 轨迹执行速度上限 |
| `max_acceleration` | `''` | `''` 或 `(0, 2.0]` rad/s² | 轨迹执行加速度上限 |
| `trajectory_retime_enable` | `false` | `true` \| `false` | MIT 轨迹适配器是否启用重定时 |
| `forward_controller_name` | `forward_position_controller` | `forward_position_controller` \| `forward_velocity_controller` | 实时转发控制器实例后缀 |
| `cartesian_solver` | `qp` | `dls` \| `qp` \| `fd` | 250 Hz 笛卡尔实时求解器 |
| `cartesian_response_mode` | `precision` | `precision` \| `fast` | 笛卡尔实时整形与增益预设 |
| `cartesian_nonconverged_policy` | `best_effort` | `best_effort` \| `hold_last` \| `strict` | 实时 IK 不收敛保护策略 |
| `cartesian_validation_mode` | `''`（YAML `strict`） | `''` \| `strict` \| `best_effort` | 统一 MIT 与 CSP 的笛卡尔轨迹校验模式 |

### 3.4 可选过载扭矩保护参数（`torque_guard_*`）

| 参数名 | 默认值 | 可选值 | 说明 |
| --- | --- | --- | --- |
| `torque_guard_enable` | `false` | `true` \| `false` | 开启扭矩保护（支持 `mit`/`csp`；仿真测试需 `OPENARMX_GUARD_TESTING=1` 且非零 `ROS_DOMAIN_ID`） |
| `torque_guard_config` | `''` | YAML 路径 | 覆写 `config/controllers/torque_guard.yaml` |
| `torque_guard_trip_ratio` | `0.90` | `(0, 1]` | 过载触发阈值比例 |
| `torque_guard_release_ratio` | `0.85` | `(0, trip_ratio)` | 过载解除阈值比例 |
| `torque_guard_trip_duration_s` | `0.10` | `> 0`（s） | 持续超限锁存时长 |
| `torque_guard_release_duration_s` | `1.0` | `> 0`（s） | 持续回落解除时长 |
| `torque_guard_scope` | `per_arm` | `per_arm` \| `both_arms` | 单臂隔离或双臂联动停机 |

### 3.5 启动默认 MIT 增益（`config/controllers/modules/{left,right}_arm_controllers.yaml`）

| 关节 | 电机型号 | 默认 `kp` | 默认 `kd` | `max_effort` (Nm) | `feedforward_effort_limit` (Nm) |
| --- | --- | ---: | ---: | ---: | ---: |
| J1, J2 | OB04 | `150.0` | `15.0` | `120.0` | `20.0` |
| J3 | OB03 | `150.0` | `20.0` | `60.0` | `7.0` |
| J4 | OB03 | `150.0` | `15.0` | `60.0` | `7.0` |
| J5, J6, J7 | OB00 | `50.0` | `2.5` | `14.0` | `2.0` |
| J8（夹爪） | OB00 | `50.0` | `2.5` | — | — |

---

## 四、`execution:=unified` 暴露的 ROS 2 接口总表

下表 `<side>` 为 `left` 或 `right`（配置了非空 `namespace` 时加前缀 `/<namespace>`）。

### 4.1 控制指令话题

| 话题名 | 消息类型 | 对应通道 / 用途 |
| --- | --- | --- |
| `/<side>_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | 关节实时指令（7 轴；开启兼容时支持 8 轴含夹爪） |
| `/<side>_forward_position_controller/joint_reference` | `openarmx_interfaces/msg/JointReference7` | 带时间戳的位置/速度/加速度参考 |
| `/<side>_forward_position_controller/mit_full_commands` | `openarmx_interfaces/msg/MitFullCommand7` | 完整 5 参数 MIT 指令（`q, dq, effort, kp, kd`） |
| `/<side>_cartesian_controller/target_pose` | `geometry_msgs/msg/PoseStamped` | 250 Hz 笛卡尔实时位姿目标 |
| `/<side>_cartesian_controller/target_twist` | `geometry_msgs/msg/TwistStamped` | 250 Hz 笛卡尔实时速度目标 |
| `/<side>_cartesian_controller/target_wrench` | `geometry_msgs/msg/WrenchStamped` | 笛卡尔实时导纳 / 外力输入 |
| `/<side>_gripper_controller/commands` | `std_msgs/msg/Float64MultiArray` | 连续夹爪开合指令（`[0.0..0.044]` m） |

### 4.2 轨迹与夹爪 Action

| Action 名 | 类型 | 用途 |
| --- | --- | --- |
| `/<side>_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | 关节轨迹执行（MoveIt 及二次开发客户端） |
| `/<side>_joint_trajectory_controller/follow_cartesian_trajectory` | `openarmx_interfaces/action/FollowCartesianTrajectory` | 多路点笛卡尔轨迹（支持 `strict` / `best_effort`） |
| `/<side>_gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | Action 方式控制夹爪开合 |

### 4.3 状态反馈、诊断与控制器管理

| 话题 / 服务名 | 类型 | 用途 |
| --- | --- | --- |
| `/joint_states` | `sensor_msgs/msg/JointState` | 250 Hz 关节位置、速度与力矩反馈 |
| `/<side>_cartesian_controller/current_pose` | `geometry_msgs/msg/PoseStamped` | 50 Hz 末端实时位姿（笛卡尔控制器待机时由 mux 基于 TF2 无缝接续） |
| `/<side>_cartesian_controller/diagnostics` | `std_msgs/msg/Float64MultiArray` | 35 维实时诊断（含 `d[20]` 控制模式与 `d[21..34]` 实时 `kp/kd`） |
| `/<side>_forward_position_controller/state` | `std_msgs/msg/Float64MultiArray` | 96 维 FPC 实时诊断 |
| `/<side>_controller_mux/status` | `std_msgs/msg/String` | 10 Hz `TRANSIENT_LOCAL` JSON 格式四合一调度状态 |
| `/controller_manager/list_controllers` 与 `switch_controller` | `controller_manager_msgs/srv/*` | 标准 `ros2_control` 控制器查询与切换 |

---

## 五、内置工具脚本与命令行示例

### 5.1 内置测试与演示脚本

```bash
# 向 MIT 轨迹适配器发送小幅 FollowJointTrajectory 演示目标
ros2 run openarmx_bringup mit_trajectory_demo.py --arm right

# 发布单步笛卡尔位姿目标（配合 CSP 笛卡尔启动使用）
ros2 run openarmx_bringup cartesian_demo.py --arm right

# 运行确定性随机 FK 笛卡尔 Action 探针
ros2 run openarmx_bringup random_fk_cartesian_probe --arm right --count 5
```

### 5.2 运行中常用 ROS 2 CLI 调试命令

```bash
# 查看所有激活与待机控制器
ros2 control list_controllers

# 查看右臂四合一 mux 当前通道状态
ros2 topic echo /right_controller_mux/status --once

# 在线切换笛卡尔实时响应预设（precision <-> fast）
ros2 param set /right_cartesian_controller response_mode fast

# 发送单次 7 轴关节位置指令（单位 rad）
ros2 topic pub --once /right_forward_position_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 1.4, 0.0, 0.0, 0.0]}"
```

---

## 六、自动化测试

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --packages-select openarmx_bringup
colcon test-result --verbose --test-result-base build/openarmx_bringup

# 端到端四合一统一启动契约测试（仿真覆盖 MIT / CSP / Speed）
python3 -m pytest src/openarmx_ros2/openarmx_bringup/test/test_unified_4in1_bringup.py -v
```

---

## 许可证

采用 [CC BY-NC-SA 4.0](LICENSE) 许可协议。Copyright (c) 2026 成都长数机器人有限公司 (Chengdu Changshu Robotics Co., Ltd.)。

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
