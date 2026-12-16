# openarmx_bimanual_moveit_config —— 技术详解与接口参考

[English](REFERENCE.md) | 简体中文 | [快速上手 (README_CN)](README_CN.md)

**版本**：`V6.1`

---

## 一、架构与工作原理

### 1.1 启动编排与就绪门控机制

`demo.launch.py`（真机默认）和 `demo_sim.launch.py`（仿真默认）**不会**单独拉起一套孤立的 `ros2_control`，而是统一复用 `openarmx_bringup` 的底层控制栈，并通过进程退出事件做严格就绪门控：

```text
demo.launch.py / demo_sim.launch.py
 ├── 1. 严格参数校验（robot_controller、速度/加速度、update_rate、起始容差）
 ├── 2. 引入 openarmx_bringup/launch/openarmx.bimanual.launch.py
 │      ├── 硬件层（真机 ArmHardware + GripperHardware on can0/can1，或仿真 GenericSystem）
 │      ├── 250 Hz controller_manager
 │      └── 控制器加载完成标记节点：openarmx_controllers_ready
 └── 3. OnProcessExit(openarmx_controllers_ready)
        ├── returncode != 0  ──▶ 取消 MoveIt 启动并触发 Shutdown（防止硬件失败后强起规划器）
        └── returncode == 0  ──▶ 引入 launch/move_group_v2.launch.py
                                 ├── 订阅实时 /robot_description（TRANSIENT_LOCAL，10 s 超时）
                                 ├── 注入运行时速度/加速度限幅与 MoveIt 2.5.10 LD_PRELOAD 保护
                                 ├── 启动 moveit_ros_move_group/move_group
                                 └── 若 launch_rviz:=true 则启动 rviz2（-d config/moveit.rviz）
```

### 1.2 实时模型同步与核心配置原理（`move_group_v2.launch.py`）

无论独立运行还是由 `demo*.launch.py` 拉起，`move_group_v2.launch.py` 都会按以下 6 步初始化：

1. **实时同步底层 URDF**：启动临时节点 `move_group_v2_model_loader`，以 `TRANSIENT_LOCAL` QoS 订阅 `<namespace>/robot_description`（超时 10 s）。MoveGroup 始终使用与当前 `ros2_control` **完全一致**的 URDF，避免 xacro 参数漂移。
2. **禁止 MoveIt 接管控制器生命周期（`moveit_manage_controllers = False`）**：控制器的加载、激活与切换完全由 `openarmx_bringup`（以及四合一模式下的 `openarmx_controller_mux`）负责，MoveIt 只负责发 Action 目标。
3. **运行时关节限幅覆盖**：遍历 `robot_description_planning.joint_limits` 中所有非夹爪关节，按启动参数动态写死安全上限：
   - `has_velocity_limits = True`，`max_velocity = min(max_velocity参数, URDF关节速度上限)`
   - `has_acceleration_limits = True`，`max_acceleration = max_acceleration参数`
4. **夹爪亚毫米行程保留**：设置 `ompl.min_angle_change = 1e-5`。因为 TOTG 默认 `0.001` 阈值在平移夹爪关节上相当于 `1 mm`，调小后可确保夹爪在 `0.000 m` / `0.044 m` 端点附近的小行程不被过滤掉。
5. **ROS 2 Humble MoveIt `2.5.10` 退出崩溃规避**：`controller_plugin_environment()` 在 Linux 检测到系统安装版本为 `moveit_simple_controller_manager 2.5.10` 时，自动给 `move_group` 注入 `LD_PRELOAD=<prefix>/lib/libmoveit_simple_controller_manager.so`，避免退出阶段动态库先于回调组析构卸载引发崩溃（不修改系统库）。
6. **关键进程退出联动**：`move_group` 异常退出时，通过 `OnProcessExit` 主动触发整条 launch 干净 `Shutdown`。

### 1.3 与 CSP、MIT 及四合一 `execution:=unified` 控制栈的对接关系

`config/moveit_controllers.yaml` 始终将 MoveIt 轨迹执行路由到以下 4 个标准 Action：
- `/left_joint_trajectory_controller/follow_joint_trajectory`
- `/right_joint_trajectory_controller/follow_joint_trajectory`
- `/left_gripper_controller/gripper_cmd`
- `/right_gripper_controller/gripper_cmd`

底层实际承接后端随启动方式自动切换，对 MoveIt 完全透明：

| 控制栈启动模式 | 机械臂轨迹执行后端 | 说明 |
| --- | --- | --- |
| `demo.launch.py control_mode:=csp` | 官方 `joint_trajectory_controller`（`position` 接口） | 默认 `csp_speed_limit` 跟随 `max_velocity`（`1.0 rad/s`） |
| `demo.launch.py control_mode:=mit` | `mit_trajectory_adapter` → `openarmx_forward_controller`（`MIT` + RNEA 重力前馈） | 可通过 `trajectory_retime_enable:=true` 开启重定时 |
| `openarmx.control_v2.launch.py execution:=unified` + `move_group_v2.launch.py` | `openarmx_controller_mux` 监听同名 Action，按 Plan A 无扰切换机制自动切至该臂的轨迹后端（MIT 下为独立 `mit_joint_trajectory_controller`，CSP 下为 `jtc_backend`），执行完毕释放通道 | 无需重启即可在同一控制栈内混用 MoveIt、关节直控、笛卡尔实时与笛卡尔轨迹 |

### 1.4 规划管线与运动学

- **规划管线**：OMPL（默认）、CHOMP、Pilz 工业规划器（支持 `PTP`、`LIN`、`CIRC`）。
- **逆运动学插件（`config/kinematics.yaml`）**：左右臂均使用 `kdl_kinematics_plugin/KDLKinematicsPlugin`（搜索分辨率 `0.005`，求解超时 `0.05 s`）。
- **执行起点容差（`allowed_start_tolerance`）**：映射到 `trajectory_execution.allowed_start_tolerance`（默认 `0.02 rad ≈ 1.15°`，范围 `(0, 5°]`；严格禁止填 `0`，因为 `0` 在 MoveIt 中会直接关闭起点一致性校验）。

---

## 二、包目录结构

```text
openarmx_bimanual_moveit_config/
├── CMakeLists.txt
├── package.xml
├── README.md                              # 快速上手（英文）
├── README_CN.md                           # 快速上手（中文）
├── REFERENCE.md                           # 技术详解（英文）
├── REFERENCE_CN.md                        # 本文档（中文）
├── config/
│   ├── openarmx_bimanual.srdf             # 规划组、末端、预定义姿态与自碰撞矩阵
│   ├── openarmx_bimanual.urdf.xacro       # Setup Assistant 包装 URDF
│   ├── kinematics.yaml                    # KDL 逆解配置
│   ├── joint_limits.yaml                  # 基准关节速度/加速度限幅与缩放系数
│   ├── moveit_controllers.yaml            # MoveItSimpleControllerManager 控制器映射
│   ├── pilz_cartesian_limits.yaml         # Pilz 笛卡尔限速/限加速度配置
│   ├── initial_positions.yaml             # 初始零位配置
│   ├── sensors_3d.yaml                    # 可选 3D 传感器配置（默认空）
│   ├── ros2_controllers.yaml              # Setup Assistant 旧模板（demo*.launch.py 不使用）
│   └── moveit.rviz                        # MoveIt RViz 界面布局
├── launch/
│   ├── demo.launch.py                     # 真机一键启动入口
│   ├── demo_sim.launch.py                 # 仿真一键启动入口
│   ├── move_group_v2.launch.py            # 独立 MoveGroup + RViz 挂载入口
│   ├── move_group.launch.py               # Setup Assistant 原生入口（遗留兼容）
│   ├── moveit_rviz.launch.py              # Setup Assistant RViz 入口（遗留兼容）
│   ├── spawn_controllers.launch.py        # Setup Assistant 控制器加载入口（遗留兼容）
│   ├── static_virtual_joint_tfs.launch.py # Setup Assistant TF 入口（遗留兼容）
│   └── setup_assistant.launch.py          # 重新打开 Setup Assistant 编辑配置
├── test/
│   ├── test_launch_limits.py              # 启动参数合法性边界单元测试
│   ├── test_controller_plugin_environment.py # MoveIt 2.5.10 LD_PRELOAD 保护单元测试
│   └── startup_failure_probe.py           # 控制器启动失败自动取消 MoveIt 探针测试
├── run_bimanual_moveit_sim.sh             # 仿真一键脚本
└── run_bimanual_moveit_with_can2.0.sh     # CAN 2.0 快捷脚本
```

---

## 三、全量启动参数详解

### 3.1 `demo.launch.py` 与 `demo_sim.launch.py`（全部 26 项参数）

| 参数名 | 默认值（`demo` / `demo_sim`） | 合法范围 / 可选值 | 作用说明 |
| --- | --- | --- | --- |
| `use_fake_hardware` | `false` / `true` | `true` \| `false` | `true` 为 `GenericSystem` 仿真，`false` 为真机 CAN 硬件 |
| `control_mode` | `csp` | `csp` \| `mit` | 机械臂控制模式 |
| `robot_controller` | `joint_trajectory_controller` | 仅限 `joint_trajectory_controller` | 启动脚本强制校验，传其他值直接报错 |
| `update_rate` | `250` | 正整数（Hz） | `ros2_control` 控制周期频率 |
| `description_package` | `openarmx_integrated_description` | 包名 | URDF/xacro 描述包 |
| `description_file` | `openarmx.urdf.xacro` | 文件名 | 顶层 xacro 文件 |
| `arm_type` | `openarmx` | `openarmx` | 机械臂型号 |
| `right_can_interface` | `can0` | Linux CAN 网卡名 | 右臂 SocketCAN 接口 |
| `left_can_interface` | `can1` | Linux CAN 网卡名 | 左臂 SocketCAN 接口 |
| `can_fd` | `false` | `false` \| `true` | `false` 为 CAN 2.0，`true` 为 CAN-FD |
| `controllers_file` | `openarmx_bimanual_controllers.yaml` | YAML 文件名 | 透传给 `openarmx_bringup` 的控制器配置 |
| `runtime_config_package` | `openarmx_bringup` | 包名 | 存放 `controllers_file` 的包 |
| `allowed_start_tolerance` | `0.02` | `(0, 0.08727]` rad（`<= 5°`） | MoveIt 轨迹起点实测偏差容差 |
| `max_velocity` | `1.0` | `(0, 1.5]` rad/s | 机械臂规划与执行速度上限 |
| `max_acceleration` | `1.0` | `(0, 2.0]` rad/s² | 机械臂规划加速度上限 |
| `csp_speed_limit` | `''`（继承 `max_velocity`） | `''` 或 `(0, 15.0]` rad/s | CSP 模式电机速度上限覆写 |
| `trajectory_retime_enable` | `true` | `true` \| `false` | MIT 轨迹适配器是否开启重定时 |
| `enable_forward_effort` | `true` | `true` \| `false` | MIT 模式是否开启力矩前馈 |
| `feedforward_scale` | `''`（YAML 默认 `0.8`） | `''` 或 `[0.0, 2.0]` | RNEA 重力前馈缩放系数覆写 |
| `arm_prefix` | `''` | 字符串（命名空间） | 多机器人部署命名空间前缀 |
| `launch_rviz` | `true` | `true` \| `false` | 是否同时启动 RViz |
| `torque_guard_enable` | `false` | `true` \| `false` | 是否启用过载扭矩保护 |
| `torque_guard_config` | `''` | 文件路径 | 自定义 `torque_guard.yaml` 路径 |
| `torque_guard_trip_ratio` | `0.90` | `(0, 1]` | 过载触发阈值比例 |
| `torque_guard_release_ratio` | `0.85` | `(0, trip_ratio)` | 过载解除阈值比例 |
| `torque_guard_trip_duration_s` | `0.10` | `> 0`（s） | 持续超限触发时长 |
| `torque_guard_release_duration_s` | `1.0` | `> 0`（s） | 持续回落解除时长 |
| `torque_guard_scope` | `per_arm` | `per_arm` \| `both_arms` | 扭矩保护停机联动范围 |

### 3.2 `move_group_v2.launch.py`（全部 5 项参数）

| 参数名 | 默认值 | 合法范围 | 作用说明 |
| --- | --- | --- | --- |
| `namespace` | `''` | 字符串 | 与已运行控制栈一致的 ROS 2 命名空间 |
| `launch_rviz` | `true` | `true` \| `false` | 是否启动 MoveIt RViz |
| `max_velocity` | `1.0` | `(0, 1.5]` rad/s | 机械臂规划速度上限 |
| `max_acceleration` | `1.0` | `(0, 2.0]` rad/s² | 机械臂规划加速度上限 |
| `allowed_start_tolerance` | `0.02` | `(0, 0.08727]` rad（`<= 5°`） | 执行起点偏差容差 |

---

## 四、配置文件明细

### 4.1 SRDF 规划组与末端定义（`config/openarmx_bimanual.srdf`）

| 规划组名 | 包含关节 | 末端 / 备注 |
| --- | --- | --- |
| `left_arm` | `openarmx_left_joint1` .. `openarmx_left_joint7` | 左臂 7 自由度运动链 |
| `right_arm` | `openarmx_right_joint1` .. `openarmx_right_joint7` | 右臂 7 自由度运动链 |
| `left_gripper` | `openarmx_left_finger_joint1` | 末端 `left_ee`（父连杆 `openarmx_left_hand`）；`openarmx_left_finger_joint2` 为被动从动关节 |
| `right_gripper` | `openarmx_right_finger_joint1` | 末端 `right_ee`（父连杆 `openarmx_right_hand`）；`openarmx_right_finger_joint2` 为被动从动关节 |

### 4.2 全部 SRDF 预定义姿态（`config/openarmx_bimanual.srdf`）

| 规划组 | 姿态名 | 关节目标值（臂：rad，夹爪：m） | 说明 |
| --- | --- | --- | --- |
| `left_arm` / `right_arm` | `home` | `[0, 0, 0, 0, 0, 0, 0]` | 零位自然下垂 |
| `left_arm` / `right_arm` | `hands_up` | `[0, 0, 0, 1.8, 0, 0, 0]` | 举手姿态（J4 = 1.8 rad） |
| `left_gripper` / `right_gripper` | `closed` | `0.0` m | 夹爪全闭 |
| `left_gripper` | `half closed` | `0.022` m | 左夹爪半开*（注意名称中为空格）* |
| `right_gripper` | `half_closed` | `0.022` m | 右夹爪半开*（注意名称中为下划线）* |
| `left_gripper` / `right_gripper` | `open` | `0.044` m | 夹爪全开 |
| `left_arm` / `right_arm` | `hands_up_low` | 左：`[0, 0, 0, 1.6581, 0, 0, 0]` / 右：`[0, 0, 0, 1.6581, 0, 0, 0]` | 低位举手（J4 = +95°） |
| `left_arm` / `right_arm` | `forward_raise` | 左：`[-1.6581, 0, 0, 0, 0, 0, 0]` / 右：`[1.6581, 0, 0, 0, 0, 0, 0]` | 前平举（J1 = ∓95°） |
| `left_arm` / `right_arm` | `forward_overhead_raise` | 左：`[-2.1817, 0, 0, 0, 0, 0, 0]` / 右：`[2.1817, 0, 0, 0, 0, 0, 0]` | 前上举（J1 = ∓125°） |
| `left_arm` / `right_arm` | `lateral_raise` | 左：`[-1.6581, -1.5708, 0, 0, 0, 0, 0]` / 右：`[1.6581, 1.5708, 0, 0, 0, 0, 0]` | 侧平举（J1 = ∓95°, J2 = ∓90°） |
| `left_arm` / `right_arm` | `diagonal_raise` | 左：`[-2.5307, -0.5411, 0, 0, 0, 0, 0]` / 右：`[2.5307, 0.5411, 0, 0, 0, 0, 0]` | 斜平举（J1 = ∓145°, J2 = ∓31°） |
| `left_arm` / `right_arm` | `forward_curl` | 左：`[-1.0472, 0, 0, 1.1345, 0, 0, 0]` / 右：`[1.0472, 0, 0, 1.1345, 0, 0, 0]` | 前弯举（J1 = ∓60°, J4 = +65°） |
| `left_arm` / `right_arm` | `diagonal_curl` | 左：`[-0.7854, -0.4363, -0.4363, 1.2217, -0.1745, 0, 0]` / 右：`[0.7854, 0.4363, 0.4363, 1.2217, 0.1745, 0, 0]` | 斜弯举（左右镜像对称） |
| `left_arm` / `right_arm` | `lateral_curl` | 左：`[0, -0.8727, -1.3963, 1.2217, 0, 0, 0]` / 右：`[0, 0.8727, 1.3963, 1.2217, 0, 0, 0]` | 侧弯举（左右镜像对称） |

### 4.3 Pilz 笛卡尔限幅与默认缩放系数

- **`config/pilz_cartesian_limits.yaml`**：`max_trans_vel = 1.0 m/s`、`max_trans_acc = 2.25 m/s²`、`max_trans_dec = -5.0 m/s²`、`max_rot_vel = 1.57 rad/s`。
- **`config/joint_limits.yaml`**：`default_velocity_scaling_factor = 0.1`、`default_acceleration_scaling_factor = 0.1`（单次规划请求可在 `(0, 1.0]` 内动态上调；同时受运行时 `max_velocity`/`max_acceleration` 封顶）。

---

## 五、ROS 2 接口清单

### 5.1 MoveGroup 对外提供的 Action 与 Service

| 类型 | 接口名 | 消息/服务类型 | 说明 |
| --- | --- | --- | --- |
| Action | `/move_action` | `moveit_msgs/action/MoveGroup` | 规划并执行运动目标（命名姿态 / 关节目标 / 末端位姿 / 约束） |
| Action | `/execute_trajectory` | `moveit_msgs/action/ExecuteTrajectory` | 执行已规划好的 `RobotTrajectory` |
| Service | `/plan_kinematic_path` | `moveit_msgs/srv/GetMotionPlan` | 仅做路径规划，不执行 |
| Service | `/compute_cartesian_path` | `moveit_msgs/srv/GetCartesianPath` | 笛卡尔直线路点规划 |
| Service | `/compute_ik` | `moveit_msgs/srv/GetPositionIK` | 逆运动学求解 |
| Service | `/compute_fk` | `moveit_msgs/srv/GetPositionFK` | 正运动学求解 |
| Service | `/apply_planning_scene` | `moveit_msgs/srv/ApplyPlanningScene` | 同步增删碰撞体与规划场景 |
| Service | `/get_planning_scene` | `moveit_msgs/srv/GetPlanningScene` | 查询当前规划场景 |
| Service | `/check_state_validity` | `moveit_msgs/srv/GetStateValidity` | 校验关节限位与碰撞合法性 |

### 5.2 MoveIt 下游调用的控制器 Action

| Action 名 | 类型 | 对应关节 |
| --- | --- | --- |
| `/left_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | `openarmx_left_joint1..7` |
| `/right_joint_trajectory_controller/follow_joint_trajectory` | `control_msgs/action/FollowJointTrajectory` | `openarmx_right_joint1..7` |
| `/left_gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | `openarmx_left_finger_joint1` |
| `/right_gripper_controller/gripper_cmd` | `control_msgs/action/GripperCommand` | `openarmx_right_finger_joint1` |

### 5.3 核心话题

| 话题名 | 方向（相对 `move_group`） | 类型 | 说明 |
| --- | --- | --- | --- |
| `/robot_description` | 订阅（`TRANSIENT_LOCAL`） | `std_msgs/msg/String` | 控制栈发布的实时 URDF |
| `/joint_states` | 订阅 | `sensor_msgs/msg/JointState` | 实时关节位置与速度反馈 |
| `/planning_scene` | 订阅 | `moveit_msgs/msg/PlanningScene` | 规划场景增量更新 |
| `/monitored_planning_scene` | 发布 | `moveit_msgs/msg/PlanningScene` | 对外同步的权威规划场景 |
| `/display_planned_path` | 发布 | `moveit_msgs/msg/DisplayTrajectory` | RViz 规划轨迹可视化 |

---

## 六、API 调用示例

### 6.1 C++（`MoveGroupInterface`：命名姿态、关节目标与回零）

```cpp
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("openarmx_moveit_example");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  moveit::planning_interface::MoveGroupInterface left_arm(node, "left_arm");
  left_arm.setMaxVelocityScalingFactor(0.3);
  left_arm.setMaxAccelerationScalingFactor(0.3);

  // 1) 移动到 SRDF 预定义姿态 "hands_up"
  left_arm.setNamedTarget("hands_up");
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  if (left_arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
    left_arm.execute(plan);
  }

  // 2) 移动到指定 7 轴关节角（单位 rad）
  left_arm.setJointValueTarget({0.0, -0.2, 0.0, 1.2, 0.0, 0.0, 0.0});
  left_arm.move();

  // 3) 回到零位 "home"
  left_arm.setNamedTarget("home");
  left_arm.move();

  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return 0;
}
```

### 6.2 Python（`rclpy` 调用夹爪 `GripperCommand` Action）

```python
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from control_msgs.action import GripperCommand

def main():
    rclpy.init()
    node = Node('openarmx_gripper_demo')
    client = ActionClient(node, GripperCommand, '/right_gripper_controller/gripper_cmd')
    client.wait_for_server(timeout_sec=5.0)

    goal = GripperCommand.Goal()
    goal.command.position = 0.044  # 全开（米）；0.0 为全闭
    goal.command.max_effort = 0.0
    future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, future)
    handle = future.result()
    if handle and handle.accepted:
        res_future = handle.get_result_async()
        rclpy.spin_until_future_complete(node, res_future)
    node.destroy_node()
    rclpy.shutdown()
```

### 6.3 ROS 2 命令行调试与调用

```bash
# 查看当前所有活跃的 MoveIt 与控制器 Action
ros2 action list

# 控制左夹爪打开至 44 mm
ros2 action send_goal /left_gripper_controller/gripper_cmd \
  control_msgs/action/GripperCommand "{command: {position: 0.044, max_effort: 0.0}}"

# 查询 move_group 当前生效的起点容差参数
ros2 param get /move_group trajectory_execution.allowed_start_tolerance
```

---

## 七、自动化测试

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --packages-select openarmx_bimanual_moveit_config
colcon test-result --verbose --test-result-base build/openarmx_bimanual_moveit_config
```

包含的测试项：
- `test/test_launch_limits.py`：校验 `max_velocity`、`max_acceleration`、`csp_speed_limit`、`update_rate`、`allowed_start_tolerance` 边界及 `robot_controller` 强制检查。
- `test/test_controller_plugin_environment.py`：校验 Humble MoveIt `2.5.10` `LD_PRELOAD` 退出保护逻辑。
- `test/startup_failure_probe.py`：校验控制器加载失败时自动取消 MoveIt 启动。

---

## 许可证

采用 [CC BY-NC-SA 4.0](../LICENSE) 许可协议。Copyright (c) 2026 成都长数机器人有限公司 (Chengdu Changshu Robotics Co., Ltd.)。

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
