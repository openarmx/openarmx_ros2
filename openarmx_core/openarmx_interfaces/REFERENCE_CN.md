# openarmx_interfaces 技术详解

[English Reference](REFERENCE.md) | 简体中文 | [功能概览](README_CN.md)

**版本**：`V6.1`

---

## 一、包信息与目录结构

- **功能包名**：`openarmx_interfaces`（`V6.1`，`CC-BY-NC-SA-4.0`）
- **构建依赖**：`ament_cmake`、`rosidl_default_generators`、`builtin_interfaces`、`geometry_msgs`、`trajectory_msgs`
- **接口分组**：`rosidl_interface_packages`

```text
openarmx_interfaces/
├── CMakeLists.txt
├── package.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── action/
│   └── FollowCartesianTrajectory.action
├── msg/
│   ├── JointReference7.msg
│   ├── JointTrajectoryPoint7.msg
│   ├── MitFullCommand7.msg
│   ├── MitJointCommand7.msg
│   ├── MitJointReference7.msg
│   └── TorqueGuardStatus.msg
└── srv/
    ├── MotorFilterParameter.srv
    ├── MotorParameterDirectory.srv
    ├── RecoverMotor.srv
    ├── TorqueGuardControl.srv
    └── Watchdog.srv
```

---

## 二、消息定义（`msg/`）

全部 7 轴手臂消息采用国际单位制（`rad`、`rad/s`、`rad/s²`、`Nm`）与固定 7 元素数组（J8 夹爪使用独立的米制位置话题/Action）。实时消费端按 DDS 发布者 GID 独立追踪 `sequence`，并同时校验到达时延与源时间戳新鲜度。

### 2.1 `JointReference7.msg`
`openarmx_forward_controller`（`~/joint_reference`）消费的模式无关 7 轴原子参考消息。

```text
string[7] joint_names
builtin_interfaces/Time source_stamp
uint64 sequence
bool active
float64 validity_timeout_s
float64[7] position
float64[7] velocity
float64[7] acceleration
```

### 2.2 `MitFullCommand7.msg`
`openarmx_forward_controller`（`~/mit_full_commands`）消费的 MIT 专家直控消息，旁路内部 Pinocchio RNEA 与内部前馈限幅器（`effort` 为直接前馈力矩 Nm，仍受硬件 `max_effort` 硬钳位）。

```text
string[7] joint_names
builtin_interfaces/Time source_stamp
uint64 sequence
bool active
float64 validity_timeout_s
float64[7] position
float64[7] velocity
float64[7] kp
float64[7] kd
float64[7] effort
```

### 2.3 `TorqueGuardStatus.msg`
由 `TorqueGuardRuntime` 以 20 Hz（`Reliable` + `TransientLocal`）发布于 `openarmx_{side}_hardware_params/torque_guard_status`。全部单调时间字段基于本机 `steady_clock`。

```text
uint8 DISABLED=0
uint8 NORMAL=1
uint8 PENDING=2
uint8 STOPPING=3
uint8 HOLD=4
uint8 RECOVERY=5
uint8 READY=6
uint8 LOCKED=7
builtin_interfaces/Time stamp
string instance_id
string arm
string control_mode
bool enabled
uint8 state
uint8 reason
uint64 event_id
int32 trigger_joint
float64 trigger_torque_nm
float64 trigger_steady_s
float64 recovery_elapsed_s
bool physically_ready
bool cleanup_confirmed
bool feedback_valid
bool stopped
float64 sample_steady_s
float64 trip_ratio
float64 release_ratio
float64 trip_duration_s
float64 release_duration_s
float64[7] torque_nm
float64[7] limit_nm
float64[7] feedback_age_s
```

### 2.4 辅助与兼容 7 轴消息

- **`JointTrajectoryPoint7.msg`**：`uint64 sequence`、`bool active`、`float64[7] position`、`float64[7] velocity`、`float64[7] acceleration`。
- **`MitJointCommand7.msg`**：`uint64 sequence`、`bool active`、`float64[7] position`、`float64[7] velocity`、`float64[7] effort`、`float64[7] acceleration`、`builtin_interfaces/Time source_stamp`、`float64 validity_timeout_s`、`uint8 solver_status`、`float64 pose_error_norm`、`string solver_id`。
- **`MitJointReference7.msg`**：`uint64 sequence`、`bool active`、`float64[7] position`、`float64[7] velocity`、`float64[7] acceleration`、`float64[7] effort`、`builtin_interfaces/Time source_stamp`、`float64 validity_timeout_s`、`float64 interpolation_duration_s`、`uint8 solver_status`、`float64 position_error_m`、`float64 orientation_error_rad`、`string solver_id`。

---

## 三、服务定义（`srv/`）

### 3.1 `TorqueGuardControl.srv`
协调器与硬件层握手服务（`openarmx_{side}_hardware_params/torque_guard_control`）。`accepted=true` 仅表示请求已入队，最终执行结果须通过 `TorqueGuardStatus` 确认。

```text
uint8 HEARTBEAT=0
uint8 CLEANUP_CONFIRMED=1
uint8 RELEASE=2
uint8 LINKED_STOP=3
uint8 operation
string instance_id
uint64 event_id
---
bool accepted
string message
```

### 3.2 `RecoverMotor.srv`
单电机故障清除与再使能（`CLEAR_AND_ENABLE=0`）或全局控制重新布防（`REARM_CONTROL=1`），要求 `operator_confirmed=true`。`CLEAR_AND_ENABLE` 绝不会对整臂执行全使能。

```text
uint8 CLEAR_AND_ENABLE=0
uint8 REARM_CONTROL=1
uint8 operation
uint8 joint_index
bool operator_confirmed
---
bool success
bool verified
uint8 pattern
uint32 fault
string message
```

### 3.3 `Watchdog.srv`
读取或写入单臂电机的 ORIBOT CAN 看门狗 `CAN_TIMEOUT`（`20000 ticks ≈ 1 s`，`0` 表示关闭）。

```text
bool write
bool enabled
uint32 timeout_ticks
---
bool success
bool read_complete
string message
bool enabled
uint32 timeout_ticks
float64 timeout_ms
uint32[] motor_ids
uint32[] timeout_ticks_per_motor
```

### 3.4 `MotorParameterDirectory.srv`
查询 J1–J7（`OB04` / `OB03` / `OB00`）经审核的参数目录及各型号读写范围。

```text
uint8 joint_index
---
bool success
string motor_type
string[] names
uint16[] parameter_indices
string[] value_types
string[] units
float32[] minimum
float32[] maximum
bool[] readable
bool[] writable
string message
```

### 3.5 `MotorFilterParameter.srv`
针对单轴 J1–J7（`OB04` / `OB03` / `OB00`，不含 J8 夹爪）执行白名单参数读取（`READ=0`）、写入（`WRITE=1`）与 Flash 保存（`SAVE=2`）。

```text
uint8 READ=0
uint8 WRITE=1
uint8 SAVE=2
uint8 operation
uint8 joint_index
uint16 parameter_index
string parameter_name
float32 value
---
bool success
bool value_valid
float32 value
string parameter_name
string value_type
bool writable
float32 minimum
float32 maximum
string message
```

---

## 四、Action 定义（`action/`）

### 4.1 `FollowCartesianTrajectory.action`
MIT（`openarmx_cartesian_trajectory_adapter`）与 CSP（`openarmx_cartesian_trajectory_action`）统一的笛卡尔轨迹执行 Action，由 `openarmx_controller_mux` 统一对外托管。

```text
# Goal
string arm
string base_frame
string tool_frame
trajectory_msgs/MultiDOFJointTrajectory trajectory
float64 position_tolerance
float64 orientation_tolerance
float64 goal_time_tolerance
bool allow_partial_execution
---
# Result
int32 error_code
string message
uint32 completed_points
geometry_msgs/Pose final_pose
---
# Feedback
uint32 current_point
uint32 total_points
float64 progress
geometry_msgs/Pose desired_pose
geometry_msgs/Pose actual_pose
float64 position_error
float64 orientation_error
string state
```

---

## 五、编译与命令行调用示例

```bash
colcon build --packages-select openarmx_interfaces --parallel-workers 2 --event-handlers status-

# 查询右臂 J3（OB03）白名单参数目录
ros2 service call /openarmx_right_hardware_params/motor_parameter_directory \
  openarmx_interfaces/srv/MotorParameterDirectory "{joint_index: 3}"

# 读取右臂 CAN 看门狗当前配置
ros2 service call /openarmx_right_hardware_params/watchdog \
  openarmx_interfaces/srv/Watchdog "{write: false, enabled: false, timeout_ticks: 0}"
```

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
