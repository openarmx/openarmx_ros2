# openarmx_interfaces Technical Reference

English | [简体中文](REFERENCE_CN.md) | [Overview](README.md)

**Version**: `V6.1`

---

## 1. Package Metadata & Directory Layout

- **Package**: `openarmx_interfaces` (`V6.1`, `CC-BY-NC-SA-4.0`)
- **Build Dependencies**: `ament_cmake`, `rosidl_default_generators`, `builtin_interfaces`, `geometry_msgs`, `trajectory_msgs`
- **Runtime Group**: `rosidl_interface_packages`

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

## 2. Messages (`msg/`)

All 7-axis arm messages use SI units (`rad`, `rad/s`, `rad/s²`, `Nm`) and fixed 7-element arrays for J1–J7 (J8 gripper uses a separate metre-based position topic/action). Real-time consumers track `sequence` per DDS publisher GID and enforce both arrival and producer stamp freshness.

### 2.1 `JointReference7.msg`
Primary mode-neutral 7-DOF reference consumed by `openarmx_forward_controller` (`~/joint_reference`).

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
Expert MIT direct command consumed by `openarmx_forward_controller` (`~/mit_full_commands`). Bypasses internal Pinocchio RNEA and internal feedforward slew/amplitude limiters (`effort` is direct feedforward torque in Nm, still clamped by hardware `max_effort`).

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
Published at 20 Hz (`Reliable` + `TransientLocal`) by `TorqueGuardRuntime` (`openarmx_{side}_hardware_params/torque_guard_status`). All monotonic times refer to host `steady_clock`.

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

### 2.4 Auxiliary / Compatibility 7-DOF Messages

- **`JointTrajectoryPoint7.msg`**: `uint64 sequence`, `bool active`, `float64[7] position`, `float64[7] velocity`, `float64[7] acceleration`.
- **`MitJointCommand7.msg`**: `uint64 sequence`, `bool active`, `float64[7] position`, `float64[7] velocity`, `float64[7] effort`, `float64[7] acceleration`, `builtin_interfaces/Time source_stamp`, `float64 validity_timeout_s`, `uint8 solver_status`, `float64 pose_error_norm`, `string solver_id`.
- **`MitJointReference7.msg`**: `uint64 sequence`, `bool active`, `float64[7] position`, `float64[7] velocity`, `float64[7] acceleration`, `float64[7] effort`, `builtin_interfaces/Time source_stamp`, `float64 validity_timeout_s`, `float64 interpolation_duration_s`, `uint8 solver_status`, `float64 position_error_m`, `float64 orientation_error_rad`, `string solver_id`.

---

## 3. Services (`srv/`)

### 3.1 `TorqueGuardControl.srv`
Coordinator-to-hardware handshake (`openarmx_{side}_hardware_params/torque_guard_control`). An `accepted=true` response queues the request; confirm loop application via `TorqueGuardStatus`.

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
Single-motor fault clear & re-enable (`CLEAR_AND_ENABLE=0`) or global controller re-arm (`REARM_CONTROL=1`). Requires `operator_confirmed=true`. Never enables the whole arm in `CLEAR_AND_ENABLE`.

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
Reads or writes ORIBOT `CAN_TIMEOUT` (`20000 ticks ≈ 1 s`, `0` disables) across an arm's motors.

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
Returns the reviewed parameter catalog for arm joints J1–J7 (`OB04` / `OB03` / `OB00`).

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
Single-axis ORIBOT whitelisted parameter `READ(0)` / `WRITE(1)` / Flash `SAVE(2)` for J1–J7 (`OB04` / `OB03` / `OB00`; J8 gripper excluded).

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

## 4. Actions (`action/`)

### 4.1 `FollowCartesianTrajectory.action`
Unified Cartesian trajectory execution interface used by both MIT (`openarmx_cartesian_trajectory_adapter`) and CSP (`openarmx_cartesian_trajectory_action`), relayed via `openarmx_controller_mux`.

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

## 5. Build & CLI Examples

```bash
colcon build --packages-select openarmx_interfaces --parallel-workers 2 --event-handlers status-

# Query right arm J3 (OB03) parameter directory
ros2 service call /openarmx_right_hardware_params/motor_parameter_directory \
  openarmx_interfaces/srv/MotorParameterDirectory "{joint_index: 3}"

# Read right arm CAN watchdog status
ros2 service call /openarmx_right_hardware_params/watchdog \
  openarmx_interfaces/srv/Watchdog "{write: false, enabled: false, timeout_ticks: 0}"
```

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
