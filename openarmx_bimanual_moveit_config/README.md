# openarmx_bimanual_moveit_config

English | [简体中文](README_CN.md)

**Version**: `V6.1`

> **Detailed Reference**: For architecture principles, full parameter tables, SRDF poses, ROS 2 interfaces, and C++/Python/CLI API examples, see **[REFERENCE.md](REFERENCE.md)** ([中文详解](REFERENCE_CN.md)).

## Overview

`openarmx_bimanual_moveit_config` is the **MoveIt 2 motion planning, kinematics, collision checking, and RViz visualization configuration package** for the OpenArmX bimanual 7-DOF robot (14 arm joints + 2 grippers).

It provides:
- Bimanual planning groups (`left_arm`, `right_arm`, `left_gripper`, `right_gripper`), KDL kinematics, SRDF self-collision matrix, and pre-defined named poses.
- One-command MoveIt launch wrappers for both **simulation (fake hardware)** and **real SocketCAN hardware** (`CSP` and `MIT` modes at 250 Hz).
- A standalone `move_group_v2.launch.py` entry point that attaches MoveIt directly to a running `openarmx_bringup` control stack (including the 4-in-1 `execution:=unified` architecture).

---

## Launch Methods

First build and source your ROS 2 Humble workspace:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_bimanual_moveit_config
source install/setup.bash
```

### 1. Simulation (Fake Hardware — No Physical Robot Required)

#### Option A: One-command simulation launch

```bash
ros2 launch openarmx_bimanual_moveit_config demo_sim.launch.py
```

- Uses `use_fake_hardware:=true`, `control_mode:=csp`, `update_rate:=250` by default.
- To test MIT trajectory execution in simulation:

```bash
ros2 launch openarmx_bimanual_moveit_config demo_sim.launch.py control_mode:=mit
```

- Convenience script: `./src/openarmx_ros2/openarmx_bimanual_moveit_config/run_bimanual_moveit_sim.sh`

#### Option B: Attach MoveIt to a running `control_v2` simulation stack (4-in-1 `unified` or `trajectory`)

Terminal 1 — start the control stack:
```bash
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true execution:=unified control_mode:=mit launch_rviz:=false
```

Terminal 2 — attach MoveGroup + MoveIt RViz:
```bash
ros2 launch openarmx_bimanual_moveit_config move_group_v2.launch.py
```

---

### 2. Real Robot (Physical SocketCAN Hardware)

#### Prerequisites

Bring up both CAN interfaces (CAN 2.0 at 1 Mbps by default; left arm = `can1`, right arm = `can0`):

```bash
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can1 down 2>/dev/null || true
sudo ip link set can0 up type can bitrate 1000000
sudo ip link set can1 up type can bitrate 1000000
```

#### Option A: One-command real robot launch (`demo.launch.py`)

CSP mode (default):
```bash
ros2 launch openarmx_bimanual_moveit_config demo.launch.py \
  use_fake_hardware:=false control_mode:=csp \
  right_can_interface:=can0 left_can_interface:=can1 can_fd:=false
```

MIT mode (with dynamics gravity feedforward):
```bash
ros2 launch openarmx_bimanual_moveit_config demo.launch.py \
  use_fake_hardware:=false control_mode:=mit \
  right_can_interface:=can0 left_can_interface:=can1 can_fd:=false
```

With optional Torque Guard enabled:
```bash
ros2 launch openarmx_bimanual_moveit_config demo.launch.py \
  use_fake_hardware:=false control_mode:=csp torque_guard_enable:=true
```

#### Option B: Attach MoveIt to a running real 4-in-1 `control_v2` stack (Recommended for multi-mode operation)

Terminal 1 — start the 4-in-1 unified hardware stack:
```bash
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false execution:=unified control_mode:=mit \
  right_can_interface:=can0 left_can_interface:=can1 can_fd:=false launch_rviz:=false
```

Terminal 2 — attach MoveGroup + MoveIt RViz:
```bash
ros2 launch openarmx_bimanual_moveit_config move_group_v2.launch.py
```

---

## Key Launch Parameters

### `demo.launch.py` & `demo_sim.launch.py`

| Parameter | Default (`demo` / `demo_sim`) | Description |
| --- | --- | --- |
| `use_fake_hardware` | `false` / `true` | `true` for simulation, `false` for physical CAN hardware |
| `control_mode` | `csp` | Arm control mode: `csp` or `mit` |
| `right_can_interface` | `can0` | Right arm SocketCAN interface |
| `left_can_interface` | `can1` | Left arm SocketCAN interface |
| `can_fd` | `false` | `false` for CAN 2.0 (1 Mbps), `true` for CAN-FD |
| `update_rate` | `250` | `ros2_control` control loop frequency (Hz) |
| `max_velocity` | `1.0` | Arm planning & execution velocity cap in `(0, 1.5]` rad/s |
| `max_acceleration` | `1.0` | Arm planning acceleration cap in `(0, 2.0]` rad/s² |
| `csp_speed_limit` | `''` (follows `max_velocity`) | Optional CSP motor speed override in `(0, 15.0]` rad/s |
| `allowed_start_tolerance` | `0.02` | Start-state mismatch tolerance in `(0, 5 deg]` rad |
| `trajectory_retime_enable` | `true` | Enable MIT adapter trajectory retiming |
| `launch_rviz` | `true` | Launch MoveIt RViz (`config/moveit.rviz`) |
| `arm_prefix` | `''` | Optional ROS 2 namespace prefix (multi-robot setups) |
| `description_package` | `openarmx_integrated_description` | URDF/xacro description package |
| `torque_guard_enable` | `false` | Enable optional overload torque protection (`torque_guard_*`) |

> **Note**: `robot_controller` is enforced as `joint_trajectory_controller` by both `demo.launch.py` and `demo_sim.launch.py` (passing `forward_position_controller` raises a launch error).

### `move_group_v2.launch.py`

| Parameter | Default | Description |
| --- | --- | --- |
| `namespace` | `''` | Target ROS 2 namespace matching the running control stack |
| `launch_rviz` | `true` | Launch MoveIt RViz |
| `max_velocity` | `1.0` | Arm planning velocity cap in `(0, 1.5]` rad/s |
| `max_acceleration` | `1.0` | Arm planning acceleration cap in `(0, 2.0]` rad/s² |
| `allowed_start_tolerance` | `0.02` | Start-state tolerance in `(0, 5 deg]` rad |

---

## Key Configuration Files

| File | Purpose |
| --- | --- |
| `config/openarmx_bimanual.srdf` | Planning groups (`left_arm`, `right_arm`, `left_gripper`, `right_gripper`), end-effectors, named poses (`home`, `hands_up`, `open`/`closed`, etc.), and self-collision matrix |
| `config/kinematics.yaml` | KDL IK solver settings (`0.005` search resolution, `0.05 s` timeout) |
| `config/moveit_controllers.yaml` | Mapping to `left/right_joint_trajectory_controller` (`FollowJointTrajectory`) and `left/right_gripper_controller` (`GripperCommand`) |
| `config/joint_limits.yaml` | Baseline joint velocity/acceleration scaling factors (overridden at runtime by `max_velocity`/`max_acceleration`) |
| `config/pilz_cartesian_limits.yaml` | Pilz LIN/PTP/CIRC Cartesian velocity & acceleration bounds |
| `config/moveit.rviz` | Pre-configured RViz layout with MotionPlanning plugin |

---

## Further Reading

- **[Detailed Technical Reference (EN)](REFERENCE.md)** | **[技术详解与接口文档 (中文)](REFERENCE_CN.md)** — launch orchestration, runtime limit clamping, MoveIt 2.5.10 safety shim, all 26 parameters, complete SRDF pose table, ROS 2 action/service/topic interfaces, and C++/Python/CLI API examples.
- [OpenArmX Bringup Guide](../openarmx_bringup/README.md) | [Bringup 中文文档](../openarmx_bringup/README_CN.md)
- [OpenArmX ROS 2 Root Overview](../README.md)

## License

Licensed under [CC BY-NC-SA 4.0](../LICENSE). Copyright (c) 2026 Chengdu Changshu Robotics Co., Ltd.

---

## 📞 Contact Us

### Chengdu Changshu Robotics Co., Ltd.
**成都长数机器人有限公司**

| Contact | Details |
|---------|---------|
| 📧 Email | openarmrobot@gmail.com |
| 📱 Phone / WeChat | +86-17746530375 |
| 🌐 Website | https://openarmx.com/ |
| 🌐 Docs | http://docs.openarmx.com/ |
| 📍 Address | Daochao Robotics Experience Base (Tomorrow City), Tianjin Humanoid Robot Center, Xiqing District, Tianjin, China |
| 👤 Contact Person | Mr. Wang |
