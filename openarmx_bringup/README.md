# openarmx_bringup

English | [简体中文](README_CN.md)

**Version**: `V6.1`

> **Detailed Reference**: For 4-in-1 unified architecture principles, staged hardware activation, complete launch parameter tables, modular/single-arm launches, ROS 2 topic/action/service maps, and API examples, see **[REFERENCE.md](REFERENCE.md)** ([中文详解](REFERENCE_CN.md)).

## Overview

`openarmx_bringup` is the **runtime launch and controller configuration package** for OpenArmX single-arm and bimanual robots.

It provides:
- **Canonical 4-in-1 unified control stack** (`openarmx.control_v2.launch.py`, default `execution:=unified`) supporting **Joint RT**, **250 Hz Cartesian RT**, **Joint Trajectory**, and **Cartesian Trajectory** simultaneously via `openarmx_controller_mux` with bumpless handoff.
- Full support for **Simulation (`GenericSystem` fake hardware)** and **Real Robot (SocketCAN hardware)** across `MIT`, `CSP`, and `Speed` modes (including per-arm mixed modes and orthogonal gripper `MIT`/`CSP` control).
- Composable modular launches (`launch/assemblies/bimanual.launch.py`, `launch/modules/{left,right}_{arm,gripper}.launch.py`), convenience Cartesian/VR wrappers (`openarmx.cartesian.launch.py`, `openarmx.cartesian_vr.launch.py`), and legacy MoveIt compatibility (`openarmx.bimanual.launch.py`).

---

## Launch Methods

First build and source your ROS 2 Humble workspace:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select openarmx_bringup
source install/setup.bash
```

### 1. Simulation (Fake Hardware — No Physical Robot Required)

#### Default 4-in-1 unified simulation (MIT, both arms + grippers, RViz)

```bash
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=mit execution:=unified
```

#### Simulation in CSP or Speed mode

```bash
# CSP 4-in-1 unified (supports Joint RT, Cartesian RT, JTC, and CTC)
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=csp execution:=unified

# Speed 4-in-1 unified (supports Joint RT and Cartesian RT velocity control)
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=speed execution:=unified
```

#### Standalone single-arm or single-gripper simulation

```bash
ros2 launch openarmx_bringup launch/modules/left_arm.launch.py use_fake_hardware:=true
ros2 launch openarmx_bringup launch/modules/left_gripper.launch.py use_fake_hardware:=true
```

---

### 2. Real Robot (Physical SocketCAN Hardware)

#### Prerequisites

Bring up CAN 2.0 interfaces at 1 Mbps (default mapping: left arm = `can1`, right arm = `can0`):

```bash
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can1 down 2>/dev/null || true
sudo ip link set can0 up type can bitrate 1000000
sudo ip link set can1 up type can bitrate 1000000
```

#### Bimanual 4-in-1 unified real robot (Recommended)

```bash
# MIT 4-in-1 unified (RNEA gravity feedforward + 250 Hz Cartesian RT + MIT JTC/CTC)
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false control_mode:=mit execution:=unified \
  left_can_interface:=can1 right_can_interface:=can0 can_fd:=false

# CSP 4-in-1 unified
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false control_mode:=csp execution:=unified \
  left_can_interface:=can1 right_can_interface:=can0 can_fd:=false

# Speed 4-in-1 unified
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false control_mode:=speed execution:=unified \
  left_can_interface:=can1 right_can_interface:=can0 can_fd:=false
```

#### Single-arm real robot or mixed-mode bimanual

```bash
# Right arm only on can0
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false arm_selection:=right right_can_interface:=can0 \
  control_mode:=mit execution:=unified can_fd:=false

# Mixed-mode bimanual (left=MIT, right=CSP)
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false left_control_mode:=mit right_control_mode:=csp \
  execution:=unified can_fd:=false
```

#### Single-channel modes (when 4-in-1 mux is not needed)

```bash
# Standalone Cartesian RT controller (supports mit / csp / speed)
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=false control_mode:=mit execution:=cartesian_rt \
  cartesian_response_mode:=fast can_fd:=false

# Standalone CSP Cartesian Trajectory Controller (convenience wrapper)
ros2 launch openarmx_bringup openarmx.cartesian.launch.py
```

---

## Key Launch Parameters (`openarmx.control_v2.launch.py`)

| Parameter | Default | Options / Notes |
| --- | --- | --- |
| `use_fake_hardware` | `true` | `true` (simulation) \| `false` (real CAN hardware) |
| `arm_selection` | `both` | `both` \| `left` \| `right` |
| `control_mode` | `mit` | `mit` \| `csp` \| `speed` (override per side via `left_control_mode` / `right_control_mode`) |
| `execution` | `unified` | `unified` (4-in-1) \| `forward` \| `trajectory` \| `cartesian` (CSP only) \| `cartesian_rt` |
| `hand` | `true` | Enable grippers (`true` \| `false`); per-side override via `left_ee_type` / `right_ee_type` (`openarmx_hand` \| `none`) |
| `left_can_interface` / `right_can_interface` | `can1` / `can0` | SocketCAN device names |
| `can_fd` | `false` | `false` for CAN 2.0 (1 Mbps), `true` for CAN-FD |
| `update_rate` | `250` | `ros2_control` loop frequency (Hz) |
| `gripper_control_mode` | `mit` | Independent J8 drive mode (`mit` \| `csp`; never altered by arm `control_mode`) |
| `gripper_control` | `auto` | `auto` (resolves to lightweight `topic` + `legacy_gripper_relay` Action bridge) \| `topic` \| `action` |
| `cartesian_solver` | `qp` | 250 Hz Cartesian RT solver: `dls` \| `qp` \| `fd` |
| `cartesian_response_mode` | `precision` | Cartesian RT shaping preset: `precision` \| `fast` |
| `cartesian_validation_mode` | `''` (YAML `strict`) | Cartesian trajectory validation policy (MIT & CSP): `strict` \| `best_effort` |
| `launch_rviz` | `true` | Launch RViz (`openarmx_integrated_description/rviz/bimanual.rviz`) |
| `namespace` | `''` | Optional ROS 2 namespace for multi-robot setups |
| `torque_guard_enable` | `false` | Optional overload protection (`mit`/`csp`; see `torque_guard_*`) |

---

## Key Configuration Files

| Path | Purpose |
| --- | --- |
| `config/controllers/modules/{left,right}_arm_controllers.yaml` | **Runtime single source of truth** for per-arm controllers (FPC, Cartesian RT, JTC, CTC, MIT gain defaults, RNEA/shaper params, `validation_mode`) |
| `config/controllers/modules/{left,right}_gripper_controllers.yaml` | Per-gripper controller config (`ForwardCommandController` + `GripperActionController`) |
| `config/controllers/openarmx_control_v2.yaml` | Merged compatibility snapshot kept in parity for external tools |
| `config/controllers/torque_guard.yaml` | Configure-only peak torque limits & stop/hold parameters for Torque Guard |
| `rviz/bimanual.rviz` | RViz configuration for bimanual visualization |

---

## Further Reading

- **[Detailed Technical Reference (EN)](REFERENCE.md)** | **[技术详解与接口文档 (中文)](REFERENCE_CN.md)** — 4-in-1 unified architecture, staged activation, Plan B gripper bridge, full launch parameter tables, all launch files & scripts, ROS 2 interface map, API examples, and tests.
- [OpenArmX Bimanual MoveIt Config](../openarmx_bimanual_moveit_config/README.md)
- [OpenArmX ROS 2 Root Overview](../README.md)

## License

Licensed under [CC BY-NC-SA 4.0](LICENSE). Copyright (c) 2026 Chengdu Changshu Robotics Co., Ltd.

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
