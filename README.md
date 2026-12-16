# OpenArmX ROS 2 Core (`openarmx_ros2`)

🌐 [简体中文](README_CN.md) | English

**Version**: `V6.1`

## Repository Overview

`openarmx_ros2` is the core ROS 2 Humble control stack for the **OpenArmX V6.1** bimanual manipulator platform. It provides modular robot descriptions, decoupled `ros2_control` hardware interfaces backed by the pre-compiled `openarmx-can` `.deb` driver (`OB04` / `OB03` / `OB00`), real-time joint and Cartesian controllers, a 4-in-1 controller multiplexer, runtime torque protection, unified bringup, and MoveIt 2 motion planning configurations for both simulated (`use_fake_hardware:=true`) and real hardware deployments.

## Key Capabilities

- **Modular Bimanual Architecture**: Dual 7-DOF arms with optional decoupled J8 grippers (shared CAN or dedicated CAN transport, or bare-flange configuration), supporting bimanual and standalone single-arm deployments.
- **Multi-Mode Hardware Control**: Supports `MIT`, `CSP` (position), and `Speed` (velocity) hardware modes via the system-installed `openarmx-can` SocketCAN runtime `.deb` package.
- **4-in-1 Unified Execution (`execution:=unified`)**: Combines joint forward control, joint trajectory execution, 250 Hz real-time Cartesian control, and Cartesian trajectory execution with automatic demand-driven switching via `openarmx_controller_mux`.
- **Dual-Mode Cartesian Trajectory Validation**: Supports `strict` (full-preview rejection on unreachable/over-limit points) and `best_effort` (valid-prefix execution with explicit diagnostics) across both CSP and MIT Cartesian trajectory controllers.
- **Dynamics & Safety Stack**: Real-time Pinocchio RNEA gravity/dynamics compensation (`openarmx_control_core`), per-motor health and fault monitoring, and configurable torque-guard protection (`openarmx_torque_guard`, disabled by default until commissioned for your setup).

## Packages & Directory Layout

```text
openarmx_ros2/
├── openarmx/                                     # Core stack metapackage
├── openarmx_core/                                # Low-level interfaces, dynamics & hardware plugins
│   ├── openarmx_interfaces/                      # Custom messages, services & FollowCartesianTrajectory action
│   ├── openarmx_control_core/                    # Pinocchio RNEA dynamics & safety math library
│   └── openarmx_hardware/                        # Decoupled ArmHardware (7-DOF) & GripperHardware (J8) (links openarmx-can .deb)
├── openarmx_controller/                          # ROS 2 controllers, Mux, torque guard & kinematics
│   ├── openarmx_forward_controller/              # Joint FPC + MIT joint/Cartesian trajectory adapters
│   ├── openarmx_cartesian_controller/            # 250 Hz real-time Cartesian controller (DLS/QP/FD)
│   ├── openarmx_cartesian_trajectory_controller/ # Dual-mode Cartesian trajectory controller plugin
│   ├── openarmx_controller_mux/                  # 4-in-1 unified mode controller multiplexer
│   ├── openarmx_torque_guard/                    # Torque-guard coordinator, trajectory gate & guarded JTC
│   └── third_party/                              # Vendored kinematics_interface{,_kdl,_pinocchio}
├── openarmx_description/                         # Modular URDF/xacro descriptions & meshes
│   ├── openarmx_arm_description/                 # 7-DOF arm xacro, limits & inertial models
│   ├── openarmx_gripper_description/             # Parallel gripper xacro & meshes
│   └── openarmx_integrated_description/          # Top-level bimanual/single-arm assembly & RViz presets
├── openarmx_bringup/                             # Unified control_v2 launch entries & controller YAMLs
└── openarmx_bimanual_moveit_config/              # Bimanual MoveIt 2 config, SRDF & launch files
```

## Requirements

- Ubuntu 22.04 LTS with **ROS 2 Humble**.
- Pre-compiled `openarmx-can` runtime `.deb` package installed on the host (`sudo dpkg -i openarmx-can_2.0.0_amd64.deb`).
- `colcon`, `rosdep`, C++17 toolchain, Pinocchio, and Linux SocketCAN utilities.
- MoveIt 2 (required for `openarmx_bimanual_moveit_config`).
- For real hardware: OpenArmX `OB04` / `OB03` / `OB00` actuators and configured SocketCAN interfaces (default `can1` = left arm, `can0` = right arm, `can_fd:=false`).

## Build

Run from the workspace root (replace `OPENARMX_WS` if located elsewhere):

```bash
export OPENARMX_WS="$HOME/openarmx_ws"
cd "$OPENARMX_WS"
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --skip-keys openarmx_can -r -y

# Build core packages (recommended parallel-workers=2 for memory stability)
colcon build --base-paths src --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF
source "$OPENARMX_WS/install/setup.bash"
```

> **Note**: On ROS 2 Humble, `openarmx_cartesian_trajectory_controller` should be built with `-DBUILD_TESTING=OFF`. To build and run unit tests for other core packages (e.g., `openarmx_control_core`, `openarmx_hardware`, `openarmx_forward_controller`), build those packages selectively with `-DBUILD_TESTING=ON`.

## Quick Start

### 1. Simulation / Fake Hardware Bringup

```bash
source /opt/ros/humble/setup.bash
source "$OPENARMX_WS/install/setup.bash"

# Unified 4-in-1 mode (default execution:=unified)
ros2 launch openarmx_bringup openarmx.control_v2.launch.py \
  use_fake_hardware:=true control_mode:=mit execution:=unified launch_rviz:=true
```

### 2. Simulation MoveIt 2 Trajectory Planning

```bash
ros2 launch openarmx_bimanual_moveit_config demo_sim.launch.py \
  control_mode:=csp launch_rviz:=true
```

### 3. Real Hardware Safety Notice

Before setting `use_fake_hardware:=false`, verify that the robot is securely mounted, the workspace is clear, the emergency stop is within reach, and CAN interfaces (`left_can_interface:=can1`, `right_can_interface:=can0`, `can_fd:=false`) are properly brought up. Always start with low speed and small displacements.

### Common `openarmx.control_v2.launch.py` Arguments

| Argument | Options | Default | Description |
| --- | --- | --- | --- |
| `use_fake_hardware` | `true` / `false` | `true` | Selects mock hardware or real SocketCAN hardware |
| `control_mode` | `mit` / `csp` / `speed` | `mit` | Low-level actuator control mode |
| `execution` | `unified` / `forward` / `trajectory` / `cartesian` / `cartesian_trajectory` | `unified` | Controller topology (`speed` mode uses `forward`) |
| `arm_selection` | `both` / `left` / `right` | `both` | Active arm configuration |
| `hand` | `true` / `false` | `true` | Enables decoupled J8 gripper hardware/controllers |
| `cartesian_validation_mode` | `strict` / `best_effort` | (YAML default) | Override for Cartesian trajectory validation policy |
| `launch_rviz` | `true` / `false` | `true` | Launches RViz2 visualization |

## Documentation Index

| Module | Overview (EN) | Technical Reference (EN) |
| --- | --- | --- |
| **Core Stack (`openarmx_core`)** | [openarmx_core/README.md](openarmx_core/README.md) | [interfaces](openarmx_core/openarmx_interfaces/REFERENCE.md) · [control_core](openarmx_core/openarmx_control_core/REFERENCE.md) · [hardware](openarmx_core/openarmx_hardware/REFERENCE.md) |
| **Controllers (`openarmx_controller`)** | [openarmx_controller/README.md](openarmx_controller/README.md) | [forward](openarmx_controller/openarmx_forward_controller/REFERENCE.md) · [cartesian](openarmx_controller/openarmx_cartesian_controller/REFERENCE.md) · [ctc](openarmx_controller/openarmx_cartesian_trajectory_controller/REFERENCE.md) · [mux](openarmx_controller/openarmx_controller_mux/REFERENCE.md) · [torque_guard](openarmx_controller/openarmx_torque_guard/REFERENCE.md) · [third_party](openarmx_controller/third_party/REFERENCE.md) |
| **Descriptions (`openarmx_description`)** | [openarmx_description/README.md](openarmx_description/README.md) | [arm](openarmx_description/openarmx_arm_description/REFERENCE.md) · [gripper](openarmx_description/openarmx_gripper_description/REFERENCE.md) · [integrated](openarmx_description/openarmx_integrated_description/REFERENCE.md) |
| **Bringup (`openarmx_bringup`)** | [openarmx_bringup/README.md](openarmx_bringup/README.md) | [openarmx_bringup/REFERENCE.md](openarmx_bringup/REFERENCE.md) |
| **MoveIt 2 (`openarmx_bimanual_moveit_config`)** | [openarmx_bimanual_moveit_config/README.md](openarmx_bimanual_moveit_config/README.md) | [openarmx_bimanual_moveit_config/REFERENCE.md](openarmx_bimanual_moveit_config/REFERENCE.md) |

## Verification & Testing

Offline dynamics, hardware state-machine, and controller unit tests can be built and run without physical CAN hardware:

```bash
colcon build --base-paths src --packages-select \
  openarmx_control_core openarmx_hardware \
  openarmx_forward_controller openarmx_integrated_description \
  --parallel-workers 2 --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select \
  openarmx_control_core openarmx_hardware \
  openarmx_forward_controller openarmx_integrated_description \
  --event-handlers console_direct+
```

## License

This repository is licensed under **CC BY-NC-SA 4.0**. See [LICENSE](LICENSE) and individual package `LICENSE` / `package.xml` files for details (vendored packages under `openarmx_controller/third_party/` retain their upstream Apache-2.0 licenses).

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
