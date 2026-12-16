# openarmx_gripper_description Technical Reference

English | [简体中文](REFERENCE_CN.md) | [Overview](README.md)

**Version**: `V6.1`

---

## 1. Package Metadata & Directory Layout

- **Package**: `openarmx_gripper_description` (`V6.1`, `CC-BY-NC-SA-4.0`)
- **Runtime Dependencies**: `xacro`, `robot_state_publisher`, `rviz2` (plus `joint_state_publisher_gui` used by `display_gripper.launch.py`)
- **Actuator**: J8 **OB00** (`motor_id = 8`, 14 Nm peak)

```text
openarmx_gripper_description/
├── CMakeLists.txt
├── LICENSE
├── package.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── config/hand/openarmx_hand/
│   ├── inertials.yaml          # Hand and finger mass/inertia properties
│   ├── kinematics_link.yaml    # Hand mesh origin offset (0 0 -0.6585 m)
│   ├── joint_limits.yaml       # Placeholder (0 bytes; limits defined in gripper_macro.xacro)
│   └── kinematics.yaml         # Placeholder (0 bytes)
├── launch/
│   └── display_gripper.launch.py
├── meshes/ee/openarmx_hand/
│   ├── collision/              # 3 STL meshes: finger.stl, hand.stl, motor8.stl
│   └── visual/                 # 4 visual meshes: finger.dae, finger.stl, hand.dae, motor8.dae
├── rviz/
│   └── gripper_display.rviz
└── urdf/
    ├── modules/
    │   ├── gripper_macro.xacro              # Public openarmx_gripper_module macro
    │   └── _parts/openarmx_hand_macro.xacro # Internal inertial/mesh helper macros
    ├── ros2_control/
    │   └── gripper.ros2_control.xacro       # openarmx_gripper_ros2_control macro
    └── standalone/
        ├── left_gripper.urdf.xacro          # Standalone left gripper (<robot name="openarmx_left_gripper">)
        └── right_gripper.urdf.xacro         # Standalone right gripper (<robot name="openarmx_right_gripper">)
```

---

## 2. Xacro Macro (`openarmx_gripper_module`)

Defined in `urdf/modules/gripper_macro.xacro`. Computes `ee_prefix = '' if arm_type == '' else 'openarmx_' + arm_prefix`.

| Parameter | Default | Description |
| --- | --- | --- |
| `connected_to` | `'world'` | Parent link name (typically `openarmx_{side}_link7` in assemblies) |
| `create_parent_link` | `false` | Creates `<link name="${connected_to}"/>` when `true` |
| `arm_type` / `arm_prefix` | `'openarmx'` / `''` | Prefix namespace (`'left_'`, `'right_'`, or `''`) |
| `ee_type` | `'openarmx_hand'` | Subdirectory under `meshes/ee/` |
| `ee_inertials`, `ee_kinematics_link` | *(required)* | Loaded YAML dictionaries |
| `xyz_ee` / `rpy_ee` | `'0 0 0.115'` / `'0 0 0'` | Mount transform from `${connected_to}` to `${ee_prefix}hand` (standalone files pass `xyz_ee="0 0 0.0565"`) |
| `tcp_xyz` / `tcp_rpy` | `'0 0 0.08'` / `'0 0 0'` | Transform from `${ee_prefix}hand` to `${ee_prefix}hand_tcp` |
| `description_pkg` | `'openarmx_gripper_description'` | Package resolving `package://` mesh URIs |

### 2.1 Exported Links & Joints

Let `E = ${ee_prefix}` (e.g., `openarmx_left_`, `openarmx_right_`):

| Joint | Type | Parent → Child | Origin `xyz` (m) | Origin `rpy` (rad) | Axis / Limits |
| --- | --- | --- | --- | --- | --- |
| `${arm_prefix}openarmx_hand_joint` | `fixed` | `${connected_to}` → `${E}hand` | `${xyz_ee}` | `${rpy_ee}` | — *(Note exact joint name prefix `${arm_prefix}openarmx_hand_joint`)* |
| `${E}hand_tcp_joint` | `fixed` | `${E}hand` → `${E}hand_tcp` | `${tcp_xyz}` | `${tcp_rpy}` | — |
| `${E}gripper_back_center_joint` | `fixed` | `${E}hand` → `${E}gripper_back_center` | `0 0 0.025` | `0 3.1416 4.7124` | — |
| `${E}gripper_front_center_joint` | `fixed` | `${E}hand` → `${E}gripper_front_center` | `0 0 0.085` | `0 3.1416 4.7124` | — |
| `${E}finger_joint1` | `prismatic` | `${E}hand` → `${E}right_finger` | `0 -0.006 0.015` | `0 0 0` | Axis `0 -1 0`; `[0.0, 0.044]` m, `10.0` m/s, `333` N |
| `${E}finger_joint2` | `prismatic` | `${E}hand` → `${E}left_finger` | `0 0.006 0.015` | `0 0 0` | Axis `0 1 0`; `[0.0, 0.044]` m, `<mimic joint="${E}finger_joint1"/>` |

- `${E}hand` embeds both `hand.dae`/`hand.stl` (`scale="0.001 0.001 0.001"`, offset `0 0 -0.6585` m) and `motor8.dae`/`motor8.stl` (`scale="1.0 1.0 1.0"`, origin `0 0 0`).
- `${E}left_finger` uses `finger.dae`/`finger.stl` at `scale="0.001 0.001 0.001"`; `${E}right_finger` mirrors Y at `scale="0.001 -0.001 0.001"`.

---

## 3. `ros2_control` Macro (`openarmx_gripper_ros2_control`)

Defined in `urdf/ros2_control/gripper.ros2_control.xacro`. Component name defaults to `openarmx_${arm_prefix}gripper_hardware_interface` (`type="system"`).

| Parameter | Default | Description |
| --- | --- | --- |
| `arm_prefix` / `component_name` | `''` / `''` | Side prefix and optional component name override |
| `transport` | `'shared_can'` | `'shared_can'` (reuses arm CAN socket) or `'standalone_can'` (owns CAN socket) |
| `can_interface` / `motor_id` / `can_fd` | `'can1'` / `'8'` / `false` | SocketCAN device, J8 OB00 motor ID, CAN-FD flag |
| `bus_divider` | `'5'` | Divider on 250 Hz RT loop (`250 / 5 = 50 Hz`) |
| `control_mode` | `'mit'` | `'mit'` (default) or explicit `'csp'` |
| `csp_speed_limit` | `'1.0'` | CSP speed limit (rad/s) |
| `use_fake_hardware` / `fake_sensor_commands` | `false` / `false` | `true` selects `fake_components/GenericSystem` (`state_following_offset=0.0`) |
| `hardware_plugin` | `'openarmx_hardware/GripperHardware'` | Real-hardware system plugin class |
| `node_namespace` | `''` | Optional parameter-node namespace (emitted when non-empty) |

**Declared Joint (`openarmx_${arm_prefix}finger_joint1` only; mimic `finger_joint2` is excluded)**:
- **Command Interfaces**: `position`, `velocity`, `effort` (no `kp`/`kd` interfaces)
- **State Interfaces**: `position`, `velocity`, `effort` (all initialized to `0.0`)

---

## 4. Standalone Entrypoints, Launch & Verification

- **`urdf/standalone/left_gripper.urdf.xacro`** (`arm_prefix="left_"`, `can_interface="can1"`, `transport="standalone_can"`, `xyz_ee="0 0 0.0565"`) and **`right_gripper.urdf.xacro`** (`arm_prefix="right_"`, `can_interface="can0"`).
- **`launch/display_gripper.launch.py`**: Arguments `gripper` (`left_gripper` | `right_gripper`, default `left_gripper`) and `launch_rviz` (`true`). Launches `robot_state_publisher`, `joint_state_publisher_gui`, and `rviz2` (`rviz/gripper_display.rviz`).

```bash
colcon build --packages-select openarmx_gripper_description --parallel-workers 2 --event-handlers status-
```

Strict isolation and `motor8` mesh ownership are verified by `test_gripper_description_standalone_strict_isolation` in `openarmx_integrated_description/test/test_modular_descriptions.py`.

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
