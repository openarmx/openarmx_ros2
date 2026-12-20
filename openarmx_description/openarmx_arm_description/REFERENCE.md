# openarmx_arm_description Technical Reference

English | [简体中文](REFERENCE_CN.md) | [Overview](README.md)

**Version**: `V6.1`

---

## 1. Package Metadata & Directory Layout

- **Package**: `openarmx_arm_description` (`V6.1`, `CC-BY-NC-SA-4.0`)
- **Runtime Dependencies**: `xacro`, `robot_state_publisher`, `rviz2` (plus `joint_state_publisher_gui` used by `display_arm.launch.py`)
- **Actuator Mapping**: J1–J2 **OB04** (120 Nm), J3–J4 **OB03** (60 Nm), J5–J7 **OB00** (14 Nm)

```text
openarmx_arm_description/
├── CMakeLists.txt
├── LICENSE
├── package.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── config/arm/openarmx/
│   ├── inertials.yaml          # Per-link mass, CoM origin, 3×3 inertia tensor
│   ├── joint_limits.yaml       # Base joint position, velocity, and effort limits
│   ├── kinematics.yaml         # Joint-to-joint xyz/rpy origins
│   ├── kinematics_link.yaml    # Link visual/collision mesh origins
│   └── kinematics_offset.yaml  # J2 reflection roll offset (±pi/2)
├── launch/
│   └── display_arm.launch.py
├── meshes/arm/openarmx/
│   ├── collision/              # 8 simplified STL meshes (link0..7_symp.stl)
│   └── visual/                 # 16 visual meshes (link0..7.dae + link0..7.stl)
├── rviz/
│   └── arm_display.rviz
└── urdf/
    ├── modules/
    │   ├── arm_macro.xacro             # Public openarmx_arm_module macro
    │   └── _parts/openarmx_macro.xacro # Internal limit/kinematics/inertial helpers
    ├── ros2_control/
    │   └── arm.ros2_control.xacro      # openarmx_arm_only_ros2_control macro
    └── standalone/
        ├── left_arm.urdf.xacro         # Standalone left 7-DOF arm (<robot name="openarmx_left_arm">)
        └── right_arm.urdf.xacro        # Standalone right 7-DOF arm (<robot name="openarmx_right_arm">)
```

---

## 2. Xacro Macros & Coordinate Chain

### 2.1 `openarmx_arm_module` (`urdf/modules/arm_macro.xacro`)

| Parameter | Default | Description |
| --- | --- | --- |
| `arm_type` | `'openarmx'` | Subdirectory selector under `config/arm/` and `meshes/arm/` |
| `arm_prefix` | `''` | Side prefix (`'left_'`, `'right_'`, or `''`) |
| `no_prefix` | `false` | If `true`, sets `prefix = ''`; otherwise `prefix = 'openarmx_' + arm_prefix` |
| `description_pkg` | `'openarmx_arm_description'` | Package resolving `package://` mesh URIs |
| `connected_to` | `'world'` | Parent link name (fixed mount joint omitted if empty) |
| `create_parent_link` | `false` | Creates empty `<link name="${connected_to}"/>` when `true` |
| `xyz` / `rpy` | `'0 0 0'` / `'0 0 0'` | Mount origin from `${connected_to}` to `${prefix}link0` |
| `joint_limits`, `inertials`, `kinematics`, `kinematics_link` | *(required)* | Loaded YAML dictionaries |
| `kinematics_offset` | `none` | Optional YAML offset applied to J2 orientation |

**Mirroring & Offset Rules**:
- `reflect = 1` when `arm_prefix == 'right_'`, else `-1` (both `'left_'` and `''` evaluate `reflect = -1`).
- Visual/collision meshes scale by `1.0 ${1.0*reflect} 1.0`, and inertial CoM Y-coordinate mirrors by `${reflect * I.origin.y}`. `link4` explicitly overrides `reflect="1"` because its CAD geometry is asymmetric non-mirrored.
- `limit_offset_joint2`: `+pi/2` if `'right_' in prefix`, `-pi/2` if `'left_' in prefix`, else `0`.
- `joint1` limits mirror across sides: `left_` applies `reflect = -1` (`[-3.344396, 1.25]` rad), while `right_` and single-arm `''` apply `reflect = +1` (`[-1.25, 3.344396]` rad).

### 2.2 Exported Links, Joints & Kinematic Chain

Let `P = ${prefix}` (e.g., `openarmx_left_`, `openarmx_right_`, `openarmx_`, or `''`):

| Joint | Type | Parent → Child | Origin `xyz` (m) | Origin `rpy` (rad) | Axis |
| --- | --- | --- | --- | --- | --- |
| `${P}${connected_to}_joint` | `fixed` | `${connected_to}` → `${P}link0` | `${xyz}` | `${rpy}` | — |
| `${P}joint1` | `revolute` | `${P}link0` → `${P}link1` | `0 0 0.058` | `0 0 0` | `0 0 1` |
| `${P}joint2` | `revolute` | `${P}link1` → `${P}link2` | `-0.0205 0 0.081` | `${reflect*1.5708} 0 0` | `-1 0 0` |
| `${P}joint3` | `revolute` | `${P}link2` → `${P}link3` | `0.02 0 0.099` | `0 0 0` | `0 0 1` |
| `${P}joint4` | `revolute` | `${P}link3` → `${P}link4` | `0 0.031002 0.14181` | `0 0 0` | `0 1 0` |
| `${P}joint4_ext` | `fixed` | `${P}link4` → `${P}link4_ext` | `0 ${-0.065 if reflect==-1 else 0} 0` | `0 0 0` | — |
| `${P}joint5` | `revolute` | `${P}link4` → `${P}link5` | `0 -0.0309 0.126` | `0 0 0` | `0 0 1` |
| `${P}joint6` | `revolute` | `${P}link5` → `${P}link6` | `0.037426 0 0.131` | `0 0 0` | `1 0 0` |
| `${P}joint7` | `revolute` | `${P}link6` → `${P}link7` | `-0.0375 0 0` | `0 0 0` | `0 ${reflect} 0` |
| `${P}link7_pico_joint` | `fixed` | `${P}link7` → `${P}link7_pico` | `0 0 0` | `0 3.1416 4.7124` | — |
| `${P}tool_joint` | `fixed` | `${P}link7` → `${P}tool` | `0 0 0.0585` | `0 3.1416 4.7124` | — |

---

## 3. Evaluated URDF Joint Limits

`openarmx-limits` computes `raw_lo = lower * reflect + offset`, `raw_hi = upper * reflect + offset`, then sorts `[min, max]`:

| Joint | Motor | Right Arm (`right_`, `reflect=+1`) | Left Arm (`left_`, `reflect=-1`) | Single Arm (`''`, `reflect=-1`) | Max Velocity | Max Effort |
| --- | --- | --- | --- | --- | ---: | ---: |
| `joint1` | OB04 | `[-1.25, 3.344396]` rad | `[-3.344396, 1.25]` rad | `[-1.25, 3.344396]` rad | `10.47` rad/s | `120` Nm |
| `joint2` | OB04 | `[-0.017453, 3.176499]` rad | `[-3.176499, 0.017453]` rad | `[-1.605703, 1.588250]` rad | `10.47` rad/s | `120` Nm |
| `joint3` | OB03 | `[-1.57, 1.57]` rad | `[-1.57, 1.57]` rad | `[-1.57, 1.57]` rad | `10.47` rad/s | `60` Nm |
| `joint4` | OB03 | `[0.0, 1.8]` rad | `[0.0, 1.8]` rad | `[0.0, 1.8]` rad | `10.47` rad/s | `60` Nm |
| `joint5` | OB00 | `[-1.50, 1.50]` rad | `[-1.50, 1.50]` rad | `[-1.50, 1.50]` rad | `10.47` rad/s | `14` Nm |
| `joint6` | OB00 | `[-0.75, 0.75]` rad | `[-0.75, 0.75]` rad | `[-0.75, 0.75]` rad | `10.47` rad/s | `14` Nm |
| `joint7` | OB00 | `[-1.40, 1.40]` rad | `[-1.40, 1.40]` rad | `[-1.40, 1.40]` rad | `10.47` rad/s | `14` Nm |

---

## 4. `ros2_control` Macro (`openarmx_arm_only_ros2_control`)

Defined in `urdf/ros2_control/arm.ros2_control.xacro`. Component name defaults to `openarmx_${arm_prefix}arm_hardware_interface` (`type="system"`).

| Parameter | Default | Description |
| --- | --- | --- |
| `arm_type` / `arm_prefix` / `component_name` | `'openarmx'` / `''` / `''` | Hardware type tag, joint prefix, optional component name override |
| `use_fake_hardware` / `fake_sensor_commands` | `false` / `false` | `true` selects `fake_components/GenericSystem` (`state_following_offset=0.0`) |
| `hardware_plugin` | `'openarmx_hardware/ArmHardware'` | Real-hardware system plugin class |
| `can_interface` / `can_fd` | `'can1'` / `false` | SocketCAN interface and CAN-FD flag |
| `control_mode` | `'mit'` | Hardware control mode (`mit`, `csp`, `speed`) |
| `csp_speed_limit` / `speed_mode_limit` | `0.5` / `0.5` | CSP / Speed mode velocity caps (rad/s) |
| `speed_velocity_law` / `speed_kout` / `speed_acceleration` | `0` / `20.0` / `10.0` | Speed mode law selector, outer gain, and acceleration limit |
| `node_namespace` | `''` | Optional hardware parameter-node namespace (emitted when non-empty) |

**Per-Joint Interfaces (`openarmx_${arm_prefix}joint1..7`)**:
- **Command Interfaces**: `position`, `velocity`, `effort`, `kp`, `kd` (5 per joint, 35 total)
- **State Interfaces**: `position`, `velocity`, `effort` (all initialized to `0.0`)

---

## 5. Standalone Entrypoints & Launch File

- **`urdf/standalone/left_arm.urdf.xacro`** (`arm_prefix="left_"`, `can_interface="can1"`) and **`right_arm.urdf.xacro`** (`arm_prefix="right_"`, `can_interface="can0"`): accept `arm_type`, `arm_prefix`, `no_prefix`, `parent`, `xyz`, `rpy`, `ros2_control`, and all `arm.ros2_control.xacro` parameters.
- **`launch/display_arm.launch.py`**: Arguments `arm` (`left_arm` | `right_arm`, default `left_arm`) and `launch_rviz` (`true`). Launches `robot_state_publisher`, `joint_state_publisher_gui`, and `rviz2` (`rviz/arm_display.rviz`) with `ros2_control="false"`.

---

## 6. Build & Verification

```bash
colcon build --packages-select openarmx_arm_description --parallel-workers 2 --event-handlers status-
```

Strict isolation and mesh-ownership verification are covered by `test_arm_description_standalone_strict_isolation` inside `openarmx_integrated_description/test/test_modular_descriptions.py`.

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
