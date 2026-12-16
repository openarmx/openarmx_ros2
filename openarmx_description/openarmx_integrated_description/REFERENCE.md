# openarmx_integrated_description Technical Reference

English | [简体中文](REFERENCE_CN.md) | [Overview](README.md)

**Version**: `V6.1`

---

## 1. Package Metadata & Directory Layout

- **Package**: `openarmx_integrated_description` (`V6.1`, `CC-BY-NC-SA-4.0`)
- **Dependencies**: `rclpy`, `sensor_msgs`; runtime `openarmx_arm_description`, `openarmx_gripper_description`, `robot_state_publisher`, `xacro`, `rviz2`; test `ament_cmake_pytest`
- **Installed Script**: `lib/openarmx_integrated_description/static_joint_state_publisher.py`

```text
openarmx_integrated_description/
├── CMakeLists.txt
├── LICENSE
├── package.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── config/body/openarmx/
│   ├── inertials.yaml          # openarmx_body_link0 mass (13.89 kg) & inertia (1.653, 1.653, 0.051)
│   ├── kinematics.yaml         # Base mount kinematics
│   └── kinematics_link.yaml    # Body mesh origin offset
├── launch/
│   ├── display_module.launch.py
│   └── display_openarmx.launch.py
├── meshes/body/openarmx/
│   ├── collision/              # body_link0_symp.stl (scaled 0.001)
│   └── visual/                 # body_link0.dae (scaled 1.0), body_link0.STL
├── rviz/
│   ├── bimanual.rviz
│   └── module_display.rviz
├── scripts/
│   └── static_joint_state_publisher.py
├── test/
│   └── test_modular_descriptions.py
└── urdf/
    ├── assemblies/
    │   ├── bimanual.urdf.xacro        # <robot name="openarmx_bimanual">
    │   └── humanoid_stub.urdf.xacro   # <robot name="openarmx_humanoid">
    ├── modules/
    │   ├── body_macro.xacro               # openarmx_body_module macro
    │   └── _parts/openarmx_body_macro.xacro
    └── robot/
        └── openarmx.urdf.xacro        # <robot name="openarmx"> (unified bimanual/single-arm)
```

---

## 2. Body Module (`openarmx_body_module`)

Defined in `urdf/modules/body_macro.xacro`. With default `no_prefix=false`, computes `prefix = 'openarmx_body_'`.

| Parameter | Default | Description |
| --- | --- | --- |
| `body_type` / `body_prefix` / `no_prefix` | `'openarmx'` / `''` / `false` | Subdirectory selector and link/joint prefix controls |
| `description_pkg` | `'openarmx_integrated_description'` | Package resolving `package://` body meshes |
| `connected_to` / `create_parent_link` | `'world'` / `true` | Root parent frame and optional empty `<link>` creation |
| `xyz` / `rpy` | `'0 0 0'` / `'0 0 0'` | Root mount transform to `openarmx_body_link0` |
| `left_mount_xyz` / `left_mount_rpy` | `'0.0 0.031 0.735'` / `'-1.5708 0 0'` | Left shoulder flange transform (`openarmx_body_left_mount`) |
| `right_mount_xyz` / `right_mount_rpy` | `'0.0 -0.031 0.735'` / `'1.5708 0 0'` | Right shoulder flange transform (`openarmx_body_right_mount`) |
| `inertials`, `kinematics`, `kinematics_link` | *(required)* | Loaded YAML dictionaries from `config/body/openarmx/` |

**Exported Links & Fixed Joints**:
- `openarmx_body_link0` (mass `13.89 kg`, `ixx=1.653`, `iyy=1.653`, `izz=0.051`; visual `body_link0.dae` at scale `1.0`, collision `body_link0_symp.stl` at scale `0.001`)
- `openarmx_body_left_mount` (`openarmx_body_left_mount_joint`), `openarmx_body_right_mount` (`openarmx_body_right_mount_joint`), `openarmx_body_${connected_to}_joint`

---

## 3. System Assembly Entrypoints & Complete Xacro Arguments

### 3.1 `urdf/assemblies/bimanual.urdf.xacro` (`<robot name="openarmx_bimanual">`)

Composes `openarmx_body_module`, optional left/right `openarmx_arm_module` (attached to `openarmx_body_link0`), optional left/right `openarmx_gripper_module` (attached to `openarmx_{side}_link7`), and up to 4 independent `<ros2_control>` hardware blocks:

| Argument Group | Parameters & Defaults |
| --- | --- |
| Assembly toggles | `enable_left_arm="true"`, `enable_right_arm="true"`, `left_ee_type="openarmx_hand"`, `right_ee_type="openarmx_hand"` |
| Base / Torso | `arm_type="openarmx"`, `body_type="openarmx"`, `parent="world"`, `create_parent_link="true"`, `xyz="0 0 0"`, `rpy="0 0 0"`, `lower_body_slot="none"` (`"humanoid_stub"` creates `pelvis_upper_mount`) |
| Shoulder mounts | `left_arm_base_xyz="0.0 0.031 0.735"`, `left_arm_base_rpy="-1.5708 0 0"`, `right_arm_base_xyz="0.0 -0.031 0.735"`, `right_arm_base_rpy="1.5708 0 0"` |
| End-effector offsets | `xyz_ee="0 0 0.115"`, `rpy_ee="0 0 0"`, `tcp_xyz="0 0 0.08"`, `tcp_rpy="0 0 0"` |
| `ros2_control` & CAN | `ros2_control="false"`, `use_fake_hardware="false"`, `fake_sensor_commands="false"`, `can_fd="false"`, `node_namespace=""`, `left_can_interface="can1"`, `right_can_interface="can0"` |
| Arm control modes | `left_control_mode="mit"`, `right_control_mode="mit"`, `csp_speed_limit="0.5"`, `speed_mode_limit="0.5"`, `speed_velocity_law="0"`, `speed_kout="20.0"`, `speed_acceleration="10.0"` |
| Gripper control & transport | `gripper_control_mode="mit"`, `left_gripper_control_mode=""`, `right_gripper_control_mode=""`, `gripper_csp_speed_limit="1.0"`, `left_gripper_transport="shared_can"`, `right_gripper_transport="shared_can"`, `left_gripper_can_interface="$(arg left_can_interface)"`, `right_gripper_can_interface="$(arg right_can_interface)"`, `gripper_bus_divider="5"`, `left_gripper_bus_divider="$(arg gripper_bus_divider)"`, `right_gripper_bus_divider="$(arg gripper_bus_divider)"` |

**Hard Safety Invariant**: Gripper `control_mode` always resolves to `'mit'` by default and only switches to `'csp'` if explicitly passed via `gripper_control_mode` or `{side}_gripper_control_mode`; it **never** inherits `left_control_mode` / `right_control_mode`.

### 3.2 `urdf/assemblies/humanoid_stub.urdf.xacro` (`<robot name="openarmx_humanoid">`)

Declares `<link name="$(arg lower_body_mount)" />` (default `lower_body_mount="pelvis_upper_mount"`, `parent="$(arg lower_body_mount)"`, `create_parent_link="false"`, `xyz="0 0 0"`, `rpy="0 0 0"`) and includes `bimanual.urdf.xacro`.

### 3.3 `urdf/robot/openarmx.urdf.xacro` (`<robot name="openarmx">`)

Unified entrypoint used by `openarmx_bringup` and `display_openarmx.launch.py`. In addition to all `bimanual.urdf.xacro` arguments, accepts:
- `bimanual="false"` (default `false` in this file; `openarmx_bringup` passes `bimanual:=true` for dual-arm stacks), `hand="true"`, `ee_type="openarmx_hand"`, `no_prefix="false"`, `arm_prefix=""`, `left_arm_prefix="left_"`, `right_arm_prefix="right_"`, `special_connection=""`
- Package overrides: `description_pkg`, `arm_description_pkg`, `gripper_description_pkg`
- Single-arm / per-side shortcuts: `can_interface="can0"`, `control_mode="mit"`, `gripper_transport="shared_can"`, `left_ros2_control=""`, `right_ros2_control=""`
- Note: Both `bimanual:=true` and `bimanual:=false` pass `kinematics_offset="${arm_kinematics_offset}"` to `openarmx_arm_module`.

---

## 4. Launch Files & Helper Script

### 4.1 `launch/display_openarmx.launch.py`

| Argument | Default | Description |
| --- | --- | --- |
| `arm_type` | *(required)* | Robot model selector (`openarmx`) |
| `ee_type` | `"openarmx_hand"` | End-effector type (`openarmx_hand` or `none`) |
| `bimanual` | `"true"` | Dual-arm (`rviz/bimanual.rviz`) vs single-arm (`rviz/module_display.rviz`) |
| `hand` | `"true"` | Include J8 gripper links and joints |

Launches `robot_state_publisher`, `static_joint_state_publisher.py`, and `rviz2`.

### 4.2 `scripts/static_joint_state_publisher.py`

Publishes zero joint positions at `30 Hz` on `/joint_states` (`openarmx_{left,right}_joint1..7`, plus `finger_joint1` when `hand:=true`; or `openarmx_joint1..7` when `bimanual:=false`). Monitors `/joint_states` publisher count and automatically stops publishing whenever another publisher (e.g., `joint_state_broadcaster`) connects.

### 4.3 `launch/display_module.launch.py`

| Argument | Default | Description |
| --- | --- | --- |
| `module` | `"bimanual"` | `left_arm`, `right_arm`, `left_gripper`, `right_gripper`, or `bimanual` |
| `enable_left_arm` / `enable_right_arm` | `"true"` / `"true"` | Passed when `module:=bimanual` |
| `left_ee_type` / `right_ee_type` | `"openarmx_hand"` | Passed when `module:=bimanual` |
| `launch_rviz` | `"true"` | Launch RViz2 with `rviz/module_display.rviz` |

Launches `robot_state_publisher`, `joint_state_publisher_gui`, and optionally `rviz2` (always with `ros2_control="false"`).

---

## 5. Build & Automated Regression Tests (`test/test_modular_descriptions.py`)

```bash
colcon build --packages-select openarmx_arm_description openarmx_gripper_description openarmx_integrated_description \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarmx_integrated_description --output-on-failure
```

| Test Function | Cases | Coverage |
| --- | :---: | --- |
| `test_arm_description_standalone_strict_isolation` | 2 (`left`, `right`) | Verifies `link0..7`, `link7_pico`, `joint1..7`, zero gripper/body/opposite-side leakage, mesh existence, and single `openarmx_hardware/ArmHardware` block |
| `test_gripper_description_standalone_strict_isolation` | 2 (`left`, `right`) | Verifies `hand`, `hand_tcp`, `gripper_{back,front}_center`, `finger_joint1/2`, `motor8.{dae,stl}`, zero arm/body leakage, and single `openarmx_hardware/GripperHardware` (`mit`) block |
| `test_integrated_bimanual_composition_and_mesh_ownership` | 1 | Verifies 3-package mesh composition and 4 `<ros2_control>` blocks (2 `ArmHardware` in `csp` + 2 `GripperHardware` strictly in `mit`) |
| `test_integrated_bare_arms_and_heterogeneous_and_humanoid` | 1 | Verifies bare bimanual, heterogeneous (`none` + `openarmx_hand`), `humanoid_stub` (`pelvis_upper_mount`), and bare single-arm expansion |
| `test_moveit_urdf_xacro_and_pinocchio_rnea` | 1 | Verifies MoveIt2 bimanual Xacro expansion and Pinocchio `pin.rnea` finite gravity torques at neutral & bent poses |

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
