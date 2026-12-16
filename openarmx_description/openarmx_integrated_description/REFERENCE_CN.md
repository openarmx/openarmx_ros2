# openarmx_integrated_description 技术详解

[English Reference](REFERENCE.md) | 简体中文 | [功能概览](README_CN.md)

**版本**：`V6.1`

---

## 一、包信息与目录结构

- **功能包名**：`openarmx_integrated_description`（`V6.1`，`CC-BY-NC-SA-4.0`）
- **依赖项**：`rclpy`、`sensor_msgs`；运行依赖 `openarmx_arm_description`、`openarmx_gripper_description`、`robot_state_publisher`、`xacro`、`rviz2`；测试依赖 `ament_cmake_pytest`
- **安装脚本**：`lib/openarmx_integrated_description/static_joint_state_publisher.py`

```text
openarmx_integrated_description/
├── CMakeLists.txt
├── LICENSE
├── package.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── config/body/openarmx/
│   ├── inertials.yaml          # openarmx_body_link0 质量（13.89 kg）与惯性张量（1.653, 1.653, 0.051）
│   ├── kinematics.yaml         # 躯干基座安装变换
│   └── kinematics_link.yaml    # 躯干网格原点偏移
├── launch/
│   ├── display_module.launch.py
│   └── display_openarmx.launch.py
├── meshes/body/openarmx/
│   ├── collision/              # body_link0_symp.stl（缩放 0.001）
│   └── visual/                 # body_link0.dae（缩放 1.0）、body_link0.STL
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
    │   ├── body_macro.xacro               # openarmx_body_module 宏
    │   └── _parts/openarmx_body_macro.xacro
    └── robot/
        └── openarmx.urdf.xacro        # <robot name="openarmx">（统一双臂/单臂入口）
```

---

## 二、躯干模块（`openarmx_body_module`）

定义于 `urdf/modules/body_macro.xacro`。默认 `no_prefix=false` 时前缀为 `openarmx_body_`。

| 参数名 | 默认值 | 说明 |
| --- | --- | --- |
| `body_type` / `body_prefix` / `no_prefix` | `'openarmx'` / `''` / `false` | 子目录与连杆前缀控制 |
| `description_pkg` | `'openarmx_integrated_description'` | 解析躯干网格的功能包名 |
| `connected_to` / `create_parent_link` | `'world'` / `true` | 根父坐标系及是否自动创建空父连杆 |
| `xyz` / `rpy` | `'0 0 0'` / `'0 0 0'` | 到 `openarmx_body_link0` 的安装位姿 |
| `left_mount_xyz` / `left_mount_rpy` | `'0.0 0.031 0.735'` / `'-1.5708 0 0'` | 左肩安装法兰（`openarmx_body_left_mount`） |
| `right_mount_xyz` / `right_mount_rpy` | `'0.0 -0.031 0.735'` / `'1.5708 0 0'` | 右肩安装法兰（`openarmx_body_right_mount`） |
| `inertials`、`kinematics`、`kinematics_link` | *（必填）* | 从 `config/body/openarmx/` 加载的 YAML 字典 |

**导出的连杆与固定关节**：
- `openarmx_body_link0`（质量 `13.89 kg`，`ixx=1.653`、`iyy=1.653`、`izz=0.051`；视觉 `body_link0.dae` 缩放 `1.0`，碰撞 `body_link0_symp.stl` 缩放 `0.001`）
- `openarmx_body_left_mount`（`openarmx_body_left_mount_joint`）、`openarmx_body_right_mount`（`openarmx_body_right_mount_joint`）、`openarmx_body_${connected_to}_joint`

---

## 三、整机装配入口与完整 Xacro 参数

### 3.1 `urdf/assemblies/bimanual.urdf.xacro`（`<robot name="openarmx_bimanual">`）

组合 `openarmx_body_module`、可选左右 `openarmx_arm_module`（直接挂载于 `openarmx_body_link0`）、可选左右 `openarmx_gripper_module`（挂载于 `openarmx_{side}_link7`）以及最多 4 个独立 `<ros2_control>` 硬件块：

| 参数分组 | 参数名与默认值 |
| --- | --- |
| 装配开关 | `enable_left_arm="true"`、`enable_right_arm="true"`、`left_ee_type="openarmx_hand"`、`right_ee_type="openarmx_hand"` |
| 基座与躯干 | `arm_type="openarmx"`、`body_type="openarmx"`、`parent="world"`、`create_parent_link="true"`、`xyz="0 0 0"`、`rpy="0 0 0"`、`lower_body_slot="none"`（设为 `"humanoid_stub"` 时创建 `pelvis_upper_mount`） |
| 左右肩安装位姿 | `left_arm_base_xyz="0.0 0.031 0.735"`、`left_arm_base_rpy="-1.5708 0 0"`、`right_arm_base_xyz="0.0 -0.031 0.735"`、`right_arm_base_rpy="1.5708 0 0"` |
| 末端偏移 | `xyz_ee="0 0 0.115"`、`rpy_ee="0 0 0"`、`tcp_xyz="0 0 0.08"`、`tcp_rpy="0 0 0"` |
| `ros2_control` 与 CAN | `ros2_control="false"`、`use_fake_hardware="false"`、`fake_sensor_commands="false"`、`can_fd="false"`、`node_namespace=""`、`left_can_interface="can1"`、`right_can_interface="can0"` |
| 手臂控制模式 | `left_control_mode="mit"`、`right_control_mode="mit"`、`csp_speed_limit="0.5"`、`speed_mode_limit="0.5"`、`speed_velocity_law="0"`、`speed_kout="20.0"`、`speed_acceleration="10.0"` |
| 夹爪控制与传输 | `gripper_control_mode="mit"`、`left_gripper_control_mode=""`、`right_gripper_control_mode=""`、`gripper_csp_speed_limit="1.0"`、`left_gripper_transport="shared_can"`、`right_gripper_transport="shared_can"`、`left_gripper_can_interface="$(arg left_can_interface)"`、`right_gripper_can_interface="$(arg right_can_interface)"`、`gripper_bus_divider="5"`、`left_gripper_bus_divider="$(arg gripper_bus_divider)"`、`right_gripper_bus_divider="$(arg gripper_bus_divider)"` |

**强制安全不变式**：J8 夹爪 `control_mode` 默认严格为 `'mit'`，仅在显式配置 `gripper_control_mode` 或 `{side}_gripper_control_mode` 时切换至 `'csp'`，**绝不隐式继承** `left_control_mode` / `right_control_mode`。

### 3.2 `urdf/assemblies/humanoid_stub.urdf.xacro`（`<robot name="openarmx_humanoid">`）

声明 `<link name="$(arg lower_body_mount)" />`（默认 `lower_body_mount="pelvis_upper_mount"`、`parent="$(arg lower_body_mount)"`、`create_parent_link="false"`、`xyz="0 0 0"`、`rpy="0 0 0"`），并包含 `bimanual.urdf.xacro`。

### 3.3 `urdf/robot/openarmx.urdf.xacro`（`<robot name="openarmx">`）

供 `openarmx_bringup` 与 `display_openarmx.launch.py` 调用的统一入口。除支持 `bimanual.urdf.xacro` 全部参数外，额外提供：
- `bimanual="false"`（本文件默认 `false`，`openarmx_bringup` 双臂栈显式传入 `true`）、`hand="true"`、`ee_type="openarmx_hand"`、`no_prefix="false"`、`arm_prefix=""`、`left_arm_prefix="left_"`、`right_arm_prefix="right_"`、`special_connection=""`
- 功能包路径覆盖：`description_pkg`、`arm_description_pkg`、`gripper_description_pkg`
- 单臂/分侧快捷参数：`can_interface="can0"`、`control_mode="mit"`、`gripper_transport="shared_can"`、`left_ros2_control=""`、`right_ros2_control=""`
- 说明：双臂与单臂模式均向 `openarmx_arm_module` 传递 `kinematics_offset="${arm_kinematics_offset}"`。

---

## 四、启动文件与辅助脚本

### 4.1 `launch/display_openarmx.launch.py`

| 启动参数 | 默认值 | 说明 |
| --- | --- | --- |
| `arm_type` | *（必填）* | 机器人模型选择（`openarmx`） |
| `ee_type` | `"openarmx_hand"` | 末端执行器类型（`openarmx_hand` 或 `none`） |
| `bimanual` | `"true"` | 双臂（`rviz/bimanual.rviz`）或单臂（`rviz/module_display.rviz`） |
| `hand` | `"true"` | 是否包含 J8 夹爪连杆与关节 |

同时启动 `robot_state_publisher`、`static_joint_state_publisher.py` 与 `rviz2`。

### 4.2 `scripts/static_joint_state_publisher.py`

以 `30 Hz` 向 `/joint_states` 发布零位关节状态（双臂 `openarmx_{left,right}_joint1..7`，开启 `hand` 时附加 `finger_joint1`；单臂 `openarmx_joint1..7`）。实时监测 `/joint_states` 发布者数量，一旦检测到其他发布者（如 `joint_state_broadcaster`）接入即自动停止发布，避免状态冲突。

### 4.3 `launch/display_module.launch.py`

| 启动参数 | 默认值 | 说明 |
| --- | --- | --- |
| `module` | `"bimanual"` | `left_arm`、`right_arm`、`left_gripper`、`right_gripper` 或 `bimanual` |
| `enable_left_arm` / `enable_right_arm` | `"true"` / `"true"` | `module:=bimanual` 时生效 |
| `left_ee_type` / `right_ee_type` | `"openarmx_hand"` | `module:=bimanual` 时生效 |
| `launch_rviz` | `"true"` | 是否启动 RViz2（`rviz/module_display.rviz`） |

以 `ros2_control="false"` 启动 `robot_state_publisher`、`joint_state_publisher_gui` 与可选 `rviz2`。

---

## 五、编译与自动化回归测试（`test/test_modular_descriptions.py`）

```bash
colcon build --packages-select openarmx_arm_description openarmx_gripper_description openarmx_integrated_description \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/openarmx_integrated_description --output-on-failure
```

| 测试函数 | 用例数 | 验证范围 |
| --- | :---: | --- |
| `test_arm_description_standalone_strict_isolation` | 2（`left`、`right`） | 验证 `link0..7`、`link7_pico`、`joint1..7`、零夹爪/躯干/对侧泄露、网格存在性及单一 `openarmx_hardware/ArmHardware` 硬件块 |
| `test_gripper_description_standalone_strict_isolation` | 2（`left`、`right`） | 验证 `hand`、`hand_tcp`、`gripper_{back,front}_center`、`finger_joint1/2`、`motor8.{dae,stl}`、零机械臂/躯干泄露及单一 `openarmx_hardware/GripperHardware`（`mit`）硬件块 |
| `test_integrated_bimanual_composition_and_mesh_ownership` | 1 | 验证三包协同网格归属与 4 个 `<ros2_control>` 硬件块（2 个 `csp` `ArmHardware` + 2 个严格 `mit` `GripperHardware`） |
| `test_integrated_bare_arms_and_heterogeneous_and_humanoid` | 1 | 验证双臂裸法兰、异构末端（`none` + `openarmx_hand`）、`humanoid_stub`（`pelvis_upper_mount`）及单臂裸法兰展开 |
| `test_moveit_urdf_xacro_and_pinocchio_rnea` | 1 | 验证 MoveIt2 双臂 Xacro 展开及 Pinocchio `pin.rnea` 在零位与弯曲姿态下的有限重力矩求解 |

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
