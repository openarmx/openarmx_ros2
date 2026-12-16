# openarmx_gripper_description 技术详解

[English Reference](REFERENCE.md) | 简体中文 | [功能概览](README_CN.md)

**版本**：`V6.1`

---

## 一、包信息与目录结构

- **功能包名**：`openarmx_gripper_description`（`V6.1`，`CC-BY-NC-SA-4.0`）
- **运行依赖**：`xacro`、`robot_state_publisher`、`rviz2`（`display_gripper.launch.py` 另使用 `joint_state_publisher_gui`）
- **执行器**：J8 **OB00**（`motor_id = 8`，峰值力矩 14 Nm）

```text
openarmx_gripper_description/
├── CMakeLists.txt
├── LICENSE
├── package.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── config/hand/openarmx_hand/
│   ├── inertials.yaml          # 夹爪本体与手指惯性参数
│   ├── kinematics_link.yaml    # 夹爪网格原点偏移（0 0 -0.6585 m）
│   ├── joint_limits.yaml       # 占位文件（0 字节，手指限位定义于 gripper_macro.xacro）
│   └── kinematics.yaml         # 占位文件（0 字节）
├── launch/
│   └── display_gripper.launch.py
├── meshes/ee/openarmx_hand/
│   ├── collision/              # 3 个碰撞 STL：finger.stl, hand.stl, motor8.stl
│   └── visual/                 # 4 个视觉网格：finger.dae, finger.stl, hand.dae, motor8.dae
├── rviz/
│   └── gripper_display.rviz
└── urdf/
    ├── modules/
    │   ├── gripper_macro.xacro              # 对外导出 openarmx_gripper_module 宏
    │   └── _parts/openarmx_hand_macro.xacro # 惯性与网格辅助宏
    ├── ros2_control/
    │   └── gripper.ros2_control.xacro       # openarmx_gripper_ros2_control 宏
    └── standalone/
        ├── left_gripper.urdf.xacro          # 独立左夹爪入口（<robot name="openarmx_left_gripper">）
        └── right_gripper.urdf.xacro         # 独立右夹爪入口（<robot name="openarmx_right_gripper">）
```

---

## 二、Xacro 宏定义（`openarmx_gripper_module`）

定义于 `urdf/modules/gripper_macro.xacro`，前缀计算规则：`ee_prefix = '' if arm_type == '' else 'openarmx_' + arm_prefix`。

| 参数名 | 默认值 | 说明 |
| --- | --- | --- |
| `connected_to` | `'world'` | 父连杆名（整机装配中通常挂载至 `openarmx_{side}_link7`） |
| `create_parent_link` | `false` | 为 `true` 时创建空父连杆 `<link name="${connected_to}"/>` |
| `arm_type` / `arm_prefix` | `'openarmx'` / `''` | 命名前缀（`'left_'`、`'right_'` 或 `''`） |
| `ee_type` | `'openarmx_hand'` | `meshes/ee/` 下的子目录名 |
| `ee_inertials`、`ee_kinematics_link` | *（必填）* | 加载的 YAML 参数字典 |
| `xyz_ee` / `rpy_ee` | `'0 0 0.115'` / `'0 0 0'` | `${connected_to}` 到 `${ee_prefix}hand` 的安装变换（独立入口默认 `xyz_ee="0 0 0.0565"`） |
| `tcp_xyz` / `tcp_rpy` | `'0 0 0.08'` / `'0 0 0'` | `${ee_prefix}hand` 到 `${ee_prefix}hand_tcp` 的变换 |
| `description_pkg` | `'openarmx_gripper_description'` | 解析 `package://` 网格路径的功能包名 |

### 2.1 导出的连杆、关节与行程限位

记 `E = ${ee_prefix}`（如 `openarmx_left_`、`openarmx_right_`）：

| 关节名 | 类型 | 父连杆 → 子连杆 | `xyz`（m） | `rpy`（rad） | 运动轴与限位 |
| --- | --- | --- | --- | --- | --- |
| `${arm_prefix}openarmx_hand_joint` | `fixed` | `${connected_to}` → `${E}hand` | `${xyz_ee}` | `${rpy_ee}` | — *（注意固定前缀命名格式为 `${arm_prefix}openarmx_hand_joint`）* |
| `${E}hand_tcp_joint` | `fixed` | `${E}hand` → `${E}hand_tcp` | `${tcp_xyz}` | `${tcp_rpy}` | — |
| `${E}gripper_back_center_joint` | `fixed` | `${E}hand` → `${E}gripper_back_center` | `0 0 0.025` | `0 3.1416 4.7124` | — |
| `${E}gripper_front_center_joint` | `fixed` | `${E}hand` → `${E}gripper_front_center` | `0 0 0.085` | `0 3.1416 4.7124` | — |
| `${E}finger_joint1` | `prismatic` | `${E}hand` → `${E}right_finger` | `0 -0.006 0.015` | `0 0 0` | 轴 `0 -1 0`；行程 `[0.0, 0.044]` m，速度 `10.0` m/s，力 `333` N |
| `${E}finger_joint2` | `prismatic` | `${E}hand` → `${E}left_finger` | `0 0.006 0.015` | `0 0 0` | 轴 `0 1 0`；行程 `[0.0, 0.044]` m，`<mimic joint="${E}finger_joint1"/>` |

- `${E}hand` 同时包含 `hand.dae`/`hand.stl`（`scale="0.001 0.001 0.001"`，偏移 `0 0 -0.6585` m）与 `motor8.dae`/`motor8.stl`（`scale="1.0 1.0 1.0"`，原点 `0 0 0`）。
- `${E}left_finger` 使用 `scale="0.001 0.001 0.001"`，`${E}right_finger` 使用 Y 轴镜像 `scale="0.001 -0.001 0.001"`。

---

## 三、`ros2_control` 硬件宏（`openarmx_gripper_ros2_control`）

定义于 `urdf/ros2_control/gripper.ros2_control.xacro`，默认组件名 `openarmx_${arm_prefix}gripper_hardware_interface`（`type="system"`）。

| 参数名 | 默认值 | 说明 |
| --- | --- | --- |
| `arm_prefix` / `component_name` | `''` / `''` | 侧别前缀与自定义组件名 |
| `transport` | `'shared_can'` | `'shared_can'`（复用机械臂 CAN 总线）或 `'standalone_can'`（独立打开 CAN 通道） |
| `can_interface` / `motor_id` / `can_fd` | `'can1'` / `'8'` / `false` | SocketCAN 网卡、J8 OB00 电机 ID 与 CAN-FD 标志 |
| `bus_divider` | `'5'` | 250 Hz 主循环分频系数（`250 / 5 = 50 Hz`） |
| `control_mode` | `'mit'` | 控制模式：默认 `'mit'`，可显式指定 `'csp'` |
| `csp_speed_limit` | `'1.0'` | CSP 模式速度上限（rad/s） |
| `use_fake_hardware` / `fake_sensor_commands` | `false` / `false` | `true` 时使用 `fake_components/GenericSystem`（`state_following_offset=0.0`） |
| `hardware_plugin` | `'openarmx_hardware/GripperHardware'` | 真机硬件系统插件类名 |
| `node_namespace` | `''` | 可选硬件参数节点命名空间（非空时输出） |

**接口声明（仅声明主动关节 `openarmx_${arm_prefix}finger_joint1`，不包含随动 `finger_joint2`）**：
- **命令接口**：`position`、`velocity`、`effort`（不含 `kp`/`kd`）
- **状态接口**：`position`、`velocity`、`effort`（初始值均为 `0.0`）

---

## 四、独立入口、启动脚本与验证

- **`urdf/standalone/left_gripper.urdf.xacro`**（`arm_prefix="left_"`、`can_interface="can1"`、`transport="standalone_can"`、`xyz_ee="0 0 0.0565"`）与 **`right_gripper.urdf.xacro`**（`arm_prefix="right_"`、`can_interface="can0"`）。
- **`launch/display_gripper.launch.py`**：参数 `gripper`（`left_gripper` | `right_gripper`，默认 `left_gripper`）与 `launch_rviz`（默认 `true`），启动 `robot_state_publisher`、`joint_state_publisher_gui` 与 RViz2（`rviz/gripper_display.rviz`）。

```bash
colcon build --packages-select openarmx_gripper_description --parallel-workers 2 --event-handlers status-
```

严格资源隔离与 `motor8` 网格归属由 `openarmx_integrated_description/test/test_modular_descriptions.py` 中的 `test_gripper_description_standalone_strict_isolation` 自动校验。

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
