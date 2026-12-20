# openarmx_arm_description 技术详解

[English Reference](REFERENCE.md) | 简体中文 | [功能概览](README_CN.md)

**版本**：`V6.1`

---

## 一、包信息与目录结构

- **功能包名**：`openarmx_arm_description`（`V6.1`，`CC-BY-NC-SA-4.0`）
- **运行依赖**：`xacro`、`robot_state_publisher`、`rviz2`（`display_arm.launch.py` 另使用 `joint_state_publisher_gui`）
- **关节电机配置**：J1–J2 **OB04**（峰值 120 Nm）、J3–J4 **OB03**（峰值 60 Nm）、J5–J7 **OB00**（峰值 14 Nm）

```text
openarmx_arm_description/
├── CMakeLists.txt
├── LICENSE
├── package.xml
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── config/arm/openarmx/
│   ├── inertials.yaml          # 各连杆质量、质心坐标与 3×3 惯性张量
│   ├── joint_limits.yaml       # 基础关节位置、速度与力矩上限
│   ├── kinematics.yaml         # 关节间 xyz/rpy 坐标变换
│   ├── kinematics_link.yaml    # 连杆视觉与碰撞网格原点偏移
│   └── kinematics_offset.yaml  # J2 镜像横滚偏置（±π/2）
├── launch/
│   └── display_arm.launch.py
├── meshes/arm/openarmx/
│   ├── collision/              # 8 个简化碰撞网格（link0..7_symp.stl）
│   └── visual/                 # 16 个视觉网格（link0..7.dae + link0..7.stl）
├── rviz/
│   └── arm_display.rviz
└── urdf/
    ├── modules/
    │   ├── arm_macro.xacro             # 对外导出 openarmx_arm_module 宏
    │   └── _parts/openarmx_macro.xacro # 限位/运动学/惯性辅助宏
    ├── ros2_control/
    │   └── arm.ros2_control.xacro      # openarmx_arm_only_ros2_control 宏
    └── standalone/
        ├── left_arm.urdf.xacro         # 独立左臂入口（<robot name="openarmx_left_arm">）
        └── right_arm.urdf.xacro        # 独立右臂入口（<robot name="openarmx_right_arm">）
```

---

## 二、Xacro 宏定义与运动链坐标系

### 2.1 `openarmx_arm_module`（`urdf/modules/arm_macro.xacro`）

| 参数名 | 默认值 | 说明 |
| --- | --- | --- |
| `arm_type` | `'openarmx'` | `config/arm/` 与 `meshes/arm/` 子目录名称 |
| `arm_prefix` | `''` | 侧别前缀（`'left_'`、`'right_'` 或 `''`） |
| `no_prefix` | `false` | `true` 时前缀为空；否则为 `'openarmx_' + arm_prefix` |
| `description_pkg` | `'openarmx_arm_description'` | 解析 `package://` 网格路径的功能包名 |
| `connected_to` | `'world'` | 父连杆名称（为空时不生成固定安装关节） |
| `create_parent_link` | `false` | 为 `true` 时自动创建空父连杆 `<link name="${connected_to}"/>` |
| `xyz` / `rpy` | `'0 0 0'` / `'0 0 0'` | `${connected_to}` 到 `${prefix}link0` 的安装位姿 |
| `joint_limits`、`inertials`、`kinematics`、`kinematics_link` | *（必填）* | 加载的 YAML 参数字典 |
| `kinematics_offset` | `none` | 可选 J2 姿态偏置 YAML |

**镜像与偏置规则**：
- `arm_prefix == 'right_'` 时 `reflect = 1`，其余情况（`'left_'` 与 `''`）`reflect = -1`；
- 视觉与碰撞网格按 `1.0 ${1.0*reflect} 1.0` 缩放，惯性质心 Y 分量按 `${reflect * I.origin.y}` 镜像；`link4` 因非对称结构显式固定 `reflect="1"`；
- `limit_offset_joint2`：右臂 `+π/2`、左臂 `-π/2`、无前缀单臂 `0`；
- `joint1` 限位按左右镜像：`left_` 使用 `reflect = -1`（`[-3.344396, 1.25]` rad），`right_` 与无前缀单臂使用 `reflect = +1`（`[-1.25, 3.344396]` rad）。

### 2.2 导出的连杆、关节与运动链参数

记 `P = ${prefix}`（如 `openarmx_left_`、`openarmx_right_`、`openarmx_` 或 `''`）：

| 关节名 | 类型 | 父连杆 → 子连杆 | `xyz`（m） | `rpy`（rad） | 旋转轴 |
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

## 三、展开后实际生效的 URDF 关节限位

`openarmx-limits` 按 `raw_lo = lower * reflect + offset`、`raw_hi = upper * reflect + offset` 计算并排序为 `[min, max]`：

| 关节 | 电机型号 | 右臂（`right_`, `reflect=+1`） | 左臂（`left_`, `reflect=-1`） | 无前缀单臂（`''`, `reflect=-1`） | 最大速度 | 峰值力矩 |
| --- | --- | --- | --- | --- | ---: | ---: |
| `joint1` | OB04 | `[-1.25, 3.344396]` rad | `[-3.344396, 1.25]` rad | `[-1.25, 3.344396]` rad | `10.47` rad/s | `120` Nm |
| `joint2` | OB04 | `[-0.017453, 3.176499]` rad | `[-3.176499, 0.017453]` rad | `[-1.605703, 1.588250]` rad | `10.47` rad/s | `120` Nm |
| `joint3` | OB03 | `[-1.57, 1.57]` rad | `[-1.57, 1.57]` rad | `[-1.57, 1.57]` rad | `10.47` rad/s | `60` Nm |
| `joint4` | OB03 | `[0.0, 1.8]` rad | `[0.0, 1.8]` rad | `[0.0, 1.8]` rad | `10.47` rad/s | `60` Nm |
| `joint5` | OB00 | `[-1.50, 1.50]` rad | `[-1.50, 1.50]` rad | `[-1.50, 1.50]` rad | `10.47` rad/s | `14` Nm |
| `joint6` | OB00 | `[-0.75, 0.75]` rad | `[-0.75, 0.75]` rad | `[-0.75, 0.75]` rad | `10.47` rad/s | `14` Nm |
| `joint7` | OB00 | `[-1.40, 1.40]` rad | `[-1.40, 1.40]` rad | `[-1.40, 1.40]` rad | `10.47` rad/s | `14` Nm |

---

## 四、`ros2_control` 硬件宏（`openarmx_arm_only_ros2_control`）

定义于 `urdf/ros2_control/arm.ros2_control.xacro`，默认组件名 `openarmx_${arm_prefix}arm_hardware_interface`（`type="system"`）。

| 参数名 | 默认值 | 说明 |
| --- | --- | --- |
| `arm_type` / `arm_prefix` / `component_name` | `'openarmx'` / `''` / `''` | 硬件类型标识、关节前缀、自定义组件名 |
| `use_fake_hardware` / `fake_sensor_commands` | `false` / `false` | 为 `true` 时切换为 `fake_components/GenericSystem`（`state_following_offset=0.0`） |
| `hardware_plugin` | `'openarmx_hardware/ArmHardware'` | 真机硬件系统插件类名 |
| `can_interface` / `can_fd` | `'can1'` / `false` | SocketCAN 网卡与 CAN-FD 开关 |
| `control_mode` | `'mit'` | 硬件控制模式（`mit`、`csp`、`speed`） |
| `csp_speed_limit` / `speed_mode_limit` | `0.5` / `0.5` | CSP / Speed 模式速度上限（rad/s） |
| `speed_velocity_law` / `speed_kout` / `speed_acceleration` | `0` / `20.0` / `10.0` | Speed 模式控制律、外环增益与加速度上限 |
| `node_namespace` | `''` | 可选硬件参数节点命名空间（非空时输出） |

**单臂 7 轴接口声明（`openarmx_${arm_prefix}joint1..7`）**：
- **命令接口**：`position`、`velocity`、`effort`、`kp`、`kd`（每轴 5 个，共 35 个）
- **状态接口**：`position`、`velocity`、`effort`（初始值均为 `0.0`）

---

## 五、独立入口与启动脚本

- **`urdf/standalone/left_arm.urdf.xacro`**（默认 `arm_prefix="left_"`、`can_interface="can1"`）与 **`right_arm.urdf.xacro`**（默认 `arm_prefix="right_"`、`can_interface="can0"`）：开放 `arm_type`、`arm_prefix`、`no_prefix`、`parent`、`xyz`、`rpy`、`ros2_control` 及 `arm.ros2_control.xacro` 全部参数。
- **`launch/display_arm.launch.py`**：支持 `arm`（`left_arm` | `right_arm`，默认 `left_arm`）与 `launch_rviz`（默认 `true`），以 `ros2_control="false"` 启动 `robot_state_publisher`、`joint_state_publisher_gui` 与 RViz2（`rviz/arm_display.rviz`）。

---

## 六、编译与验证

```bash
colcon build --packages-select openarmx_arm_description --parallel-workers 2 --event-handlers status-
```

独立性、零跨包泄露与网格存在性验证由 `openarmx_integrated_description/test/test_modular_descriptions.py` 中的 `test_arm_description_standalone_strict_isolation` 自动覆盖。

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
