# openarmx_controller/third_party 技术详解

[English Reference](REFERENCE.md) | 简体中文 | [功能概览](README_CN.md)

**版本**：`V6.1`

---

## 一、目录结构与包元信息

```text
openarmx_controller/third_party/
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── kinematics_interface/
│   ├── CMakeLists.txt
│   ├── package.xml                              # v0.4.3, Apache-2.0
│   ├── include/kinematics_interface/
│   │   └── kinematics_interface.hpp             # 抽象基类与 std::vector 封装
│   └── src/kinematics_interface.cpp
├── kinematics_interface_kdl/
│   ├── CMakeLists.txt
│   ├── package.xml                              # v0.4.3, Apache-2.0
│   ├── kinematics_interface_kdl.xml             # pluginlib 插件描述文件
│   ├── include/kinematics_interface_kdl/
│   │   └── kinematics_interface_kdl.hpp
│   ├── src/kinematics_interface_kdl.cpp
│   └── test/test_kinematics_interface_kdl.cpp   # GMock 单元测试
└── kinematics_interface_pinocchio/
    ├── CMakeLists.txt
    ├── LICENSE
    ├── package.xml                              # v0.0.1, Apache-2.0
    ├── kinematics_interface_pinocchio.xml       # pluginlib 插件描述文件
    ├── include/kinematics_interface_pinocchio/
    │   └── kinematics_interface_pinocchio.hpp
    ├── src/kinematics_interface_pinocchio.cpp
    └── test/test_kinematics_interface_pinocchio.cpp  # GMock 单元测试
```

---

## 二、抽象基类：`kinematics_interface`

定义于 `kinematics_interface/include/kinematics_interface/kinematics_interface.hpp`（命名空间 `kinematics_interface`，导出动态库 `libkinematics_interface.so`，C++17）。

### 2.1 纯虚接口方法

| 方法名 | 签名与功能说明 |
| --- | --- |
| `initialize` | `bool initialize(std::shared_ptr<rclcpp::node_interfaces::NodeParametersInterface> parameters_interface, const std::string & end_effector_name)` — 插件初始化入口，必须在调用其他查询方法前执行（ROS 2 Humble 两参数签名）。 |
| `convert_cartesian_deltas_to_joint_deltas` | `bool (const Eigen::VectorXd & joint_pos, const Eigen::Matrix<double, 6, 1> & delta_x, const std::string & link_name, Eigen::VectorXd & delta_theta)` — 通过阻尼伪逆将 `link_name` 处的笛卡尔增量 `(x, y, z, wx, wy, wz)` 映射为关节增量 `delta_theta`。 |
| `convert_joint_deltas_to_cartesian_deltas` | `bool (const Eigen::VectorXd & joint_pos, const Eigen::VectorXd & delta_theta, const std::string & link_name, Eigen::Matrix<double, 6, 1> & delta_x)` — 计算正微分映射 `delta_x = J * delta_theta`。 |
| `calculate_link_transform` | `bool (const Eigen::VectorXd & joint_pos, const std::string & link_name, Eigen::Isometry3d & transform)` — 计算 `link_name` 相对于运动链根节点的正运动学齐次变换。 |
| `calculate_jacobian` | `bool (const Eigen::VectorXd & joint_pos, const std::string & link_name, Eigen::Matrix<double, 6, Eigen::Dynamic> & jacobian)` — 计算 `link_name` 处的 `6 × N` 几何雅可比矩阵。 |

### 2.2 `std::vector<double>` 便捷重载

`kinematics_interface.cpp` 额外提供基于 `std::vector<double>` 的 4 个非虚重载函数，内部转换为 Eigen 向量后转发至上述虚函数接口。

---

## 三、两个插件后端的实现原理与对比

### 3.1 `kinematics_interface_kdl`

- **插件导出**（`kinematics_interface_kdl.xml`）：
  - 动态库：`kinematics_interface_kdl`
  - 插件类名：`kinematics_interface_kdl/KinematicsInterfaceKDL` → `kinematics_interface_kdl::KinematicsInterfaceKDL`
  - 基类：`kinematics_interface::KinematicsInterface`
- **依赖项**：`kdl_parser`、`kinematics_interface`、`pluginlib`、`tf2_eigen_kdl`、`Eigen3`。
- **初始化与单链提取**：
  1. 读取必填参数 `robot_description` 与可选阻尼参数 `alpha`（默认 `0.000005`）；
  2. 调用 `kdl_parser::treeFromString()` 解析 `KDL::Tree`，取 `root_name_ = robot_tree.getRootSegment()->first`，并提取 `root_name_ -> end_effector_name` 的**单一运动链**（`num_joints_ = chain_.getNrOfJoints()`）；
  3. 建立连杆名索引表 `link_name_map_`，并实例化 `KDL::ChainFkSolverPos_recursive` 与 `KDL::ChainJntToJacSolver`。
- **微分逆解公式**：
  $$\Delta\theta = (J^T J + \alpha I)^{-1} J^T \Delta x$$
  通过 Eigen 矩阵求逆计算。
- **根节点特例**：对 `root_name_` 调用 `calculate_link_transform()` 直接返回单位矩阵 `Eigen::Isometry3d::Identity()`。

### 3.2 `kinematics_interface_pinocchio`

- **插件导出**（`kinematics_interface_pinocchio.xml`）：
  - 动态库：`kinematics_interface_pinocchio`
  - 插件类名：`kinematics_interface_pinocchio/KinematicsInterfacePinocchio` → `kinematics_interface_pinocchio::KinematicsInterfacePinocchio`
  - 基类：`kinematics_interface::KinematicsInterface`
- **依赖项**：`kinematics_interface`、`pluginlib`、`eigen3_cmake_module`、`pinocchio`、`Eigen3`。
- **初始化与整机模型作用域**：
  1. 读取必填参数 `robot_description`、可选 `alpha`（默认 `0.000005`）以及可选 `base`；
  2. 调用 `pinocchio::urdf::buildModelFromXML(robot_description, model_, true)` 构建**完整固定基座 URDF 模型**（`num_joints_ = model_.nq`）；
  3. 若设置了 `base` 参数则以其为 `root_name_`，否则回退至 `model_.frames[0].name`（或 `"universe"`）。
- **正运动学、雅可比与 LDLT 求解**：
  - `calculate_link_transform()`：执行 `pinocchio::framesForwardKinematics(model_, *data_, q_)` 并读取 `data_->oMf[ee_frame_id]`；
  - `calculate_jacobian()`：执行 `pinocchio::computeFrameJacobian(model_, *data_, q_, ee_frame_id, jacobian_)`；
  - `convert_cartesian_deltas_to_joint_deltas()`：使用 Cholesky `LDLT` 分解求解 `(J^T J + alpha * I).ldlt().solve(J^T * delta_x)`，数值稳定性优于显式求逆。
- **本工作空间的本地增强修复**：
  1. **根坐标系初始化顺序修复**：确保先完成 `buildModelFromXML()` 再读取 `model_.frames[0]`，修复上游在空模型上读取根连杆名导致未定义行为的问题；
  2. **非有限值数值防护**：对输入 `q_`、`delta_x`、计算得到的 `jacobian_` 以及输出 `delta_theta` 增加 `allFinite()` 校验，异常时打印 `RCLCPP_ERROR` 并返回 `false`。

### 3.3 在 OpenArmX 中的选型对比

| 对比维度 | `KinematicsInterfaceKDL` | `KinematicsInterfacePinocchio` |
| --- | --- | --- |
| **自由度范围（`num_joints_`）** | 单链（`root -> tip`），即使在双臂 URDF 上单臂也精确为 **7 自由度** | 整机 URDF 模型（`model_.nq`），包含 `robot_description` 中的全部活动关节 |
| **线性方程求解方式** | 显式矩阵求逆 `(J^T J + alpha*I).inverse()` | Cholesky `LDLT` 分解求解（`normal_matrix.ldlt().solve(...)`） |
| **读取参数** | `robot_description`、`alpha` | `robot_description`、`alpha`、可选 `base` |
| **OpenArmX 推荐用途** | 双臂与单臂 URDF 下 `openarmx_cartesian_trajectory_controller` 的**默认后端** | 单链 URDF 或自定义整机 Pinocchio 运动学调用方 |

> **说明**：`openarmx_cartesian_controller` 与 `openarmx_forward_controller` 均通过各自的零堆分配 Pinocchio 封装（`KinematicsDynamics` / `openarmx_control_core::Dynamics`）直接链接 Pinocchio，不经过 `pluginlib`。本 `third_party/` 目录主要服务于 `openarmx_cartesian_trajectory_controller` 及外部基于 `kinematics_interface` 的二次开发插件。

---

## 四、C++ 插件加载示例（`pluginlib`）

```cpp
#include <pluginlib/class_loader.hpp>
#include <kinematics_interface/kinematics_interface.hpp>

pluginlib::ClassLoader<kinematics_interface::KinematicsInterface> loader(
    "kinematics_interface", "kinematics_interface::KinematicsInterface");

auto kin = loader.createSharedInstance("kinematics_interface_kdl/KinematicsInterfaceKDL");
if (!kin->initialize(node->get_node_parameters_interface(), "openarmx_right_link7_pico")) {
  // 处理缺少 robot_description 或无效末端连杆名
}

Eigen::Isometry3d pose;
kin->calculate_link_transform(q_arm7, "openarmx_right_link7_pico", pose);

Eigen::VectorXd dq(7);
kin->convert_cartesian_deltas_to_joint_deltas(q_arm7, delta_x, "openarmx_right_link7_pico", dq);
```

---

## 五、编译与单元测试

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select kinematics_interface kinematics_interface_kdl kinematics_interface_pinocchio \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON

ctest --test-dir build/kinematics_interface_kdl --output-on-failure
ctest --test-dir build/kinematics_interface_pinocchio --output-on-failure
```

| CTest 目标 | 测试文件 | 覆盖内容 |
| --- | --- | --- |
| `test_kinematics_interface_kdl` | `kinematics_interface_kdl/test/test_kinematics_interface_kdl.cpp` | KDL 插件加载、FK、雅可比、微分逆解及非法连杆/维度报错 |
| `test_kinematics_interface_pinocchio` | `kinematics_interface_pinocchio/test/test_kinematics_interface_pinocchio.cpp` | Pinocchio 插件加载、FK、坐标系雅可比、LDLT 微分逆解及异常处理 |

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
