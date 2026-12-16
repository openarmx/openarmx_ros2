# openarmx_controller/third_party Technical Reference

English | [简体中文](REFERENCE_CN.md) | [Overview](README.md)

**Version**: `V6.1`

---

## 1. Directory Layout & Package Metadata

```text
openarmx_controller/third_party/
├── README.md / README_CN.md
├── REFERENCE.md / REFERENCE_CN.md
├── kinematics_interface/
│   ├── CMakeLists.txt
│   ├── package.xml                              # v0.4.3, Apache-2.0
│   ├── include/kinematics_interface/
│   │   └── kinematics_interface.hpp             # Abstract base class & vector wrappers
│   └── src/kinematics_interface.cpp
├── kinematics_interface_kdl/
│   ├── CMakeLists.txt
│   ├── package.xml                              # v0.4.3, Apache-2.0
│   ├── kinematics_interface_kdl.xml             # pluginlib export descriptor
│   ├── include/kinematics_interface_kdl/
│   │   └── kinematics_interface_kdl.hpp
│   ├── src/kinematics_interface_kdl.cpp
│   └── test/test_kinematics_interface_kdl.cpp   # GMock unit tests
└── kinematics_interface_pinocchio/
    ├── CMakeLists.txt
    ├── LICENSE
    ├── package.xml                              # v0.0.1, Apache-2.0
    ├── kinematics_interface_pinocchio.xml       # pluginlib export descriptor
    ├── include/kinematics_interface_pinocchio/
    │   └── kinematics_interface_pinocchio.hpp
    ├── src/kinematics_interface_pinocchio.cpp
    └── test/test_kinematics_interface_pinocchio.cpp  # GMock unit tests
```

---

## 2. Base Interface: `kinematics_interface`

Defined in `kinematics_interface/include/kinematics_interface/kinematics_interface.hpp` (`namespace kinematics_interface`, exported shared library `libkinematics_interface.so`, C++17).

### 2.1 Pure Virtual Methods

| Method | Signature / Behavior |
| --- | --- |
| `initialize` | `bool initialize(std::shared_ptr<rclcpp::node_interfaces::NodeParametersInterface> parameters_interface, const std::string & end_effector_name)` — Must be called before any kinematic query. Note this is the ROS 2 Humble 2-argument signature. |
| `convert_cartesian_deltas_to_joint_deltas` | `bool (const Eigen::VectorXd & joint_pos, const Eigen::Matrix<double, 6, 1> & delta_x, const std::string & link_name, Eigen::VectorXd & delta_theta)` — Maps Cartesian twist/delta `(x, y, z, wx, wy, wz)` at `link_name` to joint delta `delta_theta` via damped Jacobian inverse. |
| `convert_joint_deltas_to_cartesian_deltas` | `bool (const Eigen::VectorXd & joint_pos, const Eigen::VectorXd & delta_theta, const std::string & link_name, Eigen::Matrix<double, 6, 1> & delta_x)` — Computes `delta_x = J * delta_theta`. |
| `calculate_link_transform` | `bool (const Eigen::VectorXd & joint_pos, const std::string & link_name, Eigen::Isometry3d & transform)` — Computes forward kinematics homogeneous transform of `link_name` relative to chain root. |
| `calculate_jacobian` | `bool (const Eigen::VectorXd & joint_pos, const std::string & link_name, Eigen::Matrix<double, 6, Eigen::Dynamic> & jacobian)` — Computes `6 × N` geometric Jacobian at `link_name`. |

### 2.2 `std::vector<double>` Convenience Overloads

`kinematics_interface.cpp` provides non-virtual overloads of `convert_cartesian_deltas_to_joint_deltas`, `convert_joint_deltas_to_cartesian_deltas`, `calculate_link_transform`, and `calculate_jacobian` accepting `std::vector<double>` buffers and delegating to the Eigen virtual methods.

---

## 3. Plugin Implementations & Technical Comparison

### 3.1 `kinematics_interface_kdl`

- **Pluginlib Export** (`kinematics_interface_kdl.xml`):
  - Library: `kinematics_interface_kdl`
  - Class: `kinematics_interface_kdl/KinematicsInterfaceKDL` → `kinematics_interface_kdl::KinematicsInterfaceKDL`
  - Base Class: `kinematics_interface::KinematicsInterface`
- **Dependencies**: `kdl_parser`, `kinematics_interface`, `pluginlib`, `tf2_eigen_kdl`, `Eigen3`.
- **Initialization & Chain Extraction**:
  1. Reads required parameter `robot_description` and optional `alpha` (default `0.000005`).
  2. Parses URDF into `KDL::Tree` via `kdl_parser::treeFromString()`, takes `root_name_ = robot_tree.getRootSegment()->first`, and extracts the **single kinematic chain** `root_name_ -> end_effector_name` (`num_joints_ = chain_.getNrOfJoints()`).
  3. Builds `link_name_map_` for every segment in the chain, plus `KDL::ChainFkSolverPos_recursive` and `KDL::ChainJntToJacSolver`.
- **Differential IK Equation**:
  $$\Delta\theta = (J^T J + \alpha I)^{-1} J^T \Delta x$$
  computed directly via Eigen matrix inversion.
- **Root Special Case**: Querying `calculate_link_transform(..., root_name_, ...)` returns `Eigen::Isometry3d::Identity()`.

### 3.2 `kinematics_interface_pinocchio`

- **Pluginlib Export** (`kinematics_interface_pinocchio.xml`):
  - Library: `kinematics_interface_pinocchio`
  - Class: `kinematics_interface_pinocchio/KinematicsInterfacePinocchio` → `kinematics_interface_pinocchio::KinematicsInterfacePinocchio`
  - Base Class: `kinematics_interface::KinematicsInterface`
- **Dependencies**: `kinematics_interface`, `pluginlib`, `eigen3_cmake_module`, `pinocchio`, `Eigen3`.
- **Initialization & Model Scope**:
  1. Reads required parameter `robot_description`, optional `alpha` (default `0.000005`), and optional `base`.
  2. Builds the **entire fixed-base URDF model** via `pinocchio::urdf::buildModelFromXML(robot_description, model_, true)` (`num_joints_ = model_.nq`).
  3. Resolves `root_name_` from `base` if provided, else `model_.frames[0].name` (or `"universe"`).
- **FK, Jacobian & Differential IK**:
  - `calculate_link_transform()`: runs `pinocchio::framesForwardKinematics(model_, *data_, q_)` and extracts `data_->oMf[ee_frame_id]`.
  - `calculate_jacobian()`: runs `pinocchio::computeFrameJacobian(model_, *data_, q_, ee_frame_id, jacobian_)`.
  - `convert_cartesian_deltas_to_joint_deltas()`: solves `(J^T J + alpha * I).ldlt().solve(J^T * delta_x)` using Cholesky LDLT decomposition (faster and better conditioned than explicit `.inverse()`).
- **Local OpenArmX Workspace Enhancements**:
  1. **Root-frame initialization order fix**: Builds `model_` *before* reading `model_.frames[0]` (preventing undefined `root_name_` on real URDFs).
  2. **Numerical safety guards**: Explicitly validates `q_.allFinite()`, `delta_x.allFinite()`, `jacobian_.allFinite()`, and `delta_theta.allFinite()`, returning `false` with an `RCLCPP_ERROR` log on any non-finite value.

### 3.3 Selection Guide on OpenArmX

| Aspect | `KinematicsInterfaceKDL` | `KinematicsInterfacePinocchio` |
| --- | --- | --- |
| **DOF Scope (`num_joints_`)** | Single chain (`root -> tip`), **7 DOF per arm** even on bimanual URDFs | Full URDF model (`model_.nq`), includes all joints present in `robot_description` |
| **Linear Solver** | Explicit `(J^T J + alpha*I).inverse()` | Cholesky `LDLT` solve (`normal_matrix.ldlt().solve(...)`) |
| **Extra Parameter** | `robot_description`, `alpha` | `robot_description`, `alpha`, optional `base` |
| **Recommended Use on OpenArmX** | **Default** for `openarmx_cartesian_trajectory_controller` on bimanual & single-arm URDFs | Single-chain URDFs or custom full-model Pinocchio kinematics consumers |

> **Note**: `openarmx_cartesian_controller` and `openarmx_forward_controller` link Pinocchio directly via their own zero-allocation `KinematicsDynamics` / `openarmx_control_core::Dynamics` wrappers rather than going through `pluginlib`. These `third_party/` packages specifically power `openarmx_cartesian_trajectory_controller` and any custom `kinematics_interface` plugin consumers.

---

## 4. C++ Usage Example (`pluginlib`)

```cpp
#include <pluginlib/class_loader.hpp>
#include <kinematics_interface/kinematics_interface.hpp>

pluginlib::ClassLoader<kinematics_interface::KinematicsInterface> loader(
    "kinematics_interface", "kinematics_interface::KinematicsInterface");

auto kin = loader.createSharedInstance("kinematics_interface_kdl/KinematicsInterfaceKDL");
if (!kin->initialize(node->get_node_parameters_interface(), "openarmx_right_link7_pico")) {
  // Handle missing robot_description or invalid tip link
}

Eigen::Isometry3d pose;
kin->calculate_link_transform(q_arm7, "openarmx_right_link7_pico", pose);

Eigen::VectorXd dq(7);
kin->convert_cartesian_deltas_to_joint_deltas(q_arm7, delta_x, "openarmx_right_link7_pico", dq);
```

---

## 5. Build & Unit Tests

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select kinematics_interface kinematics_interface_kdl kinematics_interface_pinocchio \
  --parallel-workers 2 --event-handlers status- --cmake-args -DBUILD_TESTING=ON

ctest --test-dir build/kinematics_interface_kdl --output-on-failure
ctest --test-dir build/kinematics_interface_pinocchio --output-on-failure
```

| CTest Target | File | Coverage |
| --- | --- | --- |
| `test_kinematics_interface_kdl` | `kinematics_interface_kdl/test/test_kinematics_interface_kdl.cpp` | KDL plugin loading, FK, Jacobian, differential IK, invalid link/size error handling |
| `test_kinematics_interface_pinocchio` | `kinematics_interface_pinocchio/test/test_kinematics_interface_pinocchio.cpp` | Pinocchio plugin loading, FK, frame Jacobian, LDLT differential IK, error handling |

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
