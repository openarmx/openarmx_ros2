#include "openarmx_control_core/dynamics.hpp"
#include <Eigen/Eigenvalues>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <stdexcept>
namespace openarmx_control_core {
struct Dynamics::Impl {
  pinocchio::Model model;
  std::unique_ptr<pinocchio::Data> data;
  Eigen::VectorXd q, v, a;
  std::array<int, 7> qi{}, vi{};
  Values lo{}, hi{};
};
Dynamics::Dynamics() : impl_(std::make_unique<Impl>()) {}
Dynamics::~Dynamics() = default;
void Dynamics::configure(const std::string &xml,
                         const std::vector<std::string> &joints,
                         const std::array<double, 3> &g) {
  if (xml.empty() || joints.size() != 7)
    throw std::runtime_error("robot_description and seven joints required");
  auto &p = *impl_;
  p.model = pinocchio::Model();
  pinocchio::urdf::buildModelFromXML(xml, p.model);
  for (const auto &inertia : p.model.inertias) {
    if (!std::isfinite(inertia.mass()) || inertia.mass() < 0 ||
        !inertia.lever().allFinite() || !inertia.inertia().matrix().allFinite())
      throw std::runtime_error("invalid model inertia");
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(
        inertia.inertia().matrix());
    if (eig.info() != Eigen::Success || eig.eigenvalues().minCoeff() < -1e-10)
      throw std::runtime_error("nonpositive model inertia");
  }
  for (size_t i = 0; i < 7; ++i) {
    if (!p.model.existJointName(joints[i]))
      throw std::runtime_error("Unknown model joint: " + joints[i]);
    auto id = p.model.getJointId(joints[i]);
    if (p.model.joints[id].nq() != 1 || p.model.joints[id].nv() != 1)
      throw std::runtime_error("Expected 1DoF joint");
    p.qi[i] = p.model.joints[id].idx_q();
    p.vi[i] = p.model.joints[id].idx_v();
    p.lo[i] = p.model.lowerPositionLimit[p.qi[i]];
    p.hi[i] = p.model.upperPositionLimit[p.qi[i]];
  }
  p.data = std::make_unique<pinocchio::Data>(p.model);
  p.q = pinocchio::neutral(p.model);
  p.v = Eigen::VectorXd::Zero(p.model.nv);
  p.a = p.v;
  gravity(g);
  // Warm lazy algorithm caches outside the realtime loop.
  Values zero{};
  compute(zero, zero, zero);
}
void Dynamics::gravity(const std::array<double, 3> &g) {
  for (int i = 0; i < 3; ++i)
    impl_->model.gravity.linear()[i] = g[i];
}
Values Dynamics::compute(const Values &q, const Values &v, const Values &a) {
  auto &p = *impl_;
  for (size_t i = 0; i < 7; ++i) {
    p.q[p.qi[i]] = q[i];
    p.v[p.vi[i]] = v[i];
    p.a[p.vi[i]] = a[i];
  }
  const auto &t = pinocchio::rnea(p.model, *p.data, p.q, p.v, p.a);
  Values out{};
  for (size_t i = 0; i < 7; ++i)
    out[i] = t[p.vi[i]];
  return out;
}
const Values &Dynamics::lower() const { return impl_->lo; }
const Values &Dynamics::upper() const { return impl_->hi; }
} // namespace openarmx_control_core
