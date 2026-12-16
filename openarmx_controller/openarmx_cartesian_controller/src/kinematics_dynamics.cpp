#include "openarmx_cartesian_controller/kinematics_dynamics.hpp"

#include <Eigen/Eigenvalues>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <stdexcept>

namespace openarmx_cartesian_controller {

struct KinematicsDynamics::Impl {
  pinocchio::Model model;
  std::unique_ptr<pinocchio::Data> data;
  // Dedicated virtual-inertia Pinocchio model for original openarmx_fd_ik CRBA H(q)
  pinocchio::Model fd_model;
  std::unique_ptr<pinocchio::Data> fd_data;
  Eigen::VectorXd q;
  Eigen::VectorXd v;
  Eigen::VectorXd a;
  Eigen::Matrix<double, 6, Eigen::Dynamic> full_jac;
  std::array<pinocchio::JointIndex, 7> joint_ids{};
  std::array<int, 7> qi{};
  std::array<int, 7> vi{};
  pinocchio::FrameIndex base_id{0};
  pinocchio::FrameIndex tip_id{0};
  Vec7 lower{Vec7::Zero()};
  Vec7 upper{Vec7::Zero()};
  bool is_configured{false};
};

KinematicsDynamics::KinematicsDynamics() : impl_(std::make_unique<Impl>()) {}
KinematicsDynamics::~KinematicsDynamics() = default;

void KinematicsDynamics::configure(const std::string &urdf_xml,
                                   const std::vector<std::string> &joint_names,
                                   const std::string &base_frame,
                                   const std::string &tip_frame,
                                   const Vec3 &gravity,
                                   double fd_virtual_mass) {
  if (urdf_xml.empty() || joint_names.size() != 7) {
    throw std::runtime_error("robot_description and exactly 7 arm joints are required");
  }
  auto &p = *impl_;
  p.is_configured = false;
  p.model = pinocchio::Model();
  pinocchio::urdf::buildModelFromXML(urdf_xml, p.model);

  for (const auto &inertia : p.model.inertias) {
    if (!std::isfinite(inertia.mass()) || inertia.mass() < 0.0 ||
        !inertia.lever().allFinite() || !inertia.inertia().matrix().allFinite()) {
      throw std::runtime_error("invalid URDF link inertia");
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(inertia.inertia().matrix());
    if (eig.info() != Eigen::Success || eig.eigenvalues().minCoeff() < -1e-10) {
      throw std::runtime_error("non-positive-semidefinite URDF link inertia");
    }
  }

  for (size_t i = 0; i < 7; ++i) {
    if (!p.model.existJointName(joint_names[i])) {
      throw std::runtime_error("Unknown URDF joint: " + joint_names[i]);
    }
    const auto id = p.model.getJointId(joint_names[i]);
    if (p.model.joints[id].nq() != 1 || p.model.joints[id].nv() != 1) {
      throw std::runtime_error("Expected 1-DoF joint: " + joint_names[i]);
    }
    p.joint_ids[i] = id;
    p.qi[i] = p.model.joints[id].idx_q();
    p.vi[i] = p.model.joints[id].idx_v();
    p.lower[static_cast<int>(i)] = p.model.lowerPositionLimit[p.qi[i]];
    p.upper[static_cast<int>(i)] = p.model.upperPositionLimit[p.qi[i]];
  }

  if (!p.model.existFrame(base_frame)) {
    throw std::runtime_error("Unknown URDF base_frame: " + base_frame);
  }
  if (!p.model.existFrame(tip_frame)) {
    throw std::runtime_error("Unknown URDF tip_frame: " + tip_frame);
  }
  p.base_id = p.model.getFrameId(base_frame);
  p.tip_id = p.model.getFrameId(tip_frame);

  // Build virtual-inertia model matching original openarmx_fd_ik (lines 585-593):
  // proximal arm joints: mass = fd_virtual_mass, lever = 0, I = diag(1e-4)
  // tip joint (joint7) + tip frame offset: mass = 1.0, lever = tip placement in joint7, I = diag(1.0)
  p.fd_model = p.model;
  p.fd_model.gravity.linear().setZero();
  for (auto &inertia : p.fd_model.inertias) {
    inertia = pinocchio::Inertia::Zero();
  }
  const double m_virt = std::max(0.01, fd_virtual_mass);
  const Eigen::Matrix3d i_prox = Eigen::Matrix3d::Identity() * 1e-4;
  for (size_t i = 0; i < 6; ++i) {
    p.fd_model.inertias[p.joint_ids[i]] =
        pinocchio::Inertia(m_virt, Eigen::Vector3d::Zero(), i_prox);
  }
  const pinocchio::SE3 &tip_placement = p.fd_model.frames[p.tip_id].placement;
  const pinocchio::Inertia tip_in_local(1.0, Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity());
  if (p.fd_model.frames[p.tip_id].parentJoint == p.joint_ids[6] && !tip_placement.isIdentity()) {
    // Match KDL chain where link7 is a revolute segment (m_virt, I=1e-4) and tip is a child
    // fixed segment (m=1.0, I=1.0) at tip_placement.
    p.fd_model.inertias[p.joint_ids[6]] =
        pinocchio::Inertia(m_virt, Eigen::Vector3d::Zero(), i_prox) +
        tip_placement.act(tip_in_local);
  } else {
    p.fd_model.inertias[p.joint_ids[6]] = tip_placement.act(tip_in_local);
  }

  p.data = std::make_unique<pinocchio::Data>(p.model);
  p.fd_data = std::make_unique<pinocchio::Data>(p.fd_model);
  p.q = pinocchio::neutral(p.model);
  p.v = Eigen::VectorXd::Zero(p.model.nv);
  p.a = Eigen::VectorXd::Zero(p.model.nv);
  p.full_jac = Eigen::Matrix<double, 6, Eigen::Dynamic>::Zero(6, p.model.nv);
  p.is_configured = true;

  set_gravity(gravity);

  // Warm all Pinocchio caches outside the RT loop.
  Iso warm_pose = Iso::Identity();
  Mat67 warm_jac = Mat67::Zero();
  ElbowGeometry warm_elbow;
  Mat77 warm_h = Mat77::Zero();
  Vec7 zero = Vec7::Zero();
  Vec7 warm_tau = Vec7::Zero();
  compute_fk_and_jacobian(zero, warm_pose, warm_jac, &warm_elbow);
  compute_fd_inertia(zero, warm_h);
  compute_rnea(zero, zero, zero, warm_tau);
}

void KinematicsDynamics::set_gravity(const Vec3 &gravity) {
  impl_->model.gravity.linear() = gravity;
}

void KinematicsDynamics::compute_fk(const Vec7 &q, Iso &base_T_tip) {
  auto &p = *impl_;
  for (int i = 0; i < 7; ++i) {
    p.q[p.qi[static_cast<size_t>(i)]] = q[i];
  }
  pinocchio::forwardKinematics(p.model, *p.data, p.q);
  pinocchio::updateFramePlacements(p.model, *p.data);
  const pinocchio::SE3 rel = p.data->oMf[p.base_id].actInv(p.data->oMf[p.tip_id]);
  base_T_tip = Iso::Identity();
  base_T_tip.linear() = rel.rotation();
  base_T_tip.translation() = rel.translation();
}

void KinematicsDynamics::compute_fk_and_jacobian(const Vec7 &q, Iso &base_T_tip,
                                                 Mat67 &jac_base,
                                                 ElbowGeometry *elbow_geom) {
  auto &p = *impl_;
  for (int i = 0; i < 7; ++i) {
    p.q[p.qi[static_cast<size_t>(i)]] = q[i];
  }
  pinocchio::computeJointJacobians(p.model, *p.data, p.q);
  pinocchio::updateFramePlacements(p.model, *p.data);

  const auto &oMf_base = p.data->oMf[p.base_id];
  const auto &oMf_tip = p.data->oMf[p.tip_id];
  const pinocchio::SE3 rel = oMf_base.actInv(oMf_tip);
  base_T_tip = Iso::Identity();
  base_T_tip.linear() = rel.rotation();
  base_T_tip.translation() = rel.translation();

  p.full_jac.setZero();
  pinocchio::getFrameJacobian(p.model, *p.data, p.tip_id, pinocchio::LOCAL_WORLD_ALIGNED,
                              p.full_jac);
  const Eigen::Matrix3d r_bw = oMf_base.rotation().transpose();
  for (int i = 0; i < 7; ++i) {
    const int col = p.vi[static_cast<size_t>(i)];
    jac_base.block<3, 1>(0, i) = r_bw * p.full_jac.block<3, 1>(0, col);
    jac_base.block<3, 1>(3, i) = r_bw * p.full_jac.block<3, 1>(3, col);
  }

  if (elbow_geom != nullptr) {
    const Vec3 p_j1 = oMf_base.actInv(p.data->oMi[p.joint_ids[0]].translation());
    const Vec3 p_j2 = oMf_base.actInv(p.data->oMi[p.joint_ids[1]].translation());
    const Vec3 w1 = jac_base.block<3, 1>(3, 0);
    const Vec3 w1_unit = w1.norm() > 1e-9 ? w1.normalized() : Vec3::Zero();
    elbow_geom->p_shoulder = p_j1 + w1_unit.dot(p_j2 - p_j1) * w1_unit;
    elbow_geom->p_elbow = oMf_base.actInv(p.data->oMi[p.joint_ids[3]].translation());
    elbow_geom->p_tcp = base_T_tip.translation();
    elbow_geom->valid = elbow_geom->p_shoulder.allFinite() &&
                        elbow_geom->p_elbow.allFinite() &&
                        elbow_geom->p_tcp.allFinite();
  }
}

void KinematicsDynamics::compute_fd_inertia(const Vec7 &q, Mat77 &h_out) {
  auto &p = *impl_;
  for (int i = 0; i < 7; ++i) {
    p.q[p.qi[static_cast<size_t>(i)]] = q[i];
  }
  pinocchio::crba(p.fd_model, *p.fd_data, p.q);
  const auto &M = p.fd_data->M;
  for (int r = 0; r < 7; ++r) {
    const int vr = p.vi[static_cast<size_t>(r)];
    h_out(r, r) = M(vr, vr);
    for (int c = r + 1; c < 7; ++c) {
      const int vc = p.vi[static_cast<size_t>(c)];
      // Pinocchio CRBA populates the upper triangle; mirror symmetrically.
      const double val = (vr <= vc) ? M(vr, vc) : M(vc, vr);
      h_out(r, c) = val;
      h_out(c, r) = val;
    }
  }
}

void KinematicsDynamics::compute_rnea(const Vec7 &q, const Vec7 &dq, const Vec7 &ddq,
                                      Vec7 &tau_out) {
  auto &p = *impl_;
  for (int i = 0; i < 7; ++i) {
    p.q[p.qi[static_cast<size_t>(i)]] = q[i];
    p.v[p.vi[static_cast<size_t>(i)]] = dq[i];
    p.a[p.vi[static_cast<size_t>(i)]] = ddq[i];
  }
  const auto &tau_full = pinocchio::rnea(p.model, *p.data, p.q, p.v, p.a);
  for (int i = 0; i < 7; ++i) {
    tau_out[i] = tau_full[p.vi[static_cast<size_t>(i)]];
  }
}

const Vec7 &KinematicsDynamics::lower() const { return impl_->lower; }
const Vec7 &KinematicsDynamics::upper() const { return impl_->upper; }
bool KinematicsDynamics::configured() const { return impl_->is_configured; }

}  // namespace openarmx_cartesian_controller
