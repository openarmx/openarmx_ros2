#pragma once

#include "openarmx_cartesian_controller/types.hpp"

#include <memory>
#include <string>
#include <vector>

namespace openarmx_cartesian_controller {

class KinematicsDynamics {
 public:
  KinematicsDynamics();
  ~KinematicsDynamics();

  void configure(const std::string &urdf_xml,
                 const std::vector<std::string> &joint_names,
                 const std::string &base_frame,
                 const std::string &tip_frame,
                 const Vec3 &gravity,
                 double fd_virtual_mass = 0.10);

  void set_gravity(const Vec3 &gravity);

  // RT-safe (zero heap allocation after configure): computes tip pose in base_frame,
  // 6x7 geometric Jacobian expressed in base_frame coordinates, and optional elbow geometry
  // for straight-arm singularity regularization.
  void compute_fk_and_jacobian(const Vec7 &q, Iso &base_T_tip, Mat67 &jac_base,
                               ElbowGeometry *elbow_geom = nullptr);

  // RT-safe FK only (zero heap allocation).
  void compute_fk(const Vec7 &q, Iso &base_T_tip);

  // RT-safe Pinocchio CRBA joint-space virtual-mass inertia matrix H(q) matching
  // original openarmx_fd_ik (proximal mass=fd_virtual_mass, I=1e-4; tip mass=1.0, I=1.0).
  void compute_fd_inertia(const Vec7 &q, Mat77 &h_out);

  // RT-safe Pinocchio RNEA inverse dynamics for the 7 arm joints.
  void compute_rnea(const Vec7 &q, const Vec7 &dq, const Vec7 &ddq, Vec7 &tau_out);

  const Vec7 &lower() const;
  const Vec7 &upper() const;
  bool configured() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace openarmx_cartesian_controller
