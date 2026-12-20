#pragma once

#include "openarmx_cartesian_controller/kinematics_dynamics.hpp"
#include "openarmx_cartesian_controller/types.hpp"

namespace openarmx_cartesian_controller {

struct SolverInput {
  MotionSource mode{MotionSource::NONE};
  Iso current_pose{Iso::Identity()};
  Iso target_pose{Iso::Identity()};
  Vec6 pose_feedforward_twist{Vec6::Zero()};  // Filtered Cartesian feedforward twist in base frame
  Vec6 target_twist_base{Vec6::Zero()};       // Desired Cartesian twist in base frame
  Vec6 ext_wrench_base{Vec6::Zero()};         // Clamped external wrench in base frame
  Mat67 jacobian_base{Mat67::Zero()};         // 6x7 geometric Jacobian in base frame
  ElbowGeometry elbow_geom{};                 // Shoulder/elbow/TCP positions for singularity reg
  Vec7 q_ref{Vec7::Zero()};
  Vec7 measured_q{Vec7::Zero()};
  bool has_measured_q{false};
  Vec7 prev_dq{Vec7::Zero()};
  Vec7 q_lower{Vec7::Zero()};
  Vec7 q_upper{Vec7::Zero()};
  double dt{0.004};
};

struct SolverOutput {
  bool valid{true};
  bool converged{true};
  Vec7 q_next{Vec7::Zero()};
  Vec7 dq_next{Vec7::Zero()};
  Vec7 ddq_next{Vec7::Zero()};
  double pos_error_m{0.0};
  double rot_error_rad{0.0};
  int iterations{0};
};

class CartesianSolverEngine {
 public:
  void reset();
  void sync_qp_anchor(const Vec7 &q_clamped);

  // RT-safe (zero heap allocation): dispatches to authentic 1:1 DLS, QP, or FD solver.
  SolverOutput step(const CartesianSettings &cfg,
                    const SolverInput &in,
                    KinematicsDynamics *kin_dyn = nullptr);

 private:
  SolverOutput solve_dls(const CartesianSettings &cfg,
                         const SolverInput &in,
                         KinematicsDynamics *kin_dyn);
  SolverOutput solve_qp(const CartesianSettings &cfg, const SolverInput &in);
  SolverOutput solve_fd(const CartesianSettings &cfg,
                        const SolverInput &in,
                        KinematicsDynamics *kin_dyn);

  // Persistent velocity & acceleration states for Forward Dynamics solver
  Vec7 fd_velocity_{Vec7::Zero()};
  Vec7 fd_accel_{Vec7::Zero()};

  // Dynamic task-integrated nullspace anchor for 7-DOF QP (prevents high-freq VR waving drift
  // while following deliberate Cartesian motion 1:1 with zero fixed-posture pull-back)
  Vec7 qp_anchor_{Vec7::Zero()};
  bool qp_anchor_valid_{false};
};

// Exposed helpers for unit testing
double compute_adaptive_singularity_damping(const Mat67 &jac);
double compute_fd_adaptive_reg_sq(const Mat67 &jac,
                                  double base_reg,
                                  double sigma_thresh = 0.025,
                                  double max_extra_reg = 0.16);
void regularize_elbow_singularity_jacobian(Mat67 &jac,
                                           const ElbowGeometry &geom,
                                           const Vec3 &desired_linear,
                                           double q_elbow,
                                           double q_elbow_upper,
                                           int elbow_col = 3);
void compute_joint_velocity_bounds(const CartesianSettings &cfg,
                                   const Vec7 &q_ref,
                                   const Vec7 &q_lower,
                                   const Vec7 &q_upper,
                                   const Vec7 &prev_dq,
                                   double dt,
                                   Vec7 &lower_out,
                                   Vec7 &upper_out);
bool strict_step_realizable(const Mat67 &jac,
                            const Vec6 &raw_pose_err,
                            const Vec7 &q_cur,
                            const Vec7 &q_lower,
                            const Vec7 &q_upper,
                            double position_margin,
                            double &out_along_ratio,
                            double &out_ortho_ratio);

}  // namespace openarmx_cartesian_controller
