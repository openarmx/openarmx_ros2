#include "openarmx_cartesian_controller/solvers.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>

namespace openarmx_cartesian_controller {

namespace {

// Zero-allocation fixed-capacity Eigen types for RT-safe Active-Set LDLT polish (n_free <= 7).
using SubMat = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, 0, 7, 7>;
using SubVec = Eigen::Matrix<double, Eigen::Dynamic, 1, 0, 7, 1>;

inline double projected_gradient_residual(const Mat77 &h, const Vec7 &g, const Vec7 &x,
                                          const Vec7 &lower, const Vec7 &upper) {
  const Vec7 grad = h * x + g;
  Vec7 proj = Vec7::Zero();
  for (int i = 0; i < 7; ++i) {
    if (x[i] <= lower[i] + 1e-12 && grad[i] > 0.0) {
      proj[i] = 0.0;
    } else if (x[i] >= upper[i] - 1e-12 && grad[i] < 0.0) {
      proj[i] = 0.0;
    } else {
      proj[i] = grad[i];
    }
  }
  return proj.norm();
}

inline Vec6 clamp_cartesian_twist(const Vec6 &tw, double max_lin, double max_ang) {
  Vec6 out = tw;
  const double lin_n = out.head<3>().norm();
  if (max_lin > 0.0 && lin_n > max_lin) {
    out.head<3>() *= (max_lin / lin_n);
  }
  const double ang_n = out.tail<3>().norm();
  if (max_ang > 0.0 && ang_n > max_ang) {
    out.tail<3>() *= (max_ang / ang_n);
  }
  return out;
}

inline Vec6 compute_admittance_twist(const CartesianSettings &cfg, const Vec6 &ext_wrench) {
  Vec6 adm = Vec6::Zero();
  if (!cfg.wrench_admittance_enable || !ext_wrench.allFinite()) {
    return adm;
  }
  adm.head<3>() = cfg.admittance_linear_gain * ext_wrench.head<3>();
  adm.tail<3>() = cfg.admittance_angular_gain * ext_wrench.tail<3>();
  return adm;
}

inline Vec6 compute_pose_feedback_twist(const CartesianSettings &cfg,
                                        const SolverInput &in,
                                        double &pos_err_out,
                                        double &rot_err_out) {
  const Vec6 err = compute_pose_error_base(in.current_pose, in.target_pose);
  const Vec3 ep = err.head<3>();
  const Vec3 er = err.tail<3>();
  pos_err_out = ep.norm();
  rot_err_out = er.norm();

  // Derive physical Cartesian braking deceleration from the velocity-level QP's own joint
  // acceleration limits (amax) so single-step QP (|dq - prev_dq| <= amax * dt) decelerates along
  // the square-root braking curve sqrt(2 * a_brake * |e|) with ZERO overshoot on sudden stops,
  // while keeping full speed on large motions and exact Kp * err behavior on fine motions.
  double a_lin_brake = 0.0;
  double a_ang_brake = 0.0;
  if (cfg.acceleration_limit_enable && cfg.amax.allFinite()) {
    const double min_arm_amax = std::max(0.5, cfg.amax.head<4>().minCoeff());
    const double min_wrist_amax = std::max(0.5, cfg.amax.tail<3>().minCoeff());
    a_lin_brake = 0.25 * min_arm_amax;
    a_ang_brake = 0.45 * min_wrist_amax;
  }

  Vec6 desired = Vec6::Zero();
  if (pos_err_out > 1e-12) {
    const Vec3 dir = ep / pos_err_out;
    const double eff_err =
        (cfg.max_pos_fb_err_m > 0.0) ? std::min(pos_err_out, cfg.max_pos_fb_err_m) : pos_err_out;
    double v_mag = cfg.pose_kp_linear * eff_err;
    const double v_brk = (a_lin_brake > 0.0) ? std::sqrt(2.0 * a_lin_brake * pos_err_out) : 0.0;
    if (a_lin_brake > 0.0) {
      v_mag = std::min(v_mag, v_brk);
    }
    if (in.pose_feedforward_twist.head<3>().allFinite()) {
      // Allow only the forward component aligned with the current pose error (eliminates delayed
      // reverse push on rapid direction reversals) and never exceed the physical braking envelope
      // (eliminates stop-overshoot/kick in both PRECISION and FAST modes).
      const double ff_along = std::max(0.0, in.pose_feedforward_twist.head<3>().dot(dir));
      const double fine_gate = std::clamp((0.04 - pos_err_out) / 0.03, 0.0, 1.0);
      v_mag += fine_gate * ff_along;
      if (a_lin_brake > 0.0) {
        v_mag = std::min(v_mag, v_brk);
      }
    }
    desired.head<3>() = v_mag * dir;
  }

  if (rot_err_out > 1e-12) {
    const Vec3 dir = er / rot_err_out;
    const double eff_err =
        (cfg.max_rot_fb_err_rad > 0.0) ? std::min(rot_err_out, cfg.max_rot_fb_err_rad) : rot_err_out;
    double w_mag = cfg.pose_kp_angular * eff_err;
    const double w_brk = (a_ang_brake > 0.0) ? std::sqrt(2.0 * a_ang_brake * rot_err_out) : 0.0;
    if (a_ang_brake > 0.0) {
      w_mag = std::min(w_mag, w_brk);
    }
    if (in.pose_feedforward_twist.tail<3>().allFinite()) {
      const double ff_along = std::max(0.0, in.pose_feedforward_twist.tail<3>().dot(dir));
      const double fine_gate = std::clamp((0.20 - rot_err_out) / 0.15, 0.0, 1.0);
      w_mag += fine_gate * ff_along;
      if (a_ang_brake > 0.0) {
        w_mag = std::min(w_mag, w_brk);
      }
    }
    desired.tail<3>() = w_mag * dir;
  }

  return desired;
}

// Exact match to openarmx_teleop_ik/src/solver.cpp L185-202
inline double compute_dls_adaptive_reg_sq(const Mat67 &jac, double base_damping) {
  const double base = std::max(1e-6, base_damping);
  double reg_sq = base * base;
  if (!jac.allFinite()) {
    return reg_sq + 0.14 * 0.14;
  }
  Mat67 j_scaled = jac;
  j_scaled.bottomRows<3>() *= 0.25;
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eig(
      j_scaled * j_scaled.transpose(), Eigen::EigenvaluesOnly);
  if (eig.info() == Eigen::Success) {
    const double sigma_min = std::sqrt(std::max(0.0, eig.eigenvalues()(0)));
    constexpr double kSigmaThresh = 0.045;
    constexpr double kMaxExtraDamp = 0.14;
    if (sigma_min < kSigmaThresh) {
      const double r = 1.0 - sigma_min / kSigmaThresh;
      const double extra = kMaxExtraDamp * r;
      reg_sq += extra * extra;
    }
  }
  return reg_sq;
}

// Exact match to openarmx_fd_ik/include/openarmx_fd_ik/fd_math.hpp L140-146
inline double frequency_independent_damping(double damping_at_250hz, double dt) {
  const double clamped = std::clamp(damping_at_250hz, 1e-4, 1.0);
  if (!std::isfinite(dt) || dt <= 0.0) {
    return clamped;
  }
  return std::pow(clamped, dt * 250.0);
}

inline double clamp_finite(double value, double lo, double hi) {
  if (!std::isfinite(value)) return 0.0;
  return std::clamp(value, lo, hi);
}

}  // namespace

// Exact match to openarmx_qp_ik/include/openarmx_qp_ik/qp_solver.hpp
double compute_adaptive_singularity_damping(const Mat67 &jac) {
  constexpr double kSigmaThresh = 0.025;
  constexpr double kMaxExtra = 0.36;
  if (!jac.allFinite()) {
    return kMaxExtra;
  }
  Mat67 j_scaled = jac;
  j_scaled.bottomRows<3>() *= 0.25;
  const Eigen::Matrix<double, 6, 6> jjt = j_scaled * j_scaled.transpose();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eig(jjt, Eigen::EigenvaluesOnly);
  if (eig.info() != Eigen::Success) {
    return kMaxExtra;
  }
  const double sigma_min = std::sqrt(std::max(0.0, eig.eigenvalues()(0)));
  if (sigma_min >= kSigmaThresh) {
    return 0.0;
  }
  const double ratio = 1.0 - sigma_min / kSigmaThresh;
  return kMaxExtra * ratio * ratio;
}

// Exact match to openarmx_fd_ik/include/openarmx_fd_ik/fd_math.hpp L64-88
double compute_fd_adaptive_reg_sq(const Mat67 &jac,
                                  double base_reg,
                                  double sigma_thresh,
                                  double max_extra_reg) {
  const double base_sq = std::max(1e-8, base_reg * base_reg);
  if (!jac.allFinite()) {
    return base_sq + max_extra_reg * max_extra_reg;
  }
  Mat67 j_scaled = jac;
  j_scaled.bottomRows<3>() *= 0.25;
  const Eigen::Matrix<double, 6, 6> jjt = j_scaled * j_scaled.transpose();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eig(jjt, Eigen::EigenvaluesOnly);
  if (eig.info() != Eigen::Success) {
    return base_sq + max_extra_reg * max_extra_reg;
  }
  const double sigma_min = std::sqrt(std::max(0.0, eig.eigenvalues()(0)));
  if (sigma_min >= sigma_thresh || sigma_thresh <= 1e-9) {
    return base_sq;
  }
  const double ratio = 1.0 - sigma_min / sigma_thresh;
  const double extra = max_extra_reg * ratio;
  return base_sq + extra * extra;
}

// Exact match to openarmx_qp_ik elbow singularity regularization
void regularize_elbow_singularity_jacobian(Mat67 &jac,
                                           const ElbowGeometry &geom,
                                           const Vec3 &desired_linear,
                                           double q_elbow,
                                           double q_elbow_upper,
                                           int elbow_col) {
  if (!geom.valid || elbow_col < 0 || elbow_col >= 7 || !jac.allFinite() ||
      !desired_linear.allFinite() || !std::isfinite(q_elbow) || !std::isfinite(q_elbow_upper)) {
    return;
  }
  if (q_elbow_upper - q_elbow <= 0.05) {
    return;
  }
  const Vec3 r_vec = geom.p_tcp - geom.p_shoulder;
  const double r_norm = r_vec.norm();
  if (r_norm <= 1e-4) {
    return;
  }
  const Vec3 r_hat = r_vec / r_norm;
  const double v_in = -r_hat.dot(desired_linear);
  if (v_in <= 1e-7) {
    return;
  }
  const Vec3 v4 = jac.col(elbow_col).head<3>();
  const Vec3 w4 = jac.col(elbow_col).tail<3>();
  const Vec3 r2 = geom.p_tcp - geom.p_elbow;
  const Vec3 a4 = w4.cross(w4.cross(r2));
  const double r_dot_v4 = r_hat.dot(v4);
  const double c_rad = -((v4.squaredNorm() - r_dot_v4 * r_dot_v4 + r_vec.dot(a4)) / r_norm);
  if (!std::isfinite(c_rad) || c_rad <= 1e-3) {
    return;
  }
  constexpr double kEffectiveFlexionScale = 0.55;
  const double l_floor = c_rad * kEffectiveFlexionScale;
  const double l_cur = -r_dot_v4;
  if (l_cur < l_floor) {
    jac.col(elbow_col).head<3>() = v4 + (-r_hat) * (l_floor - l_cur);
  }
}

// Exact match to openarmx_qp_ik/include/openarmx_qp_ik/qp_solver.hpp L160-207
void compute_joint_velocity_bounds(const CartesianSettings &cfg,
                                   const Vec7 &q_ref,
                                   const Vec7 &q_lower,
                                   const Vec7 &q_upper,
                                   const Vec7 &prev_dq,
                                   double dt,
                                   Vec7 &lower_out,
                                   Vec7 &upper_out) {
  if (cfg.velocity_limit_enable) {
    lower_out = -cfg.vmax;
    upper_out = cfg.vmax;
  } else {
    lower_out = Vec7::Constant(-1e6);
    upper_out = Vec7::Constant(1e6);
  }

  for (int i = 0; i < 7; ++i) {
    const double span = std::max(0.0, q_upper[i] - q_lower[i]);
    const double margin = std::min(std::max(0.0, cfg.position_margin), 0.45 * span);
    const double safe_lo = q_lower[i] + margin;
    const double safe_hi = q_upper[i] - margin;

    // Never command a violent kick if starting inside the soft margin band.
    double pos_lo = (q_ref[i] < safe_lo) ? 0.0 : (safe_lo - q_ref[i]) / dt;
    double pos_hi = (q_ref[i] > safe_hi) ? 0.0 : (safe_hi - q_ref[i]) / dt;

    if (pos_lo > upper_out[i]) pos_lo = upper_out[i];
    if (pos_hi < lower_out[i]) pos_hi = lower_out[i];
    if (pos_lo > pos_hi) {
      const double mid = 0.5 * (pos_lo + pos_hi);
      pos_lo = pos_hi = std::clamp(mid, lower_out[i], upper_out[i]);
    }
    lower_out[i] = std::max(lower_out[i], pos_lo);
    upper_out[i] = std::min(upper_out[i], pos_hi);

    if (cfg.acceleration_limit_enable) {
      const double acc_lo = prev_dq[i] - cfg.amax[i] * dt;
      const double acc_hi = prev_dq[i] + cfg.amax[i] * dt;
      const double merged_lo = std::max(lower_out[i], acc_lo);
      const double merged_hi = std::min(upper_out[i], acc_hi);
      if (merged_lo <= merged_hi) {
        lower_out[i] = merged_lo;
        upper_out[i] = merged_hi;
      } else {
        const double safe_point = std::clamp(prev_dq[i], lower_out[i], upper_out[i]);
        const double clamped = std::clamp(safe_point, acc_lo, acc_hi);
        lower_out[i] = upper_out[i] = clamped;
      }
    }
  }
}

void CartesianSolverEngine::reset() {
  fd_velocity_.setZero();
  fd_accel_.setZero();
  qp_anchor_.setZero();
  qp_anchor_valid_ = false;
}

void CartesianSolverEngine::sync_qp_anchor(const Vec7 &q_clamped) {
  if (q_clamped.allFinite()) {
    qp_anchor_ = q_clamped;
    qp_anchor_valid_ = true;
  }
}

SolverOutput CartesianSolverEngine::step(const CartesianSettings &cfg,
                                         const SolverInput &in,
                                         KinematicsDynamics *kin_dyn) {
  SolverOutput out;
  out.q_next = in.q_ref;
  out.dq_next.setZero();
  out.ddq_next.setZero();

  if (!in.jacobian_base.allFinite() || !in.q_ref.allFinite() || !in.prev_dq.allFinite() ||
      !std::isfinite(in.dt) || in.dt <= 0.0) {
    out.valid = false;
    out.converged = false;
    return out;
  }

  switch (cfg.solver_type) {
    case SolverType::DLS:
      return solve_dls(cfg, in, kin_dyn);
    case SolverType::QP:
      return solve_qp(cfg, in);
    case SolverType::FD:
      return solve_fd(cfg, in, kin_dyn);
  }
  return solve_qp(cfg, in);
}

// 1:1 Authentic Port of openarmx_teleop_ik/src/solver.cpp (position-level multi-iteration DLS IK)
// with secondary-development Twist & Wrench Admittance support.
SolverOutput CartesianSolverEngine::solve_dls(const CartesianSettings &cfg,
                                              const SolverInput &in,
                                              KinematicsDynamics *kin_dyn) {
  SolverOutput out;
  out.q_next = in.q_ref;

  if (in.mode == MotionSource::POSE) {
    Vec7 q = in.q_ref;
    if (cfg.tracking_leash_enable && in.has_measured_q) {
      for (int i = 0; i < 7; ++i) {
        q[i] = std::clamp(q[i],
                          in.measured_q[i] - cfg.tracking_leash_rad[i],
                          in.measured_q[i] + cfg.tracking_leash_rad[i]);
      }
    }
    for (int i = 0; i < 7; ++i) {
      q[i] = std::clamp(q[i], in.q_lower[i], in.q_upper[i]);
    }

    const int max_iters = std::max(1, cfg.dls_iterations);
    Mat67 last_jac = in.jacobian_base;
    Iso cur = in.current_pose;

    if (kin_dyn != nullptr && kin_dyn->configured()) {
      for (int k = 0; k < max_iters; ++k) {
        out.iterations = k + 1;
        kin_dyn->compute_fk_and_jacobian(q, cur, last_jac);
        const Vec6 err = compute_pose_error_base(cur, in.target_pose);
        if (!last_jac.allFinite() || !err.allFinite()) {
          out.valid = false;
          out.converged = false;
          out.q_next = in.q_ref;
          return out;
        }
        if (err.norm() < cfg.dls_tolerance) {
          break;
        }
        const double reg_sq = compute_dls_adaptive_reg_sq(last_jac, cfg.dls_damping);
        Eigen::Matrix<double, 6, 6> a_mat = last_jac * last_jac.transpose();
        a_mat.diagonal().array() += reg_sq;
        const auto ldlt = a_mat.ldlt();
        if (ldlt.info() != Eigen::Success) {
          out.valid = false;
          out.converged = false;
          out.q_next = in.q_ref;
          return out;
        }
        const Vec7 delta = last_jac.transpose() * ldlt.solve(err);
        if (!delta.allFinite()) {
          out.valid = false;
          out.converged = false;
          out.q_next = in.q_ref;
          return out;
        }
        Vec7 step_dq = cfg.dls_step * delta;
        if (cfg.dls_max_iter_joint_step > 0.0) {
          const double max_c = step_dq.cwiseAbs().maxCoeff();
          if (max_c > cfg.dls_max_iter_joint_step && max_c > 1e-12) {
            step_dq *= (cfg.dls_max_iter_joint_step / max_c);
          }
        }
        for (int i = 0; i < 7; ++i) {
          q[i] = std::clamp(q[i] + step_dq[i], in.q_lower[i], in.q_upper[i]);
        }
      }

      // Optional additive wrench admittance offset on top of solved pose
      const Vec6 adm_twist = compute_admittance_twist(cfg, in.ext_wrench_base);
      if (adm_twist.squaredNorm() > 1e-12) {
        kin_dyn->compute_fk_and_jacobian(q, cur, last_jac);
        const double reg_sq = compute_dls_adaptive_reg_sq(last_jac, cfg.dls_damping);
        Eigen::Matrix<double, 6, 6> a_mat = last_jac * last_jac.transpose();
        a_mat.diagonal().array() += reg_sq;
        const Vec7 dq_adm = last_jac.transpose() * a_mat.ldlt().solve(adm_twist);
        if (dq_adm.allFinite()) {
          for (int i = 0; i < 7; ++i) {
            q[i] = std::clamp(q[i] + dq_adm[i] * in.dt, in.q_lower[i], in.q_upper[i]);
          }
        }
      }

      kin_dyn->compute_fk(q, cur);
      const Vec6 final_err = compute_pose_error_base(cur, in.target_pose);
      out.pos_error_m = final_err.head<3>().norm();
      out.rot_error_rad = final_err.tail<3>().norm();
    } else {
      // Fallback for synthetic Jacobian unit tests without a Pinocchio URDF model
      out.iterations = 1;
      Vec6 err = compute_pose_error_base(in.current_pose, in.target_pose);
      out.pos_error_m = err.head<3>().norm();
      out.rot_error_rad = err.tail<3>().norm();
      err += compute_admittance_twist(cfg, in.ext_wrench_base) * in.dt;
      const double reg_sq = compute_dls_adaptive_reg_sq(in.jacobian_base, cfg.dls_damping);
      Eigen::Matrix<double, 6, 6> a_mat = in.jacobian_base * in.jacobian_base.transpose();
      a_mat.diagonal().array() += reg_sq;
      const Vec7 delta = in.jacobian_base.transpose() * a_mat.ldlt().solve(err);
      if (!delta.allFinite()) {
        out.valid = false;
        out.converged = false;
        return out;
      }
      Vec7 step_dq = cfg.dls_step * delta;
      if (cfg.dls_max_iter_joint_step > 0.0) {
        const double max_c = step_dq.cwiseAbs().maxCoeff();
        if (max_c > cfg.dls_max_iter_joint_step && max_c > 1e-12) {
          step_dq *= (cfg.dls_max_iter_joint_step / max_c);
        }
      }
      for (int i = 0; i < 7; ++i) {
        q[i] = std::clamp(q[i] + step_dq[i], in.q_lower[i], in.q_upper[i]);
      }
    }

    out.q_next = q;
    out.dq_next = (q - in.q_ref) / in.dt;
    out.ddq_next.setZero();
    out.valid = out.q_next.allFinite() && out.dq_next.allFinite();
    out.converged = out.valid;
    return out;
  }

  // Secondary-development TWIST (visual servoing) or wrench-only admittance mode
  Vec6 desired_twist = (in.mode == MotionSource::TWIST) ? in.target_twist_base : Vec6::Zero();
  desired_twist += compute_admittance_twist(cfg, in.ext_wrench_base);
  desired_twist = clamp_cartesian_twist(desired_twist, cfg.max_cartesian_linear_speed,
                                        cfg.max_cartesian_angular_speed);

  Mat67 solve_jac = in.jacobian_base;
  if (cfg.elbow_singularity_reg_enable && in.elbow_geom.valid) {
    regularize_elbow_singularity_jacobian(solve_jac, in.elbow_geom, desired_twist.head<3>(),
                                          in.q_ref[3], in.q_upper[3], 3);
  }

  const double reg_sq = compute_dls_adaptive_reg_sq(solve_jac, cfg.dls_damping);
  Eigen::Matrix<double, 6, 6> gram = solve_jac * solve_jac.transpose();
  gram.diagonal().array() += reg_sq;

  Eigen::LDLT<Eigen::Matrix<double, 6, 6>> ldlt(gram);
  if (ldlt.info() != Eigen::Success) {
    out.valid = false;
    out.converged = false;
    out.q_next = in.q_ref;
    return out;
  }

  Vec7 dq = solve_jac.transpose() * ldlt.solve(desired_twist);
  if (!dq.allFinite()) {
    out.valid = false;
    out.converged = false;
    out.q_next = in.q_ref;
    return out;
  }

  Vec7 lo, hi;
  compute_joint_velocity_bounds(cfg, in.q_ref, in.q_lower, in.q_upper, in.prev_dq, in.dt, lo, hi);
  for (int i = 0; i < 7; ++i) {
    dq[i] = std::clamp(dq[i], lo[i], hi[i]);
    out.q_next[i] = std::clamp(in.q_ref[i] + dq[i] * in.dt, in.q_lower[i], in.q_upper[i]);
    out.dq_next[i] = (out.q_next[i] - in.q_ref[i]) / in.dt;
  }
  out.iterations = 1;
  out.valid = true;
  out.converged = true;
  return out;
}

// 1:1 Authentic Port of openarmx_qp_ik (PGS + Zero-Allocation Active-Set LDLT Polish)
SolverOutput CartesianSolverEngine::solve_qp(const CartesianSettings &cfg, const SolverInput &in) {
  SolverOutput out;
  Vec6 desired_twist = Vec6::Zero();
  if (in.mode == MotionSource::POSE) {
    // Exact match to openarmx_qp_ik_node.cpp: NO artificial 0.50/1.50 twist clamp in Pose mode!
    desired_twist = compute_pose_feedback_twist(cfg, in, out.pos_error_m, out.rot_error_rad);
    desired_twist += compute_admittance_twist(cfg, in.ext_wrench_base);
  } else {
    desired_twist = (in.mode == MotionSource::TWIST) ? in.target_twist_base : Vec6::Zero();
    desired_twist += compute_admittance_twist(cfg, in.ext_wrench_base);
    desired_twist = clamp_cartesian_twist(desired_twist, cfg.max_cartesian_linear_speed,
                                          cfg.max_cartesian_angular_speed);
  }

  Mat67 solve_jac = in.jacobian_base;
  if (cfg.elbow_singularity_reg_enable && in.elbow_geom.valid) {
    regularize_elbow_singularity_jacobian(solve_jac, in.elbow_geom, desired_twist.head<3>(),
                                          in.q_ref[3], in.q_upper[3], 3);
  }

  const double wp = std::sqrt(std::max(0.0, cfg.qp_position_weight));
  const double wr = std::sqrt(std::max(0.0, cfg.qp_rotation_weight));
  Mat67 jw = solve_jac;
  Vec6 vw = desired_twist;
  jw.topRows<3>() *= wp;
  jw.bottomRows<3>() *= wr;
  vw.head<3>() *= wp;
  vw.tail<3>() *= wr;

  const double smooth = std::max(0.0, cfg.qp_smooth_weight);
  const double sing_scale = compute_adaptive_singularity_damping(solve_jac);
  Mat77 h = jw.transpose() * jw;
  Vec7 prev_dq_eff = in.prev_dq;
  Vec7 g_ns = Vec7::Zero();
  Mat77 p_task = Mat77::Identity();
  bool has_p_task = false;

  if (!qp_anchor_valid_ || !qp_anchor_.allFinite()) {
    for (int i = 0; i < 7; ++i) {
      qp_anchor_[i] = std::clamp(in.q_ref[i], in.q_lower[i], in.q_upper[i]);
    }
    qp_anchor_valid_ = true;
  }

  if (cfg.qp_nullspace_posture_enable) {
    // Compute exact orthogonal task-space projector P_task = Jw^T (Jw Jw^T + 1e-8 I)^-1 Jw ONLY
    // when well-conditioned (sigma_min > 0.025). Guarantees ||Jw * N|| < 1e-5 so nullspace
    // stabilization NEVER leaks into 6-DOF TCP accuracy, while smoothly fading near singularities.
    // Instead of pulling toward a hardcoded sitting posture (which twists the arm backward when
    // switching Cartesian jog axes), we stabilize around a dynamic task-integrated anchor qp_anchor_
    // that starts at the current posture (0 error) and moves 1:1 with deliberate task motion
    // P_task * dq while rejecting high-frequency VR waving nullspace drift.
    Eigen::Matrix<double, 6, 6> jjt = jw * jw.transpose();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eig(jjt, Eigen::EigenvaluesOnly);
    if (eig.info() == Eigen::Success) {
      const double sigma_min = std::sqrt(std::max(0.0, eig.eigenvalues()(0)));
      const double ns_gate = std::clamp((sigma_min - 0.025) / 0.035, 0.0, 1.0);
      if (ns_gate > 0.0) {
        jjt.diagonal().array() += 1e-8;
        const auto jjt_ldlt = jjt.ldlt();
        if (jjt_ldlt.info() == Eigen::Success) {
          const Mat77 p_cand = jw.transpose() * jjt_ldlt.solve(jw);
          if (p_cand.allFinite()) {
            p_task = p_cand;
            has_p_task = true;
            // Project prev_dq into task space so smoothness never acts as a 1-way nullspace
            // flywheel that ratchets J2 upward during rapid elbow-centered reversals.
            prev_dq_eff = (1.0 - ns_gate) * in.prev_dq + ns_gate * (p_task * in.prev_dq);

            const Mat77 n_proj = Mat77::Identity() - p_task;
            const Mat77 n_gram = n_proj.transpose() * n_proj;
            // Orthogonal nullspace kinetic damping (0.25 * N^T N): suppresses elbow wobble toward 0.
            Mat77 h_ns = (0.25 * ns_gate) * n_gram;

            // Motion-gated dynamic-anchor restoring term: strictly 0 when stationary/idle,
            // cancels Lie-bracket holonomy drift during rapid 3D VR waving.
            const double ns_w = ns_gate * std::max(0.0, cfg.qp_nullspace_weight);
            const double motion_gate = std::clamp(vw.norm() / 0.15, 0.0, 1.0);
            Vec7 g_ns_cand = Vec7::Zero();
            if (ns_w > 0.0 && motion_gate > 0.0) {
              const double ns_kp = std::max(0.0, cfg.qp_nullspace_kp);
              Vec7 dq_post = Vec7::Zero();
              for (int i = 0; i < 7; ++i) {
                const double anc_clamped =
                    std::clamp(qp_anchor_[i], in.q_lower[i], in.q_upper[i]);
                dq_post[i] =
                    std::clamp(ns_kp * motion_gate * (anc_clamped - in.q_ref[i]), -1.5, 1.5);
              }
              h_ns += (ns_w * motion_gate) * n_gram;
              g_ns_cand = -(ns_w * motion_gate) * (n_proj.transpose() * (n_proj * dq_post));
            }
            if (h_ns.allFinite() && g_ns_cand.allFinite()) {
              h += h_ns;
              g_ns = g_ns_cand;
            }
          }
        }
      }
    }
  }

  for (int i = 0; i < 7; ++i) {
    const double col_scale = std::max(0.005, h(i, i));
    h(i, i) += smooth + std::max(1e-9, cfg.qp_damping) + sing_scale * col_scale;
  }
  const Vec7 g = -jw.transpose() * vw - smooth * prev_dq_eff + g_ns;

  Vec7 lower, upper;
  compute_joint_velocity_bounds(cfg, in.q_ref, in.q_lower, in.q_upper, in.prev_dq, in.dt, lower,
                                upper);

  Vec7 x = in.prev_dq;
  Eigen::LDLT<Mat77> factor(h);
  if (factor.info() == Eigen::Success) {
    x = factor.solve(-g);
  } else {
    out.valid = false;
    out.converged = false;
    out.q_next = in.q_ref;
    return out;
  }
  for (int i = 0; i < 7; ++i) {
    if (!std::isfinite(lower[i]) || !std::isfinite(upper[i]) || lower[i] > upper[i] + 1e-12) {
      out.valid = false;
      out.converged = false;
      out.q_next = in.q_ref;
      return out;
    }
    x[i] = std::clamp(x[i], lower[i], upper[i]);
  }

  double residual = projected_gradient_residual(h, g, x, lower, upper);
  out.iterations = 1;
  out.converged = residual <= cfg.qp_tolerance;

  if (!out.converged) {
    // Exact match to openarmx_qp_ik/qp_solver.hpp L270-354:
    // Projected Gauss-Seidel + stack-allocated (zero-malloc) Active-Set LDLT polish.
    const double omega = std::clamp(cfg.qp_step, 0.2, 1.5);
    int prev_active_mask = -1;
    for (int k = 0; k < cfg.qp_max_iterations; ++k) {
      for (int i = 0; i < 7; ++i) {
        const double hii = h(i, i);
        if (hii <= 1e-12) continue;
        const double grad_i = h.row(i).dot(x) + g[i];
        const double cand = x[i] - omega * (grad_i / hii);
        x[i] = std::clamp(cand, lower[i], upper[i]);
      }

      int active_mask = 0;
      int free_idx[7];
      int n_free = 0;
      for (int i = 0; i < 7; ++i) {
        if (x[i] <= lower[i] + 1e-12) {
          active_mask |= (1 << (2 * i));
        } else if (x[i] >= upper[i] - 1e-12) {
          active_mask |= (1 << (2 * i + 1));
        } else {
          free_idx[n_free++] = i;
        }
      }
      if (active_mask == prev_active_mask && n_free > 0 && n_free < 7) {
        SubMat h_ff(n_free, n_free);
        SubVec rhs(n_free);
        for (int a = 0; a < n_free; ++a) {
          const int ia = free_idx[a];
          double acc = g[ia];
          for (int j = 0; j < 7; ++j) {
            if (x[j] <= lower[j] + 1e-12 || x[j] >= upper[j] - 1e-12) {
              acc += h(ia, j) * x[j];
            }
          }
          rhs[a] = -acc;
          for (int b = 0; b < n_free; ++b) {
            h_ff(a, b) = h(ia, free_idx[b]);
          }
        }
        Eigen::LDLT<SubMat> sub_factor(h_ff);
        if (sub_factor.info() == Eigen::Success) {
          const SubVec x_free = sub_factor.solve(rhs);
          if (x_free.allFinite()) {
            double alpha = 1.0;
            for (int a = 0; a < n_free; ++a) {
              const int ia = free_idx[a];
              const double d = x_free[a] - x[ia];
              if (d < -1e-12 && x_free[a] < lower[ia]) {
                alpha = std::min(alpha, (lower[ia] - x[ia]) / d);
              } else if (d > 1e-12 && x_free[a] > upper[ia]) {
                alpha = std::min(alpha, (upper[ia] - x[ia]) / d);
              }
            }
            alpha = std::clamp(alpha, 0.0, 1.0);
            for (int a = 0; a < n_free; ++a) {
              const int ia = free_idx[a];
              x[ia] = std::clamp(x[ia] + alpha * (x_free[a] - x[ia]), lower[ia], upper[ia]);
            }
          }
        }
      }
      prev_active_mask = active_mask;

      out.iterations = k + 2;
      if (!x.allFinite()) {
        out.valid = false;
        out.converged = false;
        out.q_next = in.q_ref;
        return out;
      }
      residual = projected_gradient_residual(h, g, x, lower, upper);
      if (residual <= cfg.qp_tolerance) {
        out.converged = true;
        break;
      }
    }
  }

  if (!x.allFinite()) {
    out.valid = false;
    out.converged = false;
    out.q_next = in.q_ref;
    return out;
  }

  for (int i = 0; i < 7; ++i) {
    out.q_next[i] = std::clamp(in.q_ref[i] + x[i] * in.dt, in.q_lower[i], in.q_upper[i]);
    out.dq_next[i] = (out.q_next[i] - in.q_ref[i]) / in.dt;
  }

  // Advance dynamic nullspace anchor strictly along task-space motion (P_task * dq_next),
  // yielding smoothly to actual q_next near singularities or when any joint hits its soft margin
  // so deliberate motions and joint-limit evasions never leave residual pull-back error.
  if (cfg.qp_nullspace_posture_enable) {
    bool hit_pos_margin = false;
    const double eff_margin = std::max(0.02, cfg.position_margin) + 0.005;
    for (int i = 0; i < 7; ++i) {
      const double span = std::max(0.0, in.q_upper[i] - in.q_lower[i]);
      const double m = std::min(eff_margin, 0.45 * span);
      if (out.q_next[i] <= in.q_lower[i] + m || out.q_next[i] >= in.q_upper[i] - m) {
        hit_pos_margin = true;
        break;
      }
    }
    if (has_p_task && !hit_pos_margin) {
      const Vec7 dq_task = p_task * out.dq_next;
      if (dq_task.allFinite()) {
        for (int i = 0; i < 7; ++i) {
          qp_anchor_[i] =
              std::clamp(qp_anchor_[i] + dq_task[i] * in.dt, in.q_lower[i], in.q_upper[i]);
        }
      } else {
        qp_anchor_ = out.q_next;
      }
    } else {
      qp_anchor_ = out.q_next;
    }
  } else {
    qp_anchor_ = out.q_next;
  }

  out.ddq_next.setZero();
  out.valid = true;
  return out;
}

// 1:1 Authentic Port of openarmx_fd_ik (virtual-mass CRBA H(q) + Scherzinger FD)
SolverOutput CartesianSolverEngine::solve_fd(const CartesianSettings &cfg,
                                             const SolverInput &in,
                                             KinematicsDynamics *kin_dyn) {
  SolverOutput out;
  Vec6 virtual_wrench = Vec6::Zero();
  Vec6 ff_cartesian_vel = Vec6::Zero();

  if (in.mode == MotionSource::POSE) {
    const Vec6 err = compute_pose_error_base(in.current_pose, in.target_pose);
    out.pos_error_m = err.head<3>().norm();
    out.rot_error_rad = err.tail<3>().norm();

    const double pos_scale =
        (cfg.fd_max_pos_err_m > 0.0 && out.pos_error_m > cfg.fd_max_pos_err_m &&
         out.pos_error_m > 1e-12)
            ? (cfg.fd_max_pos_err_m / out.pos_error_m)
            : 1.0;
    const double rot_scale =
        (cfg.fd_max_rot_err_rad > 0.0 && out.rot_error_rad > cfg.fd_max_rot_err_rad &&
         out.rot_error_rad > 1e-12)
            ? (cfg.fd_max_rot_err_rad / out.rot_error_rad)
            : 1.0;
    virtual_wrench.head<3>() = err.head<3>() * (pos_scale * cfg.fd_stiffness_linear);
    virtual_wrench.tail<3>() = err.tail<3>() * (rot_scale * cfg.fd_stiffness_angular);
    ff_cartesian_vel = in.pose_feedforward_twist;
  } else if (in.mode == MotionSource::TWIST) {
    const Vec6 v_cur = in.jacobian_base * fd_velocity_;
    const Vec6 v_des = clamp_cartesian_twist(in.target_twist_base, cfg.max_cartesian_linear_speed,
                                             cfg.max_cartesian_angular_speed);
    const Vec6 v_err = v_des - v_cur;
    virtual_wrench.head<3>() = 25.0 * v_err.head<3>();
    virtual_wrench.tail<3>() = 20.0 * v_err.tail<3>();
    ff_cartesian_vel = v_des;
  }

  // Native Forward-Dynamics admittance: add external wrench directly to virtual end-effector force.
  if (cfg.wrench_admittance_enable && in.ext_wrench_base.allFinite()) {
    virtual_wrench += in.ext_wrench_base;
  }

  const Mat67 &jac = in.jacobian_base;

  // Exact match to openarmx_fd_ik.cpp L899-920: virtual-mass CRBA inertia H(q) + isotropic reg.
  Mat77 h = Mat77::Zero();
  if (kin_dyn != nullptr && kin_dyn->configured()) {
    kin_dyn->compute_fd_inertia(in.q_ref, h);
  } else {
    // Fallback for synthetic Jacobian unit tests without a Pinocchio URDF model
    h = jac.transpose() * jac;
    h.diagonal().array() += std::max(0.01, cfg.fd_virtual_inertia) * 0.02;
  }

  const double base_sq = std::max(1e-8, cfg.fd_velocity_reg * cfg.fd_velocity_reg);
  const double adaptive_reg_sq = compute_fd_adaptive_reg_sq(jac, cfg.fd_velocity_reg);
  h.diagonal().array() += 1e-3 + 0.25 * (adaptive_reg_sq - base_sq);

  Eigen::LDLT<Mat77> h_ldlt(h);
  if (h_ldlt.info() != Eigen::Success) {
    out.valid = false;
    out.converged = false;
    out.q_next = in.q_ref;
    return out;
  }
  const Vec7 acceleration = h_ldlt.solve(jac.transpose() * virtual_wrench);

  Eigen::Matrix<double, 6, 6> task_inertia = jac * jac.transpose();
  task_inertia.diagonal().array() += adaptive_reg_sq;
  const auto task_ldlt = task_inertia.ldlt();
  Vec7 feedforward_velocity = Vec7::Zero();
  if (task_ldlt.info() == Eigen::Success) {
    feedforward_velocity = jac.transpose() * task_ldlt.solve(ff_cartesian_vel);
  }

  Eigen::Matrix<double, 6, 6> null_proj_mat = jac * jac.transpose();
  null_proj_mat.diagonal().array() += 1e-4;
  const auto null_ldlt = null_proj_mat.ldlt();
  Vec7 qdot_null = Vec7::Zero();
  if (null_ldlt.info() == Eigen::Success) {
    qdot_null = fd_velocity_ - jac.transpose() * null_ldlt.solve(jac * fd_velocity_);
  }

  if (!acceleration.allFinite() || !feedforward_velocity.allFinite() || !qdot_null.allFinite()) {
    out.valid = false;
    out.converged = false;
    out.q_next = in.q_ref;
    return out;
  }

  // Exact match to openarmx_fd_ik.cpp L937-980
  const double step_damping = frequency_independent_damping(cfg.fd_damping_250hz, in.dt);
  for (int i = 0; i < 7; ++i) {
    const double safe_amax = cfg.amax[i] * (1.0 - 1e-5);
    const double safe_vmax = cfg.vmax[i] * (1.0 - 1e-7);
    double acc = acceleration[i];
    acc += cfg.fd_velocity_tracking_gain * (feedforward_velocity[i] - fd_velocity_[i]);
    acc -= cfg.fd_nullspace_damping_gain * qdot_null[i];
    if (cfg.acceleration_limit_enable) {
      acc = clamp_finite(acc, -safe_amax, safe_amax);
    }
    if (cfg.jerk_limit_enable) {
      acc = clamp_finite(acc, fd_accel_[i] - cfg.jmax[i] * in.dt,
                         fd_accel_[i] + cfg.jmax[i] * in.dt);
    }
    double velocity = (fd_velocity_[i] + acc * in.dt) * step_damping;
    if (cfg.acceleration_limit_enable) {
      velocity = clamp_finite(velocity, fd_velocity_[i] - safe_amax * in.dt,
                              fd_velocity_[i] + safe_amax * in.dt);
    }
    if (cfg.velocity_limit_enable) {
      velocity = clamp_finite(velocity, -safe_vmax, safe_vmax);
    }
    double position = in.q_ref[i] + velocity * in.dt;

    if (cfg.tracking_leash_enable && in.has_measured_q) {
      const double leash_lo = in.measured_q[i] - cfg.tracking_leash_rad[i];
      const double leash_hi = in.measured_q[i] + cfg.tracking_leash_rad[i];
      if (position < leash_lo) {
        position = leash_lo;
        if (velocity < 0.0) velocity = 0.0;
      } else if (position > leash_hi) {
        position = leash_hi;
        if (velocity > 0.0) velocity = 0.0;
      }
    }

    position = std::clamp(position, in.q_lower[i], in.q_upper[i]);
    if ((position <= in.q_lower[i] && velocity < 0.0) ||
        (position >= in.q_upper[i] && velocity > 0.0)) {
      velocity = 0.0;
    }

    out.q_next[i] = position;
    out.dq_next[i] = velocity;
    out.ddq_next[i] = (velocity - fd_velocity_[i]) / in.dt;
    if (cfg.acceleration_limit_enable) {
      out.ddq_next[i] = clamp_finite(out.ddq_next[i], -safe_amax, safe_amax);
    }
  }

  fd_velocity_ = out.dq_next;
  fd_accel_ = out.ddq_next;
  out.iterations = 1;
  out.valid = out.q_next.allFinite() && out.dq_next.allFinite() && out.ddq_next.allFinite();
  out.converged = out.valid;
  return out;
}

// Exact 1:1 port of openarmx_qp_ik/include/openarmx_qp_ik/qp_solver.hpp L455-554
// Zero-iteration instantaneous Jacobian realizability & axis-decoupling gate (< 1.5 us, zero alloc).
bool strict_step_realizable(const Mat67 &jac,
                            const Vec6 &raw_pose_err,
                            const Vec7 &q_cur,
                            const Vec7 &q_lower,
                            const Vec7 &q_upper,
                            double position_margin,
                            double &out_along_ratio,
                            double &out_ortho_ratio) {
  out_along_ratio = 1.0;
  out_ortho_ratio = 0.0;
  if (!jac.allFinite() || !raw_pose_err.allFinite() || !q_cur.allFinite()) {
    out_along_ratio = 0.0;
    return false;
  }

  constexpr double kRotMetricScale = 0.25;  // 1 rad * 0.25 m/rad = 0.25 m
  Vec6 d_scaled;
  d_scaled.head<3>() = raw_pose_err.head<3>();
  d_scaled.tail<3>() = kRotMetricScale * raw_pose_err.tail<3>();
  const double d_norm = d_scaled.norm();
  if (d_norm <= 1e-7) {
    return true;
  }

  constexpr double kProbeStep = 5e-4;
  const double step_len = kProbeStep;
  const Vec6 dx = (step_len / d_norm) * d_scaled;

  Mat67 j_scaled = jac;
  j_scaled.bottomRows<3>() *= kRotMetricScale;

  Vec7 lo_dq = Vec7::Zero();
  Vec7 hi_dq = Vec7::Zero();
  const double effective_margin = std::max(0.015, position_margin);
  for (int i = 0; i < 7; ++i) {
    const double span = std::max(0.0, q_upper[i] - q_lower[i]);
    const double margin = std::min(effective_margin, 0.45 * span);
    const double safe_lo = std::min(q_cur[i], q_lower[i] + margin);
    const double safe_hi = std::max(q_cur[i], q_upper[i] - margin);
    lo_dq[i] = safe_lo - q_cur[i];
    hi_dq[i] = safe_hi - q_cur[i];
  }

  Vec7 dq = Vec7::Zero();
  std::array<bool, 7> free_joint{true, true, true, true, true, true, true};
  constexpr double kReg = 1e-8;

  for (int pass = 0; pass < 6; ++pass) {
    Mat67 j_free = Mat67::Zero();
    Vec6 rhs = dx;
    int n_free = 0;
    for (int i = 0; i < 7; ++i) {
      if (free_joint[static_cast<size_t>(i)]) {
        j_free.col(i) = j_scaled.col(i);
        ++n_free;
      } else {
        rhs -= j_scaled.col(i) * dq[i];
      }
    }
    if (n_free == 0) {
      break;
    }
    Eigen::Matrix<double, 6, 6> a = j_free * j_free.transpose();
    a.diagonal().array() += kReg;
    const Vec7 dq_free = j_free.transpose() * a.ldlt().solve(rhs);
    if (!dq_free.allFinite()) {
      out_along_ratio = 0.0;
      return false;
    }
    bool any_clamped = false;
    for (int i = 0; i < 7; ++i) {
      if (!free_joint[static_cast<size_t>(i)]) continue;
      if (dq_free[i] < lo_dq[i] - 1e-12) {
        dq[i] = lo_dq[i];
        free_joint[static_cast<size_t>(i)] = false;
        any_clamped = true;
      } else if (dq_free[i] > hi_dq[i] + 1e-12) {
        dq[i] = hi_dq[i];
        free_joint[static_cast<size_t>(i)] = false;
        any_clamped = true;
      } else {
        dq[i] = dq_free[i];
      }
    }
    if (!any_clamped) {
      break;
    }
  }

  const Vec6 dx_ach = j_scaled * dq;
  out_along_ratio = dx.dot(dx_ach) / (step_len * step_len);
  const Vec6 dx_ortho = dx_ach - out_along_ratio * dx;
  out_ortho_ratio = dx_ortho.norm() / step_len;

  constexpr double kMinAlongRatio = 0.92;
  constexpr double kMaxOrthoRatio = 0.035;
  return out_along_ratio >= kMinAlongRatio && out_ortho_ratio <= kMaxOrthoRatio;
}

}  // namespace openarmx_cartesian_controller
