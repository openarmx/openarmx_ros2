#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace openarmx_cartesian_controller {

using Vec3 = Eigen::Vector3d;
using Vec6 = Eigen::Matrix<double, 6, 1>;
using Vec7 = Eigen::Matrix<double, 7, 1>;
using Mat67 = Eigen::Matrix<double, 6, 7>;
using Mat77 = Eigen::Matrix<double, 7, 7>;
using Iso = Eigen::Isometry3d;

enum class SolverType : int {
  DLS = 0,
  QP = 1,
  FD = 2,
};

enum class ResponseMode : int {
  PRECISION = 0,
  FAST = 1,
};

enum class NonconvergedPolicy : int {
  BEST_EFFORT = 0,
  HOLD_LAST = 1,
  STRICT = 2,
};

enum class MotionSource : int {
  NONE = 0,
  POSE = 1,
  TWIST = 2,
};

enum class ReferenceFrame : int {
  BASE = 0,
  TIP = 1,
};

struct ElbowGeometry {
  bool valid{false};
  Vec3 p_shoulder{Vec3::Zero()};
  Vec3 p_elbow{Vec3::Zero()};
  Vec3 p_tcp{Vec3::Zero()};
};

struct PoseCommand {
  bool valid{false};
  Iso target{Iso::Identity()};
  double arrival_steady_s{0.0};
  uint64_t sequence{0};
};

struct TwistCommand {
  bool valid{false};
  Vec6 twist{Vec6::Zero()};  // [vx, vy, vz, wx, wy, wz]
  ReferenceFrame frame{ReferenceFrame::BASE};
  double arrival_steady_s{0.0};
  uint64_t sequence{0};
};

struct WrenchCommand {
  bool valid{false};
  Vec6 wrench{Vec6::Zero()};  // [fx, fy, fz, tx, ty, tz]
  ReferenceFrame frame{ReferenceFrame::BASE};
  double arrival_steady_s{0.0};
  uint64_t sequence{0};
};

struct CartesianSettings {
  SolverType solver_type{SolverType::QP};
  ResponseMode response_mode{ResponseMode::PRECISION};
  NonconvergedPolicy nonconverged_policy{NonconvergedPolicy::BEST_EFFORT};
  int max_fallback_cycles{8};

  // MIT gains (original quiet defaults), dynamics feedforward & band-limited closed-loop compensation
  Vec7 kp{(Vec7() << 150.0, 150.0, 150.0, 150.0, 50.0, 50.0, 50.0).finished()};
  Vec7 kd{(Vec7() << 15.0, 15.0, 20.0, 15.0, 2.5, 2.5, 2.5).finished()};
  bool rnea_enable{true};
  bool rnea_acceleration_enable{true};
  double feedforward_scale{0.8};
  bool ff_limit_enable{true};
  bool ff_slew_enable{true};
  Vec7 ff_max{(Vec7() << 20.0, 20.0, 7.0, 7.0, 2.0, 2.0, 2.0).finished()};
  Vec7 ff_rate{(Vec7() << 8.0, 8.0, 4.0, 4.0, 2.0, 2.0, 2.0).finished()};
  Vec3 gravity{0.0, 0.0, -9.81};
  bool mit_tracking_comp_enable{true};
  Vec7 tracking_kp{(Vec7() << 280.0, 280.0, 180.0, 160.0, 70.0, 70.0, 70.0).finished()};
  Vec7 tracking_ki{(Vec7() << 400.0, 400.0, 260.0, 240.0, 90.0, 90.0, 90.0).finished()};
  Vec7 tracking_i_limit{(Vec7() << 6.0, 6.0, 3.5, 3.5, 1.2, 1.2, 1.2).finished()};
  double tracking_i_leak_s{4.0};
  Vec7 tracking_kv{(Vec7() << 14.0, 14.0, 6.0, 0.0, 0.0, 0.0, 0.0).finished()};
  double tracking_kv_cutoff_hz{10.0};
  Vec7 friction_coulomb{(Vec7() << 0.45, 0.30, 0.22, 0.35, 0.08, 0.10, 0.08).finished()};
  double friction_vel_eps{0.015};
  bool cogging_comp_enable{true};
  Vec7 cogging_cycles_per_rev{(Vec7() << 189.0, 189.0, 189.0, 189.0, 140.0, 140.0, 140.0).finished()};
  Vec7 cogging_adapt_gain{(Vec7() << 120.0, 100.0, 60.0, 60.0, 25.0, 25.0, 35.0).finished()};
  Vec7 cogging_torque_limit{(Vec7() << 1.8, 1.5, 0.8, 0.8, 0.25, 0.25, 0.40).finished()};
  double cogging_leak_s{15.0};

  // Speed mode outer feedback
  double speed_kout{10.0};

  // Joint limits & 2nd-order critically damped output shaper (1:1 match to legacy openarmx_ik precision defaults)
  bool velocity_limit_enable{true};
  bool acceleration_limit_enable{true};
  bool jerk_limit_enable{false};
  Vec7 vmax{(Vec7() << 2.5, 2.5, 3.0, 3.0, 3.5, 3.5, 3.5).finished()};
  Vec7 amax{(Vec7() << 10.0, 10.0, 12.0, 12.0, 14.0, 14.0, 14.0).finished()};
  Vec7 jmax{(Vec7() << 50.0, 50.0, 50.0, 50.0, 50.0, 50.0, 50.0).finished()};
  double position_margin{0.02};

  bool output_shaping_enable{true};
  double shaping_frequency{8.0};
  double shaping_damping{1.0};

  // Physical feedback tracking leash & step jump guard (1:1 match to legacy openarmx_ik)
  bool tracking_leash_enable{true};
  Vec7 tracking_leash_rad{(Vec7() << 0.22, 0.22, 0.25, 0.25, 0.32, 0.32, 0.32).finished()};
  double max_single_tick_step_rad{0.15};

  // Channel watchdogs & Twist safety limits (note: max_cartesian_*_speed applies ONLY to ~/target_twist)
  double command_timeout_s{0.20};
  double wrench_timeout_s{0.15};
  bool pose_jump_guard_enable{true};
  double max_pose_jump_pos_m{0.35};
  double max_pose_jump_rot_rad{1.50};
  double max_cartesian_linear_speed{0.50};
  double max_cartesian_angular_speed{1.50};
  double twist_decay_rate{12.0};
  bool pose_feedforward_enable{true};
  double input_velocity_cutoff_hz{6.0};
  double max_pos_fb_err_m{0.08};
  double max_rot_fb_err_rad{0.35};
  bool elbow_singularity_reg_enable{true};

  // Pose error feedback gains (QP CLIK)
  double pose_kp_linear{8.0};
  double pose_kp_angular{6.0};

  // Original DLS (openarmx_teleop_ik position-level multi-iteration IK) parameters
  double dls_damping{0.02};
  int dls_iterations{6};
  double dls_step{0.5};
  double dls_tolerance{1e-4};
  double dls_max_iter_joint_step{0.15};

  // Original QP (openarmx_qp_ik PGS + Active-Set LDLT polish) parameters
  double qp_position_weight{1.0};
  double qp_rotation_weight{0.35};
  double qp_smooth_weight{0.08};
  double qp_damping{0.001};
  double qp_step{0.8};
  double qp_tolerance{1e-4};
  int qp_max_iterations{40};
  // Orthogonal dynamic task-following nullspace stabilizer & anti-ratchet smoothness for 7-DOF QP:
  // Projects smoothness prev_dq into task space, applies strong orthogonal nullspace velocity
  // damping, and tracks a dynamic task-integrated anchor (seeded at current posture, never a fixed
  // sitting pose) to prevent VR waving elbow drift with zero pull-back on axis switches.
  bool qp_nullspace_posture_enable{true};
  double qp_nullspace_weight{0.12};
  double qp_nullspace_kp{2.5};
  Vec7 qp_posture_nominal{(Vec7() << 0.0, 0.08, 0.0, 1.40, 0.0, 0.0, 0.0).finished()};
  Vec7 qp_posture_weights{(Vec7() << 0.4, 3.0, 0.0, 0.8, 0.4, 1.0, 0.4).finished()};

  // Original FD (openarmx_fd_ik virtual-mass CRBA H(q) dynamics) parameters
  double fd_stiffness_linear{160.0};
  double fd_stiffness_angular{120.0};
  double fd_damping_250hz{0.96};
  double fd_virtual_inertia{0.10};
  double fd_max_pos_err_m{0.08};
  double fd_max_rot_err_rad{0.35};
  double fd_velocity_tracking_gain{12.0};
  double fd_velocity_reg{0.02};
  double fd_nullspace_damping_gain{18.0};

  // Wrench / Admittance secondary-development parameters
  // Default: virtual admittance ON (safe), direct MIT torque feedforward OFF (opt-in)
  bool wrench_admittance_enable{true};
  bool wrench_effort_feedforward_enable{false};
  double admittance_linear_gain{0.004};   // m/s per N
  double admittance_angular_gain{0.02};   // rad/s per Nm
  double max_wrench_force{30.0};          // N
  double max_wrench_torque{8.0};          // Nm
  double wrench_ff_scale{1.0};

  // Read-only commanded JointState mirror publish rate (Hz; 0 disables)
  double command_state_publish_rate{100.0};
};

// Apply orthogonal dynamic response preset (1:1 match to legacy precision defaults vs fast parameter overrides).
inline void apply_response_mode_preset(ResponseMode mode, CartesianSettings &cfg) {
  cfg.response_mode = mode;
  cfg.output_shaping_enable = true;
  cfg.velocity_limit_enable = true;
  cfg.acceleration_limit_enable = true;
  cfg.jerk_limit_enable = false;
  if (mode == ResponseMode::FAST) {
    cfg.vmax << 4.5, 4.5, 6.0, 6.0, 9.9, 9.9, 9.9;
    cfg.amax << 25.0, 25.0, 30.0, 30.0, 35.0, 35.0, 35.0;
    cfg.shaping_frequency = 26.0;
    cfg.shaping_damping = 0.90;
    cfg.input_velocity_cutoff_hz = 18.0;
    cfg.dls_iterations = 10;
    cfg.pose_kp_linear = 18.0;
    cfg.pose_kp_angular = 15.0;
    cfg.qp_smooth_weight = 0.02;
    cfg.fd_stiffness_linear = 240.0;
    cfg.fd_stiffness_angular = 180.0;
    cfg.fd_damping_250hz = 0.94;
    cfg.fd_velocity_tracking_gain = 18.0;
  } else {
    cfg.vmax << 2.5, 2.5, 3.0, 3.0, 3.5, 3.5, 3.5;
    cfg.amax << 10.0, 10.0, 12.0, 12.0, 14.0, 14.0, 14.0;
    cfg.shaping_frequency = 8.0;
    cfg.shaping_damping = 1.0;
    cfg.input_velocity_cutoff_hz = 6.0;
    cfg.dls_iterations = 6;
    cfg.pose_kp_linear = 8.0;
    cfg.pose_kp_angular = 6.0;
    cfg.qp_smooth_weight = 0.08;
    cfg.fd_stiffness_linear = 160.0;
    cfg.fd_stiffness_angular = 120.0;
    cfg.fd_damping_250hz = 0.96;
    cfg.fd_velocity_tracking_gain = 12.0;
  }
}

struct FeedforwardLimiter {
  Vec7 previous{Vec7::Zero()};

  void reset() { previous.setZero(); }
  void seed(int i, double value) { previous[i] = value; }

  double step(int i, double target, double dt, bool limit_enable, double amplitude,
              bool slew_enable, double rate, double hard_limit) {
    double capped = limit_enable ? std::clamp(target, -amplitude, amplitude) : target;
    double shaped = slew_enable
                        ? previous[i] + std::clamp(capped - previous[i], -rate * dt, rate * dt)
                        : capped;
    if (limit_enable) {
      shaped = std::clamp(shaped, -amplitude, amplitude);
    }
    previous[i] = std::clamp(shaped, -hard_limit, hard_limit);
    return previous[i];
  }
};

inline bool is_finite_iso(const Iso &iso) {
  return iso.linear().allFinite() && iso.translation().allFinite();
}

// Bidirectional adaptive scaling factor for host-side 250 Hz MIT tracking compensation
// relative to each joint's startup nominal (Kp, Kd):
// - Downward (< 1.0): smoothly attenuates to 0.0 once kd_ratio <= 0.25 (or kp_ratio -> 0),
//   eliminating 250 Hz P+I phase-margin instability when motor-side 20 kHz Kd/Kp is lowered.
// - Upward (> 1.0): smoothly scales up to 1.5x ONLY when BOTH kp_ratio > 1.0 and kd_ratio > 1.0
//   (matching motor-side damping), bounded by 1.5x to stay safely within 250 Hz Nyquist margin.
inline double compute_mit_comp_gain_scale_target(double kp, double kd, double nominal_kp,
                                                 double nominal_kd) {
  if (!std::isfinite(kp) || !std::isfinite(kd) || kp < 0.0 || kd < 0.0) {
    return 0.0;
  }
  const double kp_ratio = (nominal_kp > 1e-6) ? (kp / nominal_kp) : 1.0;
  const double kd_ratio = (nominal_kd > 1e-6) ? (kd / nominal_kd) : 1.0;
  if (kp_ratio >= 1.0 && kd_ratio >= 1.0) {
    return std::clamp(std::min(kp_ratio, kd_ratio), 1.0, 1.5);
  }
  const double kd_gate = std::clamp((kd_ratio - 0.25) / 0.75, 0.0, 1.0);
  const double kp_gate = std::clamp(kp_ratio, 0.0, 1.0);
  return std::min(kd_gate, kp_gate);
}

inline double smooth_mit_comp_gain_scale(double current_scale, double target_scale, double dt,
                                         double tau_s = 0.15) {
  if (!std::isfinite(current_scale) || !std::isfinite(target_scale)) {
    return 0.0;
  }
  if (!std::isfinite(dt) || dt <= 0.0 || tau_s <= 1e-6) {
    return target_scale;
  }
  const double alpha = std::clamp(1.0 - std::exp(-dt / tau_s), 0.0, 1.0);
  return current_scale + alpha * (target_scale - current_scale);
}

inline Vec6 compute_pose_error_base(const Iso &current, const Iso &target) {
  Vec6 err = Vec6::Zero();
  err.head<3>() = target.translation() - current.translation();
  const Eigen::Matrix3d r_err = target.linear() * current.linear().transpose();
  Eigen::AngleAxisd aa(r_err);
  double angle = aa.angle();
  if (!std::isfinite(angle) || !aa.axis().allFinite()) {
    angle = 0.0;
  }
  if (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  if (std::abs(angle) > 1e-9) {
    err.tail<3>() = aa.axis() * angle;
  }
  return err;
}

}  // namespace openarmx_cartesian_controller
