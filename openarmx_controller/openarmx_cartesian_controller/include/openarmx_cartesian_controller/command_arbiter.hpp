#pragma once

#include "openarmx_cartesian_controller/types.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace openarmx_cartesian_controller {

struct ArbitratedCommand {
  MotionSource active_source{MotionSource::NONE};
  Iso smoothed_target_pose{Iso::Identity()};
  Vec6 pose_feedforward_twist{Vec6::Zero()};
  Vec6 target_twist_base{Vec6::Zero()};
  Vec6 ext_wrench_base{Vec6::Zero()};
  bool pose_fresh{false};
  bool twist_fresh{false};
  bool wrench_fresh{false};
  bool conflict_detected{false};
  bool jump_rejected{false};
};

// RT-safe state machine that arbitrates default-open Pose, Twist, and Wrench channels:
// - Pose & Twist are mutually exclusive motion sources with active-source lock & watchdog release.
// - Pose mode estimates filtered feedforward Cartesian velocity with inter-frame hold so 50-90 Hz
//   VR or RViz Jog inputs never create a staircase sawtooth in the 250 Hz RT loop.
// - Wrench is an additive channel with independent watchdog auto-zero & hard force/torque clamp.
class CommandArbiter {
 public:
  void reset(const Iso &current_pose, double now_steady_s) {
    active_source_ = MotionSource::NONE;
    smoothed_pose_ = current_pose;
    last_accepted_pose_ = current_pose;
    has_accepted_pose_ = false;
    pose_ff_twist_.setZero();
    prev_pose_arrival_s_ = 0.0;
    last_input_dt_s_ = 0.0;
    active_twist_.setZero();
    activation_time_s_ = now_steady_s;
    last_pose_seq_ = 0;
    conflict_count_ = 0;
    jump_reject_count_ = 0;
  }

  ArbitratedCommand evaluate(const CartesianSettings &cfg,
                             const PoseCommand &pose_cmd,
                             const TwistCommand &twist_cmd,
                             const WrenchCommand &wrench_cmd,
                             const Iso &current_pose,
                             double now_steady_s,
                             double dt) {
    ArbitratedCommand out;
    out.smoothed_target_pose = smoothed_pose_;

    const bool pose_fresh =
        pose_cmd.valid && pose_cmd.arrival_steady_s >= activation_time_s_ &&
        (now_steady_s - pose_cmd.arrival_steady_s) <= cfg.command_timeout_s &&
        is_finite_iso(pose_cmd.target);

    const bool twist_fresh =
        twist_cmd.valid && twist_cmd.arrival_steady_s >= activation_time_s_ &&
        (now_steady_s - twist_cmd.arrival_steady_s) <= cfg.command_timeout_s &&
        twist_cmd.twist.allFinite();

    const bool wrench_fresh =
        wrench_cmd.valid && wrench_cmd.arrival_steady_s >= activation_time_s_ &&
        (now_steady_s - wrench_cmd.arrival_steady_s) <= cfg.wrench_timeout_s &&
        wrench_cmd.wrench.allFinite();

    out.pose_fresh = pose_fresh;
    out.twist_fresh = twist_fresh;
    out.wrench_fresh = wrench_fresh;

    // 1. Additive wrench channel (independent watchdog + hard clamp + frame conversion)
    if (wrench_fresh) {
      Vec6 w = wrench_cmd.wrench;
      if (wrench_cmd.frame == ReferenceFrame::TIP) {
        w.head<3>() = current_pose.linear() * wrench_cmd.wrench.head<3>();
        w.tail<3>() = current_pose.linear() * wrench_cmd.wrench.tail<3>();
      }
      const double f_norm = w.head<3>().norm();
      if (cfg.max_wrench_force > 0.0 && f_norm > cfg.max_wrench_force) {
        w.head<3>() *= (cfg.max_wrench_force / f_norm);
      }
      const double t_norm = w.tail<3>().norm();
      if (cfg.max_wrench_torque > 0.0 && t_norm > cfg.max_wrench_torque) {
        w.tail<3>() *= (cfg.max_wrench_torque / t_norm);
      }
      out.ext_wrench_base = w;
    } else {
      out.ext_wrench_base.setZero();
    }

    // 2. Motion source arbitration (Pose vs Twist mutual exclusion)
    if (pose_fresh && twist_fresh) {
      // Both channels are actively streaming simultaneously: refuse blending, hold safely!
      out.conflict_detected = true;
      ++conflict_count_;
      active_twist_.setZero();
      pose_ff_twist_.setZero();
      out.active_source = MotionSource::NONE;
      out.target_twist_base.setZero();
      return out;
    }

    const double vel_decay = std::exp(-dt / 0.02);

    if (pose_fresh) {
      if (active_source_ != MotionSource::POSE) {
        // Switching into Pose mode: seed smoothed target at current TCP pose for bumpless entry.
        smoothed_pose_ = current_pose;
        last_accepted_pose_ = current_pose;
        has_accepted_pose_ = false;
        pose_ff_twist_.setZero();
        prev_pose_arrival_s_ = 0.0;
        last_input_dt_s_ = 0.0;
        active_twist_.setZero();
        active_source_ = MotionSource::POSE;
      }

      Iso candidate = pose_cmd.target;
      const bool new_pose_sample = (pose_cmd.sequence != last_pose_seq_);
      if (new_pose_sample) {
        last_pose_seq_ = pose_cmd.sequence;
        const Iso prev_ref = has_accepted_pose_ ? last_accepted_pose_ : current_pose;
        bool accepted = true;
        if (cfg.pose_jump_guard_enable) {
          const Vec6 jump_err = compute_pose_error_base(prev_ref, candidate);
          const double dp = jump_err.head<3>().norm();
          const double dr = jump_err.tail<3>().norm();
          if (dp > cfg.max_pose_jump_pos_m || dr > cfg.max_pose_jump_rot_rad) {
            out.jump_rejected = true;
            ++jump_reject_count_;
            accepted = false;
            candidate = has_accepted_pose_ ? last_accepted_pose_ : smoothed_pose_;
            pose_ff_twist_.setZero();
          }
        }
        if (accepted) {
          if (cfg.pose_feedforward_enable && has_accepted_pose_ && prev_pose_arrival_s_ > 0.0) {
            const double input_dt = pose_cmd.arrival_steady_s - prev_pose_arrival_s_;
            if (std::isfinite(input_dt) && input_dt > 1e-4 && input_dt <= cfg.command_timeout_s) {
              // Guard against sub-millisecond OS/DDS packet bunching (e.g. two 250 Hz frames
              // arriving 0.4-0.7 ms apart) that would otherwise fabricate >10 m/s velocity spikes.
              const double effective_dt = std::max(input_dt, 0.004);
              Vec6 raw_vel = compute_pose_error_base(prev_ref, candidate) / effective_dt;
              if (!raw_vel.allFinite()) {
                raw_vel.setZero();
              } else {
                // Only reject physically impossible timestamp spikes; do NOT artificially throttle
                // normal VR/teleop velocities (exact match to legacy openarmx_qp_ik / openarmx_fd_ik).
                const double lin_n = raw_vel.head<3>().norm();
                if (lin_n > 5.0) {
                  raw_vel.head<3>() *= (5.0 / lin_n);
                }
                const double ang_n = raw_vel.tail<3>().norm();
                if (ang_n > 15.0) {
                  raw_vel.tail<3>() *= (15.0 / ang_n);
                }
              }
              if (cfg.input_velocity_cutoff_hz > 0.0) {
                const double alpha = std::clamp(
                    1.0 - std::exp(-2.0 * M_PI * cfg.input_velocity_cutoff_hz * input_dt),
                    0.0, 1.0);
                pose_ff_twist_ += alpha * (raw_vel - pose_ff_twist_);
              } else {
                pose_ff_twist_ = raw_vel;
              }
              last_input_dt_s_ = effective_dt;
            }
          }
          last_accepted_pose_ = candidate;
          prev_pose_arrival_s_ = pose_cmd.arrival_steady_s;
          has_accepted_pose_ = true;
        }
      } else {
        candidate = has_accepted_pose_ ? last_accepted_pose_ : smoothed_pose_;
        // Hold feedforward velocity across normal periodic inter-frame gaps
        // (50-90 Hz VR or RViz jog); decay only if incoming frames stall.
        const double sample_age = std::max(0.0, now_steady_s - pose_cmd.arrival_steady_s);
        const double stall_threshold = std::max(1.5 * last_input_dt_s_, 0.035);
        if (!cfg.pose_feedforward_enable || sample_age > stall_threshold) {
          pose_ff_twist_ *= vel_decay;
        }
      }

      // Pass jump-guarded pose target directly to the solver without artificial Cartesian
      // throttling (exact match to legacy openarmx_teleop_ik / openarmx_qp_ik / openarmx_fd_ik).
      smoothed_pose_ = candidate;
      out.active_source = MotionSource::POSE;
      out.smoothed_target_pose = smoothed_pose_;
      out.pose_feedforward_twist = cfg.pose_feedforward_enable ? pose_ff_twist_ : Vec6::Zero();
      return out;
    }

    if (twist_fresh) {
      if (active_source_ != MotionSource::TWIST) {
        active_source_ = MotionSource::TWIST;
        smoothed_pose_ = current_pose;
        has_accepted_pose_ = false;
        pose_ff_twist_.setZero();
        prev_pose_arrival_s_ = 0.0;
      }
      Vec6 tw = twist_cmd.twist;
      if (twist_cmd.frame == ReferenceFrame::TIP) {
        tw.head<3>() = current_pose.linear() * twist_cmd.twist.head<3>();
        tw.tail<3>() = current_pose.linear() * twist_cmd.twist.tail<3>();
      }
      active_twist_ = tw;
      out.active_source = MotionSource::TWIST;
      out.target_twist_base = active_twist_;
      return out;
    }

    // 3. Neither motion source is fresh: watchdog release & smooth stop
    pose_ff_twist_.setZero();
    prev_pose_arrival_s_ = 0.0;
    if (active_source_ == MotionSource::TWIST) {
      const double decay = std::exp(-std::max(1.0, cfg.twist_decay_rate) * dt);
      active_twist_ *= decay;
      if (active_twist_.norm() < 1e-4) {
        active_twist_.setZero();
        active_source_ = MotionSource::NONE;
        smoothed_pose_ = current_pose;
        out.active_source = MotionSource::NONE;
      } else {
        out.active_source = MotionSource::TWIST;
        out.target_twist_base = active_twist_;
      }
      return out;
    }

    // Hold last safe pose (or idle at current pose if only wrench admittance is active)
    if (active_source_ == MotionSource::POSE) {
      active_source_ = MotionSource::NONE;
    }
    smoothed_pose_ = current_pose;
    has_accepted_pose_ = false;
    out.active_source = MotionSource::NONE;
    out.smoothed_target_pose = smoothed_pose_;
    return out;
  }

  uint64_t conflict_count() const { return conflict_count_; }
  uint64_t jump_reject_count() const { return jump_reject_count_; }

 private:
  MotionSource active_source_{MotionSource::NONE};
  Iso smoothed_pose_{Iso::Identity()};
  Iso last_accepted_pose_{Iso::Identity()};
  bool has_accepted_pose_{false};
  Vec6 pose_ff_twist_{Vec6::Zero()};
  double prev_pose_arrival_s_{0.0};
  double last_input_dt_s_{0.0};
  Vec6 active_twist_{Vec6::Zero()};
  double activation_time_s_{0.0};
  uint64_t last_pose_seq_{0};
  uint64_t conflict_count_{0};
  uint64_t jump_reject_count_{0};
};

}  // namespace openarmx_cartesian_controller
