#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace openarmx_cartesian_controller {

struct ShapeLimits {
  bool velocity{true};
  bool acceleration{true};
  bool jerk{false};
  double vmax{2.5};
  double amax{10.0};
  double jmax{50.0};
  double wn{8.0};
  double zeta{1.0};
};

// Battle-tested 2nd-order critically damped discrete joint shaper with
// braking-distance lookahead (zero overshoot) and exact limit-wall velocity sync.
// Zero heap allocation; RT-safe at 250 Hz+.
struct AxisReference {
  double q{0.0};
  double dq{0.0};
  double ddq{0.0};
  uint32_t limit_flags{0};

  void reset(double measured) {
    q = measured;
    dq = 0.0;
    ddq = 0.0;
    limit_flags = 0;
  }

  void step(double target, double dt, const ShapeLimits &l, double lo, double hi) {
    limit_flags = 0;
    if (!std::isfinite(dt) || dt <= 0.0 || dt > 0.1 || !std::isfinite(target)) {
      return;
    }
    target = std::clamp(target, lo, hi);
    const double error = target - q;
    double a = l.wn * l.wn * error - 2.0 * l.zeta * l.wn * dq;

    // Keep a tiny relative margin inside amax/vmax so discrete finite-difference
    // reconstruction ((q_next - q)/dt - dq)/dt never exceeds downstream bounds
    // due to IEEE-754 rounding (1:1 match to openarmx_teleop_ik / openarmx_qp_ik).
    const double safe_amax = l.amax * (1.0 - 1e-5);
    const double safe_vmax = l.vmax * (1.0 - 1e-7);

    if (l.acceleration && safe_amax > 0.0) {
      const double abs_err = std::abs(error);
      const double adt = safe_amax * dt;
      const double v_brake = std::min(
          abs_err / dt,
          0.5 * (-adt + std::sqrt(adt * adt + 8.0 * safe_amax * abs_err)));
      const double v_pd = dq + a * dt;
      const double v_bounded = std::clamp(v_pd, -v_brake, v_brake);
      a = (v_bounded - dq) / dt;
    }

    if (l.acceleration && std::abs(a) > safe_amax) {
      limit_flags |= 2U;
    }
    if (l.acceleration) {
      a = std::clamp(a, -safe_amax, safe_amax);
    }
    if (l.jerk && std::abs(a - ddq) > l.jmax * dt) {
      limit_flags |= 4U;
    }
    if (l.jerk) {
      a = std::clamp(a, ddq - l.jmax * dt, ddq + l.jmax * dt);
    }

    double v = dq + a * dt;
    if (l.velocity && std::abs(v) > safe_vmax) {
      limit_flags |= 1U;
    }
    if (l.velocity) {
      v = std::clamp(v, -safe_vmax, safe_vmax);
    }

    double delta = v * dt;
    if (delta * error >= 0.0 && std::abs(delta) > std::abs(error)) {
      const double snap_v = error / dt;
      const double snap_a = (snap_v - dq) / dt;
      const bool acc_ok = !l.acceleration || std::abs(snap_a) <= safe_amax;
      const bool jerk_ok = !l.jerk || std::abs(snap_a - ddq) <= l.jmax * dt;
      if (acc_ok && jerk_ok) {
        limit_flags |= 8U;
        delta = error;
        v = snap_v;
      }
    }
    const double next = std::clamp(q + delta, lo, hi);
    if (next != q + delta) {
      limit_flags |= 16U;
    }
    // Always resynchronize velocity & acceleration to the exact clamped position step
    // so pinning against a joint limit produces dq == 0 (never pushes into a wall).
    v = (next - q) / dt;
    const double next_acceleration = (v - dq) / dt;
    if (l.acceleration && std::abs(next_acceleration) > l.amax + 1e-8) {
      limit_flags |= 32U;
    }
    if (l.jerk && std::abs(next_acceleration - ddq) > l.jmax * dt + 1e-8) {
      limit_flags |= 64U;
    }
    ddq = next_acceleration;
    dq = v;
    q = next;
  }
};

}  // namespace openarmx_cartesian_controller
