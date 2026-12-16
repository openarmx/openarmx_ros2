#pragma once
#include <algorithm>
#include <array>
#include <cmath>
namespace openarmx_forward_controller {
// Convex-hull bound on a Bernstein polynomial, tightened by subdivision.
// The returned value is an upper bound, not a sampled estimate of the peak.
inline double bernstein_abs_bound(std::array<double, 5> b, int degree, int depth = 8) {
  double upper = 0;
  for (int i = 0; i <= degree; ++i) upper = std::max(upper, std::abs(b[i]));
  const double lower = std::max(std::abs(b[0]), std::abs(b[degree]));
  if (depth == 0 || upper - lower < 1e-10) return upper;
  std::array<double, 5> left{}, right{};
  left[0] = b[0]; right[degree] = b[degree];
  for (int k = 1; k <= degree; ++k) {
    for (int i = 0; i <= degree-k; ++i) b[i] = (b[i]+b[i+1])*.5;
    left[k] = b[0]; right[degree-k] = b[degree-k];
  }
  return std::max(bernstein_abs_bound(left, degree, depth-1),
                  bernstein_abs_bound(right, degree, depth-1));
}
inline std::array<double, 2> bernstein_minmax_bound(
    std::array<double, 6> b, int degree, int depth = 8) {
  double lo = b[0], hi = b[0];
  for (int i = 1; i <= degree; ++i) {
    lo = std::min(lo, b[i]);
    hi = std::max(hi, b[i]);
  }
  const double end_lo = std::min(b[0], b[degree]);
  const double end_hi = std::max(b[0], b[degree]);
  if (depth == 0 || (hi - end_hi < 1e-10 && end_lo - lo < 1e-10)) {
    return {lo, hi};
  }
  std::array<double, 6> left{}, right{};
  left[0] = b[0];
  right[degree] = b[degree];
  for (int k = 1; k <= degree; ++k) {
    for (int i = 0; i <= degree - k; ++i) b[i] = (b[i] + b[i + 1]) * .5;
    left[k] = b[0];
    right[degree - k] = b[degree - k];
  }
  const auto l = bernstein_minmax_bound(left, degree, depth - 1);
  const auto r = bernstein_minmax_bound(right, degree, depth - 1);
  return {std::min(l[0], r[0]), std::max(l[1], r[1])};
}
inline std::array<double, 2> spline_position_bounds(
    double q0, double v0, double a0, double q1, double v1, double a1,
    double duration, int order) {
  std::array<double, 6> b{};
  const double t = duration;
  int degree;
  if (order == 2) {
    degree = 5;
    b = {q0, q0 + v0 * t / 5, q0 + 2 * v0 * t / 5 + a0 * t * t / 20,
         q1 - 2 * v1 * t / 5 + a1 * t * t / 20, q1 - v1 * t / 5, q1};
  } else if (order == 1) {
    degree = 3;
    b = {q0, q0 + v0 * t / 3, q1 - v1 * t / 3, q1, 0, 0};
  } else {
    degree = 1;
    b = {q0, q1, 0, 0, 0, 0};
  }
  return bernstein_minmax_bound(b, degree);
}
inline bool clamp_segment_boundary_derivatives(
    double q0, double & v0, double & a0,
    double q1, double & v1, double & a1,
    double duration, int order,
    double lower, double upper, double max_overshoot = 5e-3) {
  if (duration <= 0.0 || order <= 0) return false;
  auto bounds = spline_position_bounds(q0, v0, a0, q1, v1, a1, duration, order);
  const double overshoot = std::max({lower - bounds[0], bounds[1] - upper, 0.0});
  if (overshoot <= 1e-12 || overshoot > max_overshoot) return false;
  bool changed = false;
  if (order == 2) {
    a0 = 0.0;
    a1 = 0.0;
    changed = true;
    bounds = spline_position_bounds(q0, v0, a0, q1, v1, a1, duration, order);
    if (bounds[0] >= lower - 1e-12 && bounds[1] <= upper + 1e-12) return true;
  }
  if (order >= 1) {
    if (bounds[1] > upper + 1e-12) {
      if (v0 > 0.0) { v0 = 0.0; changed = true; }
      if (v1 < 0.0) { v1 = 0.0; changed = true; }
    }
    if (bounds[0] < lower - 1e-12) {
      if (v0 < 0.0) { v0 = 0.0; changed = true; }
      if (v1 > 0.0) { v1 = 0.0; changed = true; }
    }
    bounds = spline_position_bounds(q0, v0, a0, q1, v1, a1, duration, order);
    if (bounds[0] >= lower - 1e-12 && bounds[1] <= upper + 1e-12) return changed;
    v0 = 0.0;
    v1 = 0.0;
    return true;
  }
  return changed;
}
inline std::array<double, 2> spline_derivative_bounds(
    double q0, double v0, double a0, double q1, double v1, double a1,
    double duration, int order) {
  std::array<double, 6> b{};
  const double t = duration;
  int degree;
  if (order == 2) {
    degree=5; b={q0, q0+v0*t/5, q0+2*v0*t/5+a0*t*t/20,
                 q1-2*v1*t/5+a1*t*t/20, q1-v1*t/5, q1};
  } else if (order == 1) {
    degree=3; b={q0, q0+v0*t/3, q1-v1*t/3, q1, 0, 0};
  } else { degree=1; b={q0,q1,0,0,0,0}; }
  std::array<double,5> velocity{}, acceleration{};
  for (int i=0; i<degree; ++i) velocity[i]=degree*(b[i+1]-b[i])/t;
  for (int i=0; i<degree-1; ++i) acceleration[i]=(degree-1)*(velocity[i+1]-velocity[i])/t;
  return {bernstein_abs_bound(velocity,degree-1),
          degree>1 ? bernstein_abs_bound(acceleration,degree-2) : 0.};
}
}
