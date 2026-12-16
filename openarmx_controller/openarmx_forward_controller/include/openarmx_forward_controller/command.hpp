#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
namespace openarmx_forward_controller {
constexpr size_t DOF = 7;
using Values = std::array<double, DOF>;
enum class Input { None, Simple, Reference, Full };
struct Command {
  Input type{Input::None};
  bool active{false};
  uint64_t sequence{0};
  double arrival{0}, stamp{0}, timeout{0.1};
  Values q{}, dq{}, ddq{}, effort{}, kp{}, kd{};
};
inline bool finite(const Values &a) {
  for (double v : a)
    if (!std::isfinite(v))
      return false;
  return true;
}
inline bool valid(const Command &c) {
  if (!std::isfinite(c.timeout) || c.timeout <= 0 || c.timeout > 1 ||
      !std::isfinite(c.stamp))
    return false;
  if (!finite(c.q) || !finite(c.dq) || !finite(c.ddq) || !finite(c.effort))
    return false;
  if (c.type == Input::Full) {
    if (!finite(c.kp) || !finite(c.kd))
      return false;
    for (size_t i = 0; i < DOF; ++i)
      if (c.kp[i] < 0 || c.kd[i] < 0 || c.kp[i] > (i < 4 ? 5000 : 500) ||
          c.kd[i] > (i < 4 ? 100 : 5))
        return false;
  }
  return true;
}
struct StreamOrder {
  bool initialized{false};
  uint64_t sequence{0};
  double stamp{0}, arrival{0}, timeout{0.1};
  bool accept(const Command &c) {
    if (initialized && (c.sequence <= sequence || c.stamp < stamp)) {
      if (c.arrival - arrival <= timeout || c.stamp <= stamp)
        return false;
    }
    initialized = true;
    sequence = c.sequence;
    stamp = c.stamp;
    arrival = c.arrival;
    timeout = c.timeout;
    return true;
  }
};
inline bool fresh(const Command &c, double steady_now, double ros_now,
                  double max_timeout) {
  const double ttl = std::min(max_timeout, c.timeout);
  return c.active && c.type != Input::None && steady_now >= c.arrival &&
         steady_now - c.arrival <= ttl &&
         (c.type == Input::Simple ||
          (c.stamp > 0 && ros_now >= c.stamp - 0.01 &&
           ros_now - c.stamp <= ttl));
}
} // namespace openarmx_forward_controller
