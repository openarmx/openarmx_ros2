#pragma once
#include "openarmx_forward_controller/command.hpp"
#include <algorithm>
namespace openarmx_forward_controller {
// Fixed storage, owned by update(). External MIT-full commands bypass these
// internal-model limits, but seed the next internal cycle from actual output.
struct FeedforwardLimiter {
  Values previous{};
  void reset() { previous.fill(0); }
  void seed(size_t i, double value) { previous[i] = value; }
  double step(size_t i, double target, double dt, bool internal,
              bool amplitude_enable, double amplitude, bool slew_enable,
              double rate, double final_limit, double &capped, double &shaped) {
    capped = internal && amplitude_enable
                 ? std::clamp(target, -amplitude, amplitude) : target;
    shaped = internal && slew_enable
                 ? previous[i] + std::clamp(capped - previous[i], -rate * dt, rate * dt)
                 : capped;
    // A newly tightened hard cap takes priority over continuity.
    if (internal && amplitude_enable)
      shaped = std::clamp(shaped, -amplitude, amplitude);
    previous[i] = std::clamp(shaped, -final_limit, final_limit);
    return previous[i];
  }
};
} // namespace openarmx_forward_controller
