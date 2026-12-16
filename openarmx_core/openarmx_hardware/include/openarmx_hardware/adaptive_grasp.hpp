#pragma once
#include <algorithm>
#include <cmath>
namespace openarmx_hardware {
// Historical gripper stall relief, expressed in elapsed time rather than ticks.
class AdaptiveGrasp {
 public:
  struct Config { bool enabled{true}; double error{.005}, movement{.0005},
    observation{.01}, settle{.1}, release{.003}; };
  void reset() { *this = AdaptiveGrasp{}; }
  bool locked() const { return locked_; }
  double update(double requested, double measured, double dt, bool fresh,
                const Config &cfg) {
    if (!cfg.enabled || !std::isfinite(measured) ||
        !std::isfinite(dt) || dt <= 0 || dt > .1) {
      reset(); return requested;
    }
    if (!fresh) { stable_=0; window_=0; return locked_ ? locked_position_ : requested; }
    if (!initialized_) { initialized_=true; observed_=measured; }
    if (locked_) {
      if (requested > locked_position_ + cfg.release) {
        locked_=false; stable_=0; window_=0; observed_=measured;
      } else return locked_position_;
    }
    // Only a closing request can mean contact; opening must remain possible.
    if (measured-requested <= cfg.error) {
      stable_=0; window_=0; observed_=measured; return requested;
    }
    window_ += dt;
    if (window_ + 1e-9 >= cfg.observation) {
      if (std::abs(measured-observed_) < cfg.movement) stable_ += window_;
      else stable_=0;
      observed_=measured; window_=0;
      if (stable_ + 1e-9 >= cfg.settle) {
        locked_=true; locked_position_=measured; return measured;
      }
    }
    return requested;
  }
 private:
  bool initialized_{false}, locked_{false};
  double observed_{0}, stable_{0}, window_{0}, locked_position_{0};
};
}  // namespace openarmx_hardware

