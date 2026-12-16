#include "openarmx_hardware/motor_fault_hold.hpp"
#include <algorithm>
#include <cmath>
#include <cerrno>
#include <cstdio>
#include <map>
#include <mutex>
#include <stdexcept>

namespace openarmx_hardware {
std::shared_ptr<FaultPauseGroup> fault_pause_group(const std::string &name) {
  static std::mutex mutex;
  static std::map<std::string, std::weak_ptr<FaultPauseGroup>> groups;
  std::lock_guard<std::mutex> lock(mutex);
  auto group = groups[name].lock();
  if (!group) groups[name] = group = std::make_shared<FaultPauseGroup>();
  return group;
}
void MotorFaultHold::configure(const std::string &xml,
    const std::vector<std::string> &joints, std::shared_ptr<FaultPauseGroup> group,
    bool right, const std::array<double, 3> &gravity, double scale) {
  if (!group || !std::isfinite(scale) || scale < 0 || scale > 2)
    throw std::invalid_argument("invalid motor fault hold configuration");
  group_ = std::move(group); right_ = right; scale_ = scale;
  group_->arm_configured[right_ ? 1 : 0].store(true);
  observed_ = false;
  captured_ = false;
  captured_epoch_ = 0;
  last_cleared_epoch_ = group_->pause_epoch.load();
  allowed_.fill(false);
  inhibited_.fill(false);
  dynamics_.configure(xml, joints, gravity);
  brake_.lower = dynamics_.lower(); brake_.upper = dynamics_.upper();
  brake_.vmax = {15, 15, 20, 20, 33, 33, 33};
}
void MotorFaultHold::observe(const std::array<FaultObservation, 8> &motors,
    const Seven &q, const Seven &dq, double gripper_position) {
  if (!paused()) {
    captured_ = false;
    const uint64_t epoch = group_ ? group_->pause_epoch.load() : 0;
    if (epoch != last_cleared_epoch_) {
      inhibited_.fill(false);
      last_cleared_epoch_ = epoch;
    }
  }
  measured_q_ = q; measured_dq_ = dq; gripper_measured_ = gripper_position;
  bool seen = false;
  bool ready = true;
  for (size_t i = 0; i < 8; ++i) {
    const auto &m = motors[i];
    const bool fresh = m.sequence && m.age_ns <= 500000000ULL;
    const bool finite = i == 7 ? std::isfinite(gripper_position) :
      std::isfinite(q[i]) && std::isfinite(dq[i]);
    allowed_[i] = m.present && fresh && !m.fault && m.pattern == 2 && finite;
    if (m.present) {
      seen = true;
      ready = ready && allowed_[i];
    }
    if (!m.present || allowed_[i]) continue;
    // Even a motor that recovers feedback remains inhibited until restart.
    inhibited_[i] = true;
    const uint64_t reason = m.fault ? 1 : (!fresh || !finite ? 3 : 2);
    const uint64_t cause = (uint64_t(m.fault) << 24) | (reason << 16) |
                          (uint64_t(right_) << 8) | (i + 1);
    uint64_t expected = 0;
    group_->cause.compare_exchange_strong(expected, cause);
  }
  if (seen) observed_ = true;
  if (group_) group_->arm_ready[right_ ? 1 : 0].store(seen && ready);
}
void MotorFaultHold::mark_motor_recovered(size_t i) {
  if (i >= 8) return;
  inhibited_[i] = false;
  if (!captured_) return;
  if (i < 7 && std::isfinite(measured_q_[i])) {
    brake_.q[i] = std::clamp(measured_q_[i], brake_.lower[i], brake_.upper[i]);
    brake_.dq[i] = 0.0;
    brake_.ddq[i] = 0.0;
  } else if (i == 7 && std::isfinite(gripper_measured_)) {
    gripper_hold_ = gripper_measured_;
  }
}
void MotorFaultHold::mark_motor_recovered(size_t i, double current_joint_position) {
  if (i >= 8) return;
  if (i < 7 && std::isfinite(current_joint_position)) {
    measured_q_[i] = current_joint_position;
    measured_dq_[i] = 0.0;
  } else if (i == 7 && std::isfinite(current_joint_position)) {
    gripper_measured_ = current_joint_position;
  }
  mark_motor_recovered(i);
}
void MotorFaultHold::transmit_failed(size_t joint, int error, TxPhase phase) {
  const uint64_t cause = (uint64_t(error > 0 ? error : EIO) << 24) |
    (uint64_t{4} << 16) | (uint64_t(phase) << 9) |
    (uint64_t(right_) << 8) | (joint < 8 ? joint + 1 : 0);
  uint64_t expected = 0;
  if (group_) {
    group_->cause.compare_exchange_strong(expected, cause);
    expected = 0;
    group_->transport_failure.compare_exchange_strong(expected, cause);
  }
}
void MotorFaultHold::output(double dt, Seven &q, Seven &v, Seven &tau,
                           Seven &kp, Seven &kd) {
  if (!paused()) throw std::logic_error("motor fault hold is not paused");
  if (!observed_) {
    // Do not capture uninitialized zeros before this arm has observed real
    // motor feedback (e.g. if the peer arm tripped pause during activation).
    q.fill(0.0);
    v.fill(0.0);
    tau.fill(0.0);
    return;
  }
  const uint64_t current_epoch = group_ ? group_->pause_epoch.load() : 0;
  if (!captured_ || captured_epoch_ != current_epoch) {
    Seven start{}, velocity{};
    for (size_t i = 0; i < 7; ++i) {
      start[i] = std::clamp(std::isfinite(measured_q_[i]) ? measured_q_[i] : 0.,
                            brake_.lower[i], brake_.upper[i]);
      velocity[i] = command_allowed(i) ?
        std::clamp(measured_dq_[i], -brake_.vmax[i], brake_.vmax[i]) : 0.;
    }
    brake_.reset(start, velocity);
    gripper_hold_ = gripper_measured_;
    captured_ = true;
    captured_epoch_ = current_epoch;
  }
  brake_.step(dt);
  // A missed control deadline or joint boundary freezes the reference;
  // it must never initiate a global disable operation.
  if (!brake_.valid) { brake_.dq.fill(0); brake_.ddq.fill(0); }
  q = brake_.q; v = brake_.dq;
  tau = dynamics_.compute(q, v, brake_.ddq);
  const Seven output_limit{108,108,54,54,12.6,12.6,12.6},
    ff_limit{20,20,7,7,2,2,2}, kp_max{5000,5000,5000,5000,500,500,500},
    kd_max{100,100,100,100,5,5,5};
  for (size_t i = 0; i < 7; ++i) {
    if (!command_allowed(i)) { tau[i]=0; continue; }
    if (!std::isfinite(kp[i]) || kp[i] <= 0 || kp[i] > kp_max[i] ||
        !std::isfinite(kd[i]) || kd[i] < 0 || kd[i] > kd_max[i] ||
        !std::isfinite(tau[i])) {
      inhibited_[i] = true; tau[i] = 0; continue;
    }
    const double ff_budget = std::min(ff_limit[i], output_limit[i]/3.);
    tau[i] = std::clamp(tau[i] * scale_, -ff_budget, ff_budget);
    const double error = v[i] - measured_dq_[i];
    if (std::abs(error) > 1e-12)
      kd[i] = std::min(kd[i], output_limit[i]/3./std::abs(error));
    const double excursion = (output_limit[i] - ff_budget -
                              std::abs(kd[i] * error)) / kp[i];
    const double lo = std::max(brake_.lower[i], measured_q_[i]-excursion),
                 hi = std::min(brake_.upper[i], measured_q_[i]+excursion);
    if (lo > hi) { inhibited_[i] = true; continue; }
    q[i] = std::clamp(q[i], lo, hi);
  }
}
std::string MotorFaultHold::description() const {
  const auto cause = group_ ? group_->cause.load() : 0;
  if (!cause) return "";
  char buffer[320];
  const auto reason = (cause >> 16) & 255;
  const auto tx = group_->transport_failure.load();
  const auto transport = reason == 4 ? cause : tx;
  const char *phase = "UNKNOWN";
  switch ((transport >> 9) & 127) {
    case 1: phase = "STATE_POLL"; break;
    case 2: phase = "ARM_COMMAND"; break;
    case 3: phase = "GRIPPER_COMMAND"; break;
    case 4: phase = "FAULT_HOLD"; break;
    case 5: phase = "PARAMETER"; break;
  }
  std::snprintf(buffer, sizeof(buffer),
    "first=%s:J%u:0x%08X cause=%s recovery=MANUAL_RESTART",
    ((cause >> 8) & 1) ? "right_" : "left_", unsigned(cause & 255),
    reason == 4 ? 0u : unsigned(cause >> 24), reason == 1 ? "MOTOR_FAULT" :
      reason == 2 ? "UNEXPECTED_DISABLED" : reason == 4 ? "CAN_TX_FAILED" : "FEEDBACK_INVALID");
  std::string result(buffer);
  if (transport) {
    std::snprintf(buffer, sizeof(buffer),
      " transport=CAN_TX_FAILED tx_arm=%s tx_joint=J%u errno=%u phase=%s delivery=UNCONFIRMED",
      ((transport >> 8) & 1) ? "right_" : "left_", unsigned(transport & 255),
      unsigned(transport >> 24), phase);
    result += buffer;
  }
  return result;
}
} // namespace openarmx_hardware
