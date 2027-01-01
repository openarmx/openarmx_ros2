#include "openarmx_hardware/motor_fault_hold.hpp"
#include <algorithm>
#include <cmath>
#include <cerrno>
#include <cstdio>
#include <map>
#include <mutex>
#include <stdexcept>
#include <unistd.h>

namespace openarmx_hardware {
std::shared_ptr<FaultPauseGroup> fault_pause_group(const std::string &name) {
  static std::mutex mutex;
  static std::map<std::string, std::weak_ptr<FaultPauseGroup>> groups;
  std::lock_guard<std::mutex> lock(mutex);
  auto group = groups[name].lock();
  if (!group) {
    group = std::make_shared<FaultPauseGroup>();
    group->group_id = "pid" + std::to_string(static_cast<long long>(::getpid())) +
                      ":" + (name.empty() ? "root" : name);
    groups[name] = group;
  }
  return group;
}

void MotorFaultHold::configure(const std::string &xml,
    const std::vector<std::string> &joints, std::shared_ptr<FaultPauseGroup> group,
    bool right, const std::array<double, 3> &gravity, double scale) {
  if (!group || !std::isfinite(scale) || scale < 0 || scale > 2)
    throw std::invalid_argument("invalid motor fault hold configuration");
  group_ = std::move(group);
  right_ = right;
  scale_ = scale;
  const size_t arm_idx = right_ ? 1 : 0;
  group_->arm_configured[arm_idx].store(true, std::memory_order_release);
  group_->arm_active[arm_idx].store(false, std::memory_order_release);
  group_->arm_ready[arm_idx].store(false, std::memory_order_release);
  group_->arm_ready_steady_ns[arm_idx].store(0, std::memory_order_release);
  group_->arm_max_feedback_age_ns[arm_idx].store(UINT64_MAX, std::memory_order_release);
  group_->arm_max_valid_age_ns[arm_idx].store(UINT64_MAX, std::memory_order_release);
  group_->arm_last_reject_reason[arm_idx].store(0, std::memory_order_release);
  group_->torque_guard_locked[arm_idx].store(false, std::memory_order_release);
  {
    std::lock_guard<std::mutex> lock(group_->controller_mutex);
    group_->arm_joint_names[arm_idx] = joints;
  }
  observed_ = false;
  captured_ = false;
  captured_epoch_ = 0;
  last_cleared_epoch_ = group_->pause_epoch.load(std::memory_order_acquire);
  allowed_.fill(false);
  for (auto &flag : inhibited_) flag.store(false, std::memory_order_release);
  dynamics_.configure(xml, joints, gravity);
  brake_.lower = dynamics_.lower();
  brake_.upper = dynamics_.upper();
  brake_.vmax = {15, 15, 20, 20, 33, 33, 33};
}

bool MotorFaultHold::group_ready_for_rearm(uint64_t now_steady_ns,
                                           uint64_t max_staleness_ns,
                                           bool require_active,
                                           std::string *reason_out) const {
  if (!group_) {
    if (reason_out) *reason_out = "暂停组未初始化";
    return false;
  }
  if (group_->transport_failure.load(std::memory_order_acquire) != 0) {
    if (reason_out) *reason_out = "CAN 发送失败锁存仍存在，无法在线重新布防";
    return false;
  }
  bool any_configured = false;
  for (size_t arm = 0; arm < 2; ++arm) {
    if (!group_->arm_configured[arm].load(std::memory_order_acquire)) continue;
    any_configured = true;
    const char *side = (arm == 0) ? "左臂" : "右臂";
    if (require_active && !group_->arm_active[arm].load(std::memory_order_acquire)) {
      if (reason_out) *reason_out = std::string(side) + "硬件未处于 active 状态";
      return false;
    }
    if (group_->safety_fault[arm].load(std::memory_order_acquire)) {
      if (reason_out) *reason_out = std::string(side) + "存在安全故障锁存";
      return false;
    }
    if (group_->torque_guard_locked[arm].load(std::memory_order_acquire)) {
      if (reason_out) *reason_out = std::string(side) + "扭矩保护处于锁定状态";
      return false;
    }
    if (!group_->arm_ready[arm].load(std::memory_order_acquire)) {
      if (reason_out) *reason_out = std::string(side) + "尚未收到全部关节新鲜、无故障、运行中的反馈";
      return false;
    }
    if (now_steady_ns > 0) {
      const uint64_t ts = group_->arm_ready_steady_ns[arm].load(std::memory_order_acquire);
      if (ts == 0 || now_steady_ns < ts || (now_steady_ns - ts) > max_staleness_ns) {
        if (reason_out) *reason_out = std::string(side) + "实时观测时间戳已过期，控制循环可能停滞";
        return false;
      }
    }
  }
  if (!any_configured) {
    if (reason_out) *reason_out = "暂停组内无已配置手臂";
    return false;
  }
  return true;
}

bool MotorFaultHold::request_rt_release(uint64_t expected_fault_epoch) const {
  if (!group_ || expected_fault_epoch == 0) return false;
  std::lock_guard<std::mutex> lock(group_->latch_mutex);
  if (group_->cause.load(std::memory_order_acquire) == 0) return false;
  if (group_->transport_failure.load(std::memory_order_acquire) != 0) return false;
  if (group_->fault_epoch.load(std::memory_order_acquire) != expected_fault_epoch) return false;
  group_->release_confirmed[0].store(false, std::memory_order_release);
  group_->release_confirmed[1].store(false, std::memory_order_release);
  group_->requested_release_fault_epoch.store(expected_fault_epoch, std::memory_order_release);
  return true;
}

void MotorFaultHold::cancel_rt_release() const {
  if (!group_) return;
  std::lock_guard<std::mutex> lock(group_->latch_mutex);
  group_->requested_release_fault_epoch.store(0, std::memory_order_release);
  group_->release_confirmed[0].store(false, std::memory_order_release);
  group_->release_confirmed[1].store(false, std::memory_order_release);
}

void MotorFaultHold::clear_global_pause() {
  if (!group_) return;
  std::lock_guard<std::mutex> lock(group_->latch_mutex);
  group_->requested_release_fault_epoch.store(0, std::memory_order_release);
  group_->release_confirmed[0].store(false, std::memory_order_release);
  group_->release_confirmed[1].store(false, std::memory_order_release);
  group_->cause.store(0, std::memory_order_release);
  group_->transport_failure.store(0, std::memory_order_release);
  group_->arm_ready[0].store(false, std::memory_order_release);
  group_->arm_ready[1].store(false, std::memory_order_release);
  const uint64_t next_epoch = group_->pause_epoch.fetch_add(1, std::memory_order_acq_rel) + 1;
  last_cleared_epoch_ = next_epoch;
  captured_ = false;
  captured_epoch_ = 0;
  for (auto &flag : inhibited_) flag.store(false, std::memory_order_release);
}

bool MotorFaultHold::clear_global_pause_if_epoch(uint64_t expected_fault_epoch) {
  if (!group_) return false;
  std::lock_guard<std::mutex> lock(group_->latch_mutex);
  if (group_->fault_epoch.load(std::memory_order_acquire) != expected_fault_epoch) return false;
  if (group_->transport_failure.load(std::memory_order_acquire) != 0) return false;
  group_->requested_release_fault_epoch.store(0, std::memory_order_release);
  group_->release_confirmed[0].store(false, std::memory_order_release);
  group_->release_confirmed[1].store(false, std::memory_order_release);
  group_->cause.store(0, std::memory_order_release);
  group_->arm_ready[0].store(false, std::memory_order_release);
  group_->arm_ready[1].store(false, std::memory_order_release);
  const uint64_t next_epoch = group_->pause_epoch.fetch_add(1, std::memory_order_acq_rel) + 1;
  last_cleared_epoch_ = next_epoch;
  captured_ = false;
  captured_epoch_ = 0;
  for (auto &flag : inhibited_) flag.store(false, std::memory_order_release);
  return true;
}

void MotorFaultHold::observe(const std::array<FaultObservation, 8> &motors,
    const Seven &q, const Seven &dq, double gripper_position,
    uint64_t now_steady_ns) {
  const uint64_t now_ns = (now_steady_ns > 0) ? now_steady_ns : steady_now_ns();
  const size_t arm_idx = right_ ? 1 : 0;

  if (!paused()) {
    captured_ = false;
    const uint64_t epoch = group_ ? group_->pause_epoch.load(std::memory_order_acquire) : 0;
    if (epoch != last_cleared_epoch_) {
      for (auto &flag : inhibited_) flag.store(false, std::memory_order_release);
      last_cleared_epoch_ = epoch;
    }
  }

  measured_q_ = q;
  measured_dq_ = dq;
  gripper_measured_ = gripper_position;

  bool seen = false;
  bool ready = true;
  bool newly_unhealthy = false;
  uint64_t max_age_ns = 0;
  uint64_t first_bad_cause = 0;

  for (size_t i = 0; i < 8; ++i) {
    const auto &m = motors[i];
    const bool prev_allowed = allowed_[i];
    const bool fresh = m.sequence && m.age_ns <= 500000000ULL;
    const bool finite = i == 7 ? std::isfinite(gripper_position) :
      std::isfinite(q[i]) && std::isfinite(dq[i]);
    const bool now_allowed = m.present && fresh && !m.fault && m.pattern == 2 && finite;
    allowed_[i] = now_allowed;
    if (m.present) {
      seen = true;
      ready = ready && now_allowed;
      max_age_ns = std::max(max_age_ns, m.age_ns);
    }
    if (!m.present || now_allowed) continue;
    // Even a motor that recovers feedback remains inhibited until explicit rearm.
    inhibited_[i].store(true, std::memory_order_release);
    if (prev_allowed || !observed_) {
      newly_unhealthy = true;
    }
    if (first_bad_cause == 0) {
      const uint64_t reason = m.fault ? 1 : (!fresh || !finite ? 3 : 2);
      first_bad_cause = (uint64_t(m.fault) << 24) | (reason << 16) |
                        (uint64_t(right_) << 8) | (i + 1);
    }
  }

  if (seen) observed_ = true;
  if (!group_) return;

  const bool arm_is_ready = seen && ready;
  const bool prev_arm_ready = group_->arm_ready[arm_idx].exchange(
      arm_is_ready, std::memory_order_acq_rel);
  group_->arm_ready_steady_ns[arm_idx].store(now_ns, std::memory_order_release);
  group_->arm_max_feedback_age_ns[arm_idx].store(
      seen ? max_age_ns : UINT64_MAX, std::memory_order_release);

  // Fault transition path (rare; serialized via latch_mutex for exact fault_epoch fencing).
  if (first_bad_cause != 0) {
    const bool release_pending =
        group_->requested_release_fault_epoch.load(std::memory_order_acquire) != 0;
    const bool not_paused_yet = group_->cause.load(std::memory_order_acquire) == 0;
    if (not_paused_yet || prev_arm_ready || newly_unhealthy || release_pending) {
      std::lock_guard<std::mutex> lock(group_->latch_mutex);
      uint64_t expected = 0;
      const bool newly_latched =
          group_->cause.compare_exchange_strong(expected, first_bad_cause, std::memory_order_acq_rel);
      if (newly_latched || prev_arm_ready || newly_unhealthy ||
          group_->requested_release_fault_epoch.load(std::memory_order_acquire) != 0) {
        group_->fault_epoch.fetch_add(1, std::memory_order_acq_rel);
        group_->requested_release_fault_epoch.store(0, std::memory_order_release);
        group_->release_confirmed[0].store(false, std::memory_order_release);
        group_->release_confirmed[1].store(false, std::memory_order_release);
      }
    }
    return;
  }

  // RT-boundary release handshake (only active while an explicit manual rearm is committing).
  const uint64_t req_epoch =
      group_->requested_release_fault_epoch.load(std::memory_order_acquire);
  if (req_epoch != 0) {
    std::lock_guard<std::mutex> lock(group_->latch_mutex);
    const uint64_t cur_req =
        group_->requested_release_fault_epoch.load(std::memory_order_acquire);
    if (cur_req == 0) return;

    const bool this_arm_ok =
        arm_is_ready &&
        !group_->safety_fault[arm_idx].load(std::memory_order_acquire) &&
        !group_->torque_guard_locked[arm_idx].load(std::memory_order_acquire) &&
        group_->transport_failure.load(std::memory_order_acquire) == 0 &&
        group_->fault_epoch.load(std::memory_order_acquire) == cur_req;

    if (!this_arm_ok) {
      group_->requested_release_fault_epoch.store(0, std::memory_order_release);
      group_->release_confirmed[0].store(false, std::memory_order_release);
      group_->release_confirmed[1].store(false, std::memory_order_release);
      return;
    }

    group_->release_confirmed[arm_idx].store(true, std::memory_order_release);

    bool all_confirmed = true;
    for (size_t a = 0; a < 2; ++a) {
      if (!group_->arm_configured[a].load(std::memory_order_acquire)) continue;
      if (!group_->release_confirmed[a].load(std::memory_order_acquire) ||
          !group_->arm_ready[a].load(std::memory_order_acquire) ||
          group_->safety_fault[a].load(std::memory_order_acquire) ||
          group_->torque_guard_locked[a].load(std::memory_order_acquire)) {
        all_confirmed = false;
        break;
      }
    }

    if (all_confirmed &&
        group_->transport_failure.load(std::memory_order_acquire) == 0 &&
        group_->fault_epoch.load(std::memory_order_acquire) == cur_req) {
      group_->requested_release_fault_epoch.store(0, std::memory_order_release);
      group_->release_confirmed[0].store(false, std::memory_order_release);
      group_->release_confirmed[1].store(false, std::memory_order_release);
      group_->cause.store(0, std::memory_order_release);
      const uint64_t next_epoch =
          group_->pause_epoch.fetch_add(1, std::memory_order_acq_rel) + 1;
      last_cleared_epoch_ = next_epoch;
      captured_ = false;
      captured_epoch_ = 0;
      for (auto &flag : inhibited_) flag.store(false, std::memory_order_release);
    }
  }
}

void MotorFaultHold::mark_motor_recovered(size_t i) {
  if (i >= 8) return;
  inhibited_[i].store(false, std::memory_order_release);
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
  if (group_) {
    std::lock_guard<std::mutex> lock(group_->latch_mutex);
    uint64_t expected = 0;
    const bool cause_latched =
        group_->cause.compare_exchange_strong(expected, cause, std::memory_order_acq_rel);
    expected = 0;
    const bool tx_latched =
        group_->transport_failure.compare_exchange_strong(expected, cause, std::memory_order_acq_rel);
    if (cause_latched || tx_latched ||
        group_->requested_release_fault_epoch.load(std::memory_order_acquire) != 0) {
      group_->fault_epoch.fetch_add(1, std::memory_order_acq_rel);
      group_->requested_release_fault_epoch.store(0, std::memory_order_release);
      group_->release_confirmed[0].store(false, std::memory_order_release);
      group_->release_confirmed[1].store(false, std::memory_order_release);
    }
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
  const uint64_t current_epoch = group_ ? group_->pause_epoch.load(std::memory_order_acquire) : 0;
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
      inhibited_[i].store(true, std::memory_order_release);
      tau[i] = 0;
      continue;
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
    if (lo > hi) { inhibited_[i].store(true, std::memory_order_release); continue; }
    q[i] = std::clamp(q[i], lo, hi);
  }
}

std::string MotorFaultHold::description() const {
  const auto cause = group_ ? group_->cause.load(std::memory_order_acquire) : 0;
  if (!cause) return "";
  char buffer[320];
  const auto reason = (cause >> 16) & 255;
  const auto tx = group_->transport_failure.load(std::memory_order_acquire);
  const auto transport = reason == 4 ? cause : tx;
  const char *phase = "UNKNOWN";
  switch ((transport >> 9) & 127) {
    case 1: phase = "STATE_POLL"; break;
    case 2: phase = "ARM_COMMAND"; break;
    case 3: phase = "GRIPPER_COMMAND"; break;
    case 4: phase = "FAULT_HOLD"; break;
    case 5: phase = "PARAMETER"; break;
  }
  const char *recovery_mode = transport ? "MANUAL_RESTART" : "MANUAL_REARM";
  std::snprintf(buffer, sizeof(buffer),
    "first=%s:J%u:0x%08X cause=%s recovery=%s",
    ((cause >> 8) & 1) ? "right_" : "left_", unsigned(cause & 255),
    reason == 4 ? 0u : unsigned(cause >> 24), reason == 1 ? "MOTOR_FAULT" :
      reason == 2 ? "UNEXPECTED_DISABLED" : reason == 4 ? "CAN_TX_FAILED" : "FEEDBACK_INVALID",
    recovery_mode);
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
