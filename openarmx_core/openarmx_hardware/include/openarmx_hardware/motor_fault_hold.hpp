#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <openarmx_control_core/dynamics.hpp>
#include <openarmx_control_core/torque_guard.hpp>

namespace openarmx_hardware {
// Shared only by hardware instances in the same robot namespace/process.
// A first-cause latch has no automatic reset or motor enable operation.
struct FaultPauseGroup {
  // Unique identity of this pause group across processes and namespaces.
  std::string group_id;

  // Micro-mutex ONLY held for brief in-memory latch/release transitions
  // (never held across ROS RPCs, CAN I/O, or sleeps, and never touched in
  // the steady-state healthy RT fast path).
  std::mutex latch_mutex;

  std::atomic<uint64_t> cause{0};
  // Independent so a later transmit error cannot replace an earlier motor
  // first cause, but remains visible on BOTH arm diagnostics.
  std::atomic<uint64_t> transport_failure{0};
  // Incremented each time a global pause is explicitly cleared so both arms
  // drop stale hold captures and per-axis inhibits before the next fault.
  std::atomic<uint64_t> pause_epoch{0};
  // Incremented on EVERY new pause entry, transport failure, or motor/arm
  // healthy->unhealthy transition so stale async cleanup/rearm callbacks can
  // never overwrite a newer fault.
  std::atomic<uint64_t> fault_epoch{0};

  // Track which arms are configured and active in this group so single-arm
  // startups do not wait indefinitely on an unconfigured peer arm during re-arm.
  std::array<std::atomic<bool>, 2> arm_configured{{false, false}};
  std::array<std::atomic<bool>, 2> arm_active{{false, false}};
  // Every configured arm hardware instance must report fresh, fault-free
  // feedback before the explicit global re-arm is accepted.
  std::array<std::atomic<bool>, 2> arm_ready{{false, false}};
  std::array<std::atomic<uint64_t>, 2> arm_ready_steady_ns{{0, 0}};
  std::array<std::atomic<uint64_t>, 2> arm_max_feedback_age_ns{{UINT64_MAX, UINT64_MAX}};
  std::array<std::atomic<uint64_t>, 2> arm_max_valid_age_ns{{UINT64_MAX, UINT64_MAX}};
  std::array<std::atomic<int>, 2> arm_last_reject_reason{{0, 0}};
  std::array<std::atomic<bool>, 2> torque_guard_locked{{false, false}};
  std::array<std::atomic<bool>, 2> safety_fault{{false, false}};

  // Group-level single-flight rearm transaction & RT-boundary release handshake.
  std::atomic<bool> rearm_in_progress{false};
  std::atomic<uint64_t> rearm_request_seq{0};
  std::atomic<uint64_t> pending_cleanup_ops{0};
  std::atomic<uint64_t> requested_release_fault_epoch{0};
  std::array<std::atomic<bool>, 2> release_confirmed{{false, false}};

  // Protected by controller_mutex: separated pre-fault restore snapshot vs
  // cleanup history (never mix cleanup activations into restore targets).
  std::mutex controller_mutex;
  std::array<std::vector<std::string>, 2> arm_joint_names{};
  uint64_t snapshot_fault_epoch{0};
  std::array<bool, 2> snapshot_captured{{false, false}};
  std::array<std::string, 2> restore_target_controller{};
  std::array<bool, 2> restore_target_ambiguous{{false, false}};
  std::array<std::vector<std::string>, 2> cleanup_history{};
  // Legacy mirror kept deduplicated to unique per-arm restore targets only.
  std::vector<std::string> paused_controllers;
};

std::shared_ptr<FaultPauseGroup> fault_pause_group(const std::string &robot_namespace);

struct FaultObservation {
  bool present{false};
  int pattern{-1};
  uint32_t fault{0};
  uint64_t sequence{0}, age_ns{UINT64_MAX};
};

class MotorFaultHold {
public:
  enum class TxPhase : uint8_t { Poll = 1, ArmCommand, GripperCommand,
                                FaultHold, Parameter };
  using Seven = openarmx_control_core::Seven;

  static uint64_t steady_now_ns() noexcept {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
  }

  void configure(const std::string &xml, const std::vector<std::string> &joints,
                 std::shared_ptr<FaultPauseGroup> group, bool right,
                 const std::array<double, 3> &gravity, double scale);

  void observe(const std::array<FaultObservation, 8> &motors,
               const Seven &q, const Seven &dq, double gripper_position,
               uint64_t now_steady_ns = 0);

  bool paused() const { return group_ && group_->cause.load(std::memory_order_acquire) != 0; }

  // Transmission failure is not a firmware fault. Close both motion inputs,
  // retain first cause, and keep trying ONLY bounded stop/hold references.
  // A locally accepted hold does not erase this latch or imply delivery.
  void transmit_failed(size_t joint, int error, TxPhase phase);
  bool transport_failed() const {
    return group_ && group_->transport_failure.load(std::memory_order_acquire) != 0;
  }
  uint64_t pause_epoch() const {
    return group_ ? group_->pause_epoch.load(std::memory_order_acquire) : 0;
  }
  uint64_t fault_epoch() const {
    return group_ ? group_->fault_epoch.load(std::memory_order_acquire) : 0;
  }
  std::string group_id() const {
    return group_ ? group_->group_id : std::string{};
  }

  bool group_ready_for_rearm(uint64_t now_steady_ns = 0,
                             uint64_t max_staleness_ns = 500000000ULL,
                             bool require_active = false,
                             std::string *reason_out = nullptr) const;

  std::shared_ptr<FaultPauseGroup> group() const { return group_; }

  // Non-RT thread requests RT-boundary release for a specific fault_epoch.
  // Each configured arm's RT observe() tick confirms live health before clearing.
  bool request_rt_release(uint64_t expected_fault_epoch) const;
  void cancel_rt_release() const;

  // Synchronous clear retained for offline unit tests (guarded by fault_epoch if given).
  void clear_global_pause();
  bool clear_global_pause_if_epoch(uint64_t expected_fault_epoch);

  void mark_all_motors_recovered() {
    for (size_t i = 0; i < allowed_.size(); ++i)
      if (allowed_[i]) inhibited_[i].store(false, std::memory_order_release);
  }
  bool command_allowed(size_t i) const {
    return i < 8 && allowed_[i] && !inhibited_[i].load(std::memory_order_acquire);
  }
  bool inhibited(size_t i) const {
    return i < 8 && inhibited_[i].load(std::memory_order_acquire);
  }
  // A manually recovered motor can resume participating in the bounded hold
  // while the robot-wide first-cause latch remains set. Sync its hold target
  // to the latest measured position so re-enabling does not snap back to a
  // stale pre-fault pose.
  void mark_motor_recovered(size_t i);
  void mark_motor_recovered(size_t i, double current_joint_position);
  // Produces references only; caller sends commands individually, skipping
  // disallowed motors. No lifecycle, disable, reset or enable frames here.
  void output(double dt, Seven &q, Seven &v, Seven &tau, Seven &kp, Seven &kd);
  double gripper_position() const { return gripper_hold_; }
  std::string description() const;

private:
  std::shared_ptr<FaultPauseGroup> group_;
  openarmx_control_core::StopReference brake_;
  openarmx_control_core::Dynamics dynamics_;
  Seven measured_q_{}, measured_dq_{};
  std::array<bool, 8> allowed_{};
  std::array<std::atomic<bool>, 8> inhibited_{};
  bool right_{false}, observed_{false}, captured_{false};
  uint64_t captured_epoch_{0}, last_cleared_epoch_{0};
  double gripper_measured_{0}, gripper_hold_{0}, scale_{.8};
};
} // namespace openarmx_hardware
