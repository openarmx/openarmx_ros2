#pragma once
#include <array>
#include <atomic>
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
  std::atomic<uint64_t> cause{0};
  // Independent so a later transmit error cannot replace an earlier motor
  // first cause, but remains visible on BOTH arm diagnostics.
  std::atomic<uint64_t> transport_failure{0};
  // Incremented each time a global pause is explicitly cleared so both arms
  // drop stale hold captures and per-axis inhibits before the next fault.
  std::atomic<uint64_t> pause_epoch{0};
  // Track which arms are configured in this group so single-arm startups do
  // not wait indefinitely on an unconfigured peer arm during re-arm.
  std::array<std::atomic<bool>, 2> arm_configured{{false, false}};
  // Every configured arm hardware instance must report fresh, fault-free
  // feedback before the explicit global re-arm is accepted.
  std::array<std::atomic<bool>, 2> arm_ready{{false, false}};
  std::array<std::atomic<bool>, 2> safety_fault{{false, false}};
  std::mutex controller_mutex;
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
  void configure(const std::string &xml, const std::vector<std::string> &joints,
                 std::shared_ptr<FaultPauseGroup> group, bool right,
                 const std::array<double, 3> &gravity, double scale);
  void observe(const std::array<FaultObservation, 8> &motors,
               const Seven &q, const Seven &dq, double gripper_position);
  bool paused() const { return group_ && group_->cause.load() != 0; }
  // Transmission failure is not a firmware fault. Close both motion inputs,
  // retain first cause, and keep trying ONLY bounded stop/hold references.
  // A locally accepted hold does not erase this latch or imply delivery.
  void transmit_failed(size_t joint, int error, TxPhase phase);
  bool transport_failed() const { return group_ && group_->transport_failure.load() != 0; }
  uint64_t pause_epoch() const { return group_ ? group_->pause_epoch.load() : 0; }
  bool group_ready_for_rearm() const {
    if (!group_) return false;
    bool any_configured = false;
    for (size_t arm = 0; arm < 2; ++arm) {
      if (!group_->arm_configured[arm].load()) continue;
      any_configured = true;
      if (!group_->arm_ready[arm].load() || group_->safety_fault[arm].load())
        return false;
    }
    return any_configured;
  }
  std::shared_ptr<FaultPauseGroup> group() const { return group_; }
  void clear_global_pause() {
    if (!group_) return;
    group_->cause.store(0);
    group_->transport_failure.store(0);
    group_->arm_ready[0].store(false);
    group_->arm_ready[1].store(false);
    const uint64_t next_epoch = group_->pause_epoch.fetch_add(1) + 1;
    last_cleared_epoch_ = next_epoch;
    captured_ = false;
    captured_epoch_ = 0;
  }
  void mark_all_motors_recovered() {
    for (size_t i = 0; i < allowed_.size(); ++i)
      if (allowed_[i]) inhibited_[i] = false;
  }
  bool command_allowed(size_t i) const { return i < 8 && allowed_[i] && !inhibited_[i]; }
  bool inhibited(size_t i) const { return i < 8 && inhibited_[i]; }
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
  std::array<bool, 8> allowed_{}, inhibited_{};
  bool right_{false}, observed_{false}, captured_{false};
  uint64_t captured_epoch_{0}, last_cleared_epoch_{0};
  double gripper_measured_{0}, gripper_hold_{0}, scale_{.8};
};
} // namespace openarmx_hardware
