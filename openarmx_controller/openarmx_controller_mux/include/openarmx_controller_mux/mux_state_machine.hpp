#pragma once

#include <cstdint>
#include <string>

namespace openarmx_controller_mux {

enum class Channel : int {
  NONE = 0,
  FORWARD_RT = 1,
  CARTESIAN_RT = 2,
  JOINT_TRAJ = 3,
  CARTESIAN_TRAJ = 4,
};

enum class ControlMode : int {
  MIT = 0,
  CSP = 1,
  SPEED = 2,
};

enum class HardwareGateState : int {
  OPEN = 0,          // Hardware OK & active controller verified
  PAUSED = 1,        // MOTION_PAUSED / FAULT_LATCHED / MOTOR_HEALTH_FAULT
  REARMING = 2,      // Hardware manual rearm transaction in progress
  UNKNOWN = 3,       // Safety alert missing or stale (fail-closed on real HW)
  NEEDS_RESYNC = 4,  // Hardware returned OK; awaiting verified list_controllers sync
};

inline const char *channel_name(Channel ch) {
  switch (ch) {
    case Channel::FORWARD_RT:
      return "forward_rt";
    case Channel::CARTESIAN_RT:
      return "cartesian_rt";
    case Channel::JOINT_TRAJ:
      return "joint_trajectory";
    case Channel::CARTESIAN_TRAJ:
      return "cartesian_trajectory";
    case Channel::NONE:
    default:
      return "idle";
  }
}

inline const char *control_mode_name(ControlMode mode) {
  switch (mode) {
    case ControlMode::MIT:
      return "mit";
    case ControlMode::CSP:
      return "csp";
    case ControlMode::SPEED:
      return "speed";
    default:
      return "unknown";
  }
}

inline const char *hardware_gate_name(HardwareGateState state) {
  switch (state) {
    case HardwareGateState::OPEN:
      return "open";
    case HardwareGateState::PAUSED:
      return "paused";
    case HardwareGateState::REARMING:
      return "rearming";
    case HardwareGateState::UNKNOWN:
      return "unknown";
    case HardwareGateState::NEEDS_RESYNC:
      return "needs_resync";
    default:
      return "unknown";
  }
}

struct MuxConfig {
  ControlMode control_mode{ControlMode::MIT};
  std::string initial_active_controller;
  std::string forward_controller;
  std::string cartesian_controller;
  std::string joint_trajectory_controller;
  std::string cartesian_trajectory_controller;
  double idle_release_s{0.30};
  // When true (real hardware default), state starts UNKNOWN (fail-closed)
  // until a fresh OK safety_alert is received and controller state is verified.
  bool require_hardware_safety_gate{false};
};

enum class RequestOutcome {
  READY_DIRECT,             // Target controller is already active and ownership granted
  NEED_SWITCH,              // Arm is idle; caller must switch deactivate -> activate
  ALREADY_SWITCHING_SAME,   // A switch to this exact channel is already in flight
  REJECT_BUSY,              // Another channel actively owns the arm (strict non-preemption)
  REJECT_UNSUPPORTED,       // Channel not supported in current control_mode
  REJECT_HARDWARE_BLOCKED,  // Hardware is paused, rearming, unknown, or awaiting post-unlock resync
};

struct RequestDecision {
  RequestOutcome outcome{RequestOutcome::REJECT_UNSUPPORTED};
  std::string deactivate_controller;
  std::string activate_controller;
  std::string reason;
  uint64_t gate_epoch{0};
};

struct MuxSnapshot {
  ControlMode control_mode{ControlMode::MIT};
  HardwareGateState hw_gate{HardwareGateState::OPEN};
  uint64_t gate_epoch{0};
  std::string hw_block_reason;
  std::string active_controller;
  Channel owner_channel{Channel::NONE};
  bool action_busy{false};
  bool switching{false};
  Channel switching_target{Channel::NONE};
  bool busy{false};
  uint64_t switch_count{0};
  double last_switch_ms{0.0};
  double max_switch_ms{0.0};
  uint64_t rejected_count{0};
  std::string last_reject_reason;
};

/**
 * Pure, deterministic per-arm auto-switch, non-preemption & hardware-pause gate state machine.
 * Caller synchronizes concurrent access externally (e.g. via std::mutex).
 */
class MuxStateMachine {
 public:
  explicit MuxStateMachine(const MuxConfig &cfg)
      : cfg_(cfg),
        hw_gate_(cfg.require_hardware_safety_gate ? HardwareGateState::UNKNOWN
                                                  : HardwareGateState::OPEN),
        hw_block_reason_(cfg.require_hardware_safety_gate
                             ? "waiting for hardware safety_alert"
                             : std::string{}),
        active_controller_(cfg.require_hardware_safety_gate
                               ? std::string{}
                               : (cfg.initial_active_controller.empty()
                                      ? cfg.forward_controller
                                      : cfg.initial_active_controller)) {}

  std::string controller_for(Channel ch) const {
    switch (ch) {
      case Channel::FORWARD_RT:
        return cfg_.forward_controller;
      case Channel::CARTESIAN_RT:
        return cfg_.cartesian_controller;
      case Channel::JOINT_TRAJ:
        return cfg_.control_mode == ControlMode::SPEED
                   ? std::string{}
                   : cfg_.joint_trajectory_controller;
      case Channel::CARTESIAN_TRAJ:
        return cfg_.control_mode == ControlMode::SPEED
                   ? std::string{}
                   : cfg_.cartesian_trajectory_controller;
      case Channel::NONE:
      default:
        return {};
    }
  }

  /// Auto-release expired RT ownership if no message arrived for >= idle_release_s.
  void expire_idle(double now_s) {
    if (!action_busy_ && !switching_ && owner_channel_ != Channel::NONE &&
        (now_s - last_rt_activity_s_) >= cfg_.idle_release_s) {
      owner_channel_ = Channel::NONE;
    }
  }

  bool is_action_busy() const { return action_busy_; }
  bool is_switching() const { return switching_; }
  bool is_hardware_open() const { return hw_gate_ == HardwareGateState::OPEN; }
  HardwareGateState hw_gate() const { return hw_gate_; }
  uint64_t gate_epoch() const { return gate_epoch_; }
  const std::string &hw_block_reason() const { return hw_block_reason_; }
  Channel owner_channel() const { return owner_channel_; }
  const std::string &active_controller() const { return active_controller_; }
  ControlMode control_mode() const { return cfg_.control_mode; }

  /// Enter a hardware-blocked state (PAUSED, REARMING, or UNKNOWN).
  /// Drops cached active controller and RT ownership, invalidates any in-flight
  /// switch via gate_epoch bump, and returns true if this was a state change.
  bool on_hardware_blocked(HardwareGateState state, const std::string &reason) {
    if (state == HardwareGateState::OPEN || state == HardwareGateState::NEEDS_RESYNC) {
      return false;
    }
    const bool changed = (hw_gate_ != state) || !active_controller_.empty() ||
                         switching_ || (owner_channel_ != Channel::NONE);
    if (changed) {
      ++gate_epoch_;
    }
    hw_gate_ = state;
    hw_block_reason_ = reason.empty() ? hardware_gate_name(state) : reason;
    active_controller_.clear();
    if (!action_busy_) {
      owner_channel_ = Channel::NONE;
    }
    switching_ = false;
    switching_target_ = Channel::NONE;
    switching_is_action_ = false;
    return changed;
  }

  /// Hardware reported healthy OK (not paused, not rearming). If previously blocked,
  /// transition to NEEDS_RESYNC so caller queries real controller_manager state first.
  /// Returns true if caller must perform a post-unlock resync.
  bool on_hardware_ok() {
    if (hw_gate_ == HardwareGateState::OPEN) {
      return false;
    }
    hw_gate_ = HardwareGateState::NEEDS_RESYNC;
    hw_block_reason_ = "hardware unlocked; resyncing controller_manager state";
    return true;
  }

  /// Complete post-unlock resync with the verified active controller from controller_manager.
  /// Only opens the gate if gate_epoch still matches (no new pause occurred mid-query).
  bool complete_resync_open(const std::string &verified_active_controller,
                            uint64_t expected_gate_epoch) {
    if (gate_epoch_ != expected_gate_epoch) {
      return false;
    }
    if (hw_gate_ != HardwareGateState::NEEDS_RESYNC &&
        hw_gate_ != HardwareGateState::OPEN) {
      return false;
    }
    active_controller_ = verified_active_controller;
    if (!action_busy_) {
      owner_channel_ = Channel::NONE;
    }
    hw_gate_ = HardwareGateState::OPEN;
    hw_block_reason_.clear();
    return true;
  }

  /// Force state back to NEEDS_RESYNC (e.g. if unexpected controller_manager drift detected).
  void mark_needs_resync(const std::string &reason) {
    ++gate_epoch_;
    hw_gate_ = HardwareGateState::NEEDS_RESYNC;
    hw_block_reason_ = reason;
    active_controller_.clear();
    if (!action_busy_) {
      owner_channel_ = Channel::NONE;
    }
    switching_ = false;
    switching_target_ = Channel::NONE;
    switching_is_action_ = false;
  }

  /// Request ownership for `req` (either an RT message or a Trajectory Action Goal).
  RequestDecision request(Channel req, double now_s, bool is_action) {
    expire_idle(now_s);

    // Highest priority safety gate: reject ALL switching, pass-through, and actions
    // whenever hardware is paused, rearming, unknown, or awaiting post-unlock resync.
    if (hw_gate_ != HardwareGateState::OPEN) {
      ++rejected_count_;
      last_reject_reason_ = std::string("hardware gate '") + hardware_gate_name(hw_gate_) +
                            "': " + hw_block_reason_;
      return {RequestOutcome::REJECT_HARDWARE_BLOCKED, {}, {}, last_reject_reason_, gate_epoch_};
    }

    const std::string target = controller_for(req);
    if (target.empty()) {
      ++rejected_count_;
      last_reject_reason_ =
          std::string("channel '") + channel_name(req) +
          "' unsupported in mode '" + control_mode_name(cfg_.control_mode) + "'";
      return {RequestOutcome::REJECT_UNSUPPORTED, {}, {}, last_reject_reason_, gate_epoch_};
    }

    if (switching_) {
      if (!is_action && req == switching_target_) {
        return {RequestOutcome::ALREADY_SWITCHING_SAME, {}, target,
                "switch already in flight for same channel", gate_epoch_};
      }
      ++rejected_count_;
      last_reject_reason_ =
          std::string("arm busy switching to '") +
          channel_name(switching_target_) + "'";
      return {RequestOutcome::REJECT_BUSY, {}, {}, last_reject_reason_, gate_epoch_};
    }

    // Strict non-preemption: if an action is currently running, reject EVERYTHING else.
    if (action_busy_) {
      ++rejected_count_;
      last_reject_reason_ =
          std::string("arm busy executing '") + channel_name(owner_channel_) +
          "' (non-preemptive)";
      return {RequestOutcome::REJECT_BUSY, {}, {}, last_reject_reason_, gate_epoch_};
    }

    // If another RT channel is still within its idle_release_s window, reject.
    if (owner_channel_ != Channel::NONE && owner_channel_ != req) {
      ++rejected_count_;
      last_reject_reason_ =
          std::string("arm busy with active '") + channel_name(owner_channel_) +
          "' stream (wait for idle release)";
      return {RequestOutcome::REJECT_BUSY, {}, {}, last_reject_reason_, gate_epoch_};
    }

    // Arm is either already owned by `req` (RT) or IDLE (`owner_channel_ == NONE`).
    if (active_controller_ == target) {
      owner_channel_ = req;
      if (is_action) {
        action_busy_ = true;
      } else {
        last_rt_activity_s_ = now_s;
      }
      return {RequestOutcome::READY_DIRECT, {}, target, {}, gate_epoch_};
    }

    // Arm is IDLE and needs controller_manager::switch_controllers.
    switching_ = true;
    switching_target_ = req;
    switching_is_action_ = is_action;
    return {RequestOutcome::NEED_SWITCH, active_controller_, target, {}, gate_epoch_};
  }

  /// Complete an in-flight switch successfully.
  /// Returns false if a hardware pause/resync invalidated this switch mid-flight.
  bool complete_switch_success(const std::string &activated_controller,
                               double now_s, double elapsed_ms,
                               uint64_t expected_gate_epoch) {
    if (gate_epoch_ != expected_gate_epoch || hw_gate_ != HardwareGateState::OPEN || !switching_) {
      ++rejected_count_;
      last_reject_reason_ = "discarded stale switch completion after hardware gate change";
      return false;
    }
    switching_ = false;
    active_controller_ = activated_controller;
    owner_channel_ = switching_target_;
    if (switching_is_action_) {
      action_busy_ = true;
    } else {
      last_rt_activity_s_ = now_s;
    }
    switching_target_ = Channel::NONE;
    switching_is_action_ = false;
    ++switch_count_;
    last_switch_ms_ = elapsed_ms;
    if (elapsed_ms > max_switch_ms_) {
      max_switch_ms_ = elapsed_ms;
    }
    return true;
  }

  /// Backward-compatible overload for callers not specifying gate_epoch.
  bool complete_switch_success(const std::string &activated_controller,
                               double now_s, double elapsed_ms) {
    return complete_switch_success(activated_controller, now_s, elapsed_ms, gate_epoch_);
  }

  /// Roll back an in-flight switch on RPC failure.
  void complete_switch_failure(const std::string &reason, uint64_t expected_gate_epoch) {
    if (gate_epoch_ != expected_gate_epoch) {
      return;
    }
    switching_ = false;
    switching_target_ = Channel::NONE;
    switching_is_action_ = false;
    ++rejected_count_;
    last_reject_reason_ = reason;
  }

  void complete_switch_failure(const std::string &reason) {
    complete_switch_failure(reason, gate_epoch_);
  }

  /// Release action lock when a trajectory goal reaches a terminal state.
  void release_action(Channel ch) {
    if (action_busy_ && owner_channel_ == ch) {
      action_busy_ = false;
      owner_channel_ = Channel::NONE;
    }
  }

  /// Release an accepted action reservation that never entered execution.
  bool abort_pending_action(Channel ch, const std::string &reason) {
    bool released = false;
    if (action_busy_ && owner_channel_ == ch) {
      action_busy_ = false;
      owner_channel_ = Channel::NONE;
      released = true;
    }
    if (switching_ && switching_is_action_ && switching_target_ == ch) {
      switching_ = false;
      switching_target_ = Channel::NONE;
      switching_is_action_ = false;
      released = true;
    }
    if (released && !reason.empty()) {
      last_reject_reason_ = reason;
    }
    return released;
  }

  /// Sync active controller externally (only when gate is OPEN and idle).
  void sync_active_controller(const std::string &ctrl) {
    if (hw_gate_ == HardwareGateState::OPEN && !switching_ && !action_busy_ && !ctrl.empty()) {
      active_controller_ = ctrl;
    }
  }

  MuxSnapshot snapshot(double now_s) {
    expire_idle(now_s);
    MuxSnapshot s;
    s.control_mode = cfg_.control_mode;
    s.hw_gate = hw_gate_;
    s.gate_epoch = gate_epoch_;
    s.hw_block_reason = hw_block_reason_;
    s.active_controller = active_controller_;
    s.owner_channel = owner_channel_;
    s.action_busy = action_busy_;
    s.switching = switching_;
    s.switching_target = switching_target_;
    s.busy = action_busy_ || switching_ || (owner_channel_ != Channel::NONE);
    s.switch_count = switch_count_;
    s.last_switch_ms = last_switch_ms_;
    s.max_switch_ms = max_switch_ms_;
    s.rejected_count = rejected_count_;
    s.last_reject_reason = last_reject_reason_;
    return s;
  }

 private:
  MuxConfig cfg_;
  HardwareGateState hw_gate_{HardwareGateState::OPEN};
  uint64_t gate_epoch_{0};
  std::string hw_block_reason_;
  std::string active_controller_;
  Channel owner_channel_{Channel::NONE};
  bool action_busy_{false};
  double last_rt_activity_s_{0.0};
  bool switching_{false};
  Channel switching_target_{Channel::NONE};
  bool switching_is_action_{false};
  uint64_t switch_count_{0};
  double last_switch_ms_{0.0};
  double max_switch_ms_{0.0};
  uint64_t rejected_count_{0};
  std::string last_reject_reason_;
};

}  // namespace openarmx_controller_mux
