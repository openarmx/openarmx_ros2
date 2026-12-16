#pragma once
#include <atomic>
#include <hardware_interface/hardware_info.hpp>
#include <mutex>
#include <openarmx_control_core/dynamics.hpp>
#include <openarmx_control_core/torque_guard.hpp>
#include <openarmx_interfaces/msg/torque_guard_status.hpp>
#include <openarmx_interfaces/srv/torque_guard_control.hpp>
#include <rclcpp/rclcpp.hpp>

namespace openarmx_hardware {
// One owner in the hardware read/write thread. ROS callbacks exchange requests
// through atomics; diagnostic readers never block the control loop.
class TorqueGuardRuntime {
public:
  using Seven = openarmx_control_core::Seven;
  using Status = openarmx_interfaces::msg::TorqueGuardStatus;
  using Control = openarmx_interfaces::srv::TorqueGuardControl;
  void configure(const hardware_interface::HardwareInfo &,
                 const rclcpp::Node::SharedPtr &);
  void activate();
  void deactivate() { active_ = false; }
  // The hardware's latched fault pause includes J8 and the peer arm, which
  // cannot be inferred from this arm's seven torque samples. It forbids the
  // overload recovery handshake even after those samples return to normal.
  void observe(const openarmx_control_core::GuardSample &, double now,
               bool motor_fault_paused = false);
  bool output(double dt, Seven &q, Seven &v, Seven &tau, Seven &kp, Seven &kd);
  bool enabled() const { return guard_.config.enabled; }
  // Same control-thread owner as observe/output; no invented fresh sample.
  void motor_fault_pause() { if (enabled()) observe(sample_, steady(), true); }
  double feedback_timeout_s() const { return guard_.config.feedback_s; }
  // Lifecycle preflight only: reject poses that the protected stop backend
  // cannot hold inside the same robot_description limits, before enabling.
  bool activation_position_valid(const Seven &q, size_t &invalid_joint) const;
  double state_interface{0}, event_interface{0};
  static double steady();

private:
  openarmx_control_core::TorqueGuard guard_;
  openarmx_control_core::StopReference brake_;
  openarmx_control_core::Dynamics dynamics_;
  openarmx_control_core::GuardSample sample_;
  Seven hold_kp_{150, 150, 150, 150, 50, 50, 50},
      hold_kd_{15, 15, 20, 15, 2.5, 2.5, 2.5}, ff_max_{20, 20, 7, 7, 2, 2, 2};
  Seven output_max_{108, 108, 54, 54, 12.6, 12.6, 12.6};
  double ff_scale_{.8};
  bool rnea_{true}, active_{false}, ever_active_{false};
  uint64_t brake_event_{0};
  std::atomic<double> heartbeat_{0};
  std::atomic<uint64_t> cleanup_{0}, release_{0};
  std::atomic<bool> linked_{false};
  std::mutex snapshot_mutex_;
  Status snapshot_;
  // Updated only when a state/event changes, copied with snapshot_mutex_. No
  // formatting or logging occurs in read/write. Message schema stays unchanged.
  std::array<openarmx_control_core::TorqueGuard::StopObservation, 7>
      stop_observations_{};
  bool stop_reference_done_{false};
  rclcpp::Node::SharedPtr node_;
  std::string instance_, arm_, mode_;
  rclcpp::Publisher<Status>::SharedPtr publisher_;
  rclcpp::Service<Control>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr timer_;
  uint8_t last_logged_state_{255};
  uint64_t last_logged_event_{0};
  void snapshot(double now);
};
} // namespace openarmx_hardware
