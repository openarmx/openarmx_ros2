// Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
//
// Copyright (c) 2026 Tianjin Oribot Intelligent Robot Co., Ltd.
// https://www.openarmx.com

#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "openarmx_hardware/adaptive_grasp.hpp"
#include "openarmx_hardware/can_bus_scheduler.hpp"
#include "openarmx_hardware/motor_health.hpp"
#include "openarmx_hardware/visibility_control.h"
#include "openarmx_interfaces/srv/recover_motor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace openarmx_hardware {

/**
 * @brief Modular End-Effector Gripper Hardware Plugin (Joint 8 ONLY).
 *
 * Strictly decoupled from the 7-DOF ArmHardware. Supports two transport modes:
 *   - shared_can     : shares the arm's physical CAN interface via CanBusScheduler
 *                      Layer-2 tail-slot quota (default divider=5 => 50 Hz at 250 Hz tick).
 *   - standalone_can : owns a dedicated physical CAN interface independently.
 *
 * Owns gripper kinematics mapping (0..0.044 m <-> 0..1.0472 rad) and
 * AdaptiveGrasp stall-relief logic.
 */
class GripperHardware : public hardware_interface::SystemInterface {
 public:
  static constexpr double GRIPPER_MAX_OPEN_M = 0.044;
  static constexpr double GRIPPER_MOTOR_MAX_RAD = 1.0472;

  enum class GripperControlMode { MIT, CSP };

  GripperHardware();
  ~GripperHardware() override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_init(
      const hardware_interface::HardwareInfo& info) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_configure(
      const rclcpp_lifecycle::State& previous_state) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_activate(
      const rclcpp_lifecycle::State& previous_state) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State& previous_state) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::return_type read(
      const rclcpp::Time& time, const rclcpp::Duration& period) override;

  TEMPLATES__ROS2_CONTROL__VISIBILITY_PUBLIC
  hardware_interface::return_type write(
      const rclcpp::Time& time, const rclcpp::Duration& period) override;

  // Inspection accessors
  const std::string& can_interface() const noexcept { return can_interface_; }
  const std::string& arm_prefix() const noexcept { return arm_prefix_; }
  EndEffectorTransport transport() const noexcept { return transport_; }
  GripperControlMode control_mode() const noexcept { return control_mode_; }
  double csp_speed_limit() const noexcept {
    return csp_speed_limit_.load(std::memory_order_relaxed);
  }
  uint32_t motor_id() const noexcept { return motor_id_; }
  uint32_t bus_divider() const noexcept { return bus_divider_.load(std::memory_order_relaxed); }
  std::shared_ptr<CanBusChannel> channel() const noexcept { return channel_; }
  std::size_t slot_id() const noexcept { return slot_handle_.slot_id; }

  static double joint_to_motor_radians(double joint_m) noexcept;
  static double motor_radians_to_joint(double motor_rad) noexcept;

 private:
  friend struct ModularHardwareTestPeer;

  static uint64_t steady_now_ns() noexcept;
  bool parse_config(const hardware_interface::HardwareInfo& info);
  bool request_fresh_gripper_state(const std::string& context);
  bool verify_preserved_current_limit();
  rcl_interfaces::msg::SetParametersResult parameters_callback(
      const std::vector<rclcpp::Parameter>& parameters);
  void publish_diagnostics();
  void recover_motor_callback(
      const std::shared_ptr<openarmx_interfaces::srv::RecoverMotor::Request> request,
      std::shared_ptr<openarmx_interfaces::srv::RecoverMotor::Response> response);

  // Configuration
  std::string arm_prefix_;
  std::string node_namespace_;
  std::string can_interface_{"can1"};
  EndEffectorTransport transport_{EndEffectorTransport::SharedCan};
  GripperControlMode control_mode_{GripperControlMode::MIT};
  std::atomic<double> csp_speed_limit_{1.0};
  uint32_t motor_id_{8};
  bool can_fd_{false};
  std::atomic<uint32_t> bus_divider_{5};
  std::string joint_name_{"openarmx_finger_joint1"};

  // Shared CAN bus channel + Layer-2 slot handle
  std::shared_ptr<CanBusChannel> channel_;
  EndEffectorSlotHandle slot_handle_{};
  bool slot_registered_{false};

  // Single-joint ROS 2 control interfaces
  double pos_command_{0.0};
  double vel_command_{0.0};
  double tau_command_{0.0};
  double pos_state_{0.0};
  double vel_state_{0.0};
  double tau_state_{0.0};

  // MIT gains & adaptive grasp
  std::atomic<double> kp_{50.0};
  std::atomic<double> kd_{2.5};
  AdaptiveGrasp adaptive_grasp_;
  AdaptiveGrasp::Config adaptive_config_;
  std::mutex config_mutex_;

  std::atomic<bool> active_{false};
  bool skip_startup_sleeps_{false};

  // Diagnostics & telemetry
  std::mutex diag_mutex_;
  std::array<double, 6> adaptive_diagnostics_{};
  double latest_motor_torque_{0.0};
  double latest_motor_temperature_{25.0};
  int latest_pattern_{-1};
  uint32_t latest_error_code_{0};
  uint64_t latest_rx_steady_ns_{0};
  uint64_t latest_state_sequence_{0};
  uint64_t motor_health_sequence_{0};
  uint64_t tx_sent_count_{0};
  uint64_t tx_deferred_count_{0};

  // Parameter & diagnostics node
  rclcpp::Node::SharedPtr param_node_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr adaptive_state_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr telemetry_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr motor_health_publisher_;
  rclcpp::Service<openarmx_interfaces::srv::RecoverMotor>::SharedPtr recover_motor_service_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr param_executor_;
  std::thread param_spin_thread_;
  std::atomic<bool> param_spin_thread_active_{false};
};

}  // namespace openarmx_hardware
