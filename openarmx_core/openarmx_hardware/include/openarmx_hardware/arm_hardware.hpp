// Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
//
// Copyright (c) 2026 Tianjin Oribot Intelligent Robot Co., Ltd.
// https://www.openarmx.com

#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <openarmx_interfaces/srv/motor_filter_parameter.hpp>
#include <openarmx_interfaces/srv/motor_parameter_directory.hpp>
#include <openarmx_interfaces/srv/recover_motor.hpp>
#include <openarmx_interfaces/srv/watchdog.hpp>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "openarmx_hardware/can_bus_scheduler.hpp"
#include "openarmx_hardware/motor_fault_hold.hpp"
#include "openarmx_hardware/motor_health.hpp"
#include "openarmx_hardware/pause_rearm_planner.hpp"
#include "openarmx_hardware/torque_guard_runtime.hpp"
#include "openarmx_hardware/visibility_control.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

namespace openarmx_hardware {

/**
 * @brief Modular 7-DOF Arm Hardware Plugin (Joints 1..7 ONLY).
 *
 * Strictly decoupled from Joint 8 / Gripper / End-Effector control.
 * Acquires its physical CAN interface through CanBusScheduler as the Layer-1
 * (250 Hz Priority-0) owner, allowing independent end-effector plugins
 * (GripperHardware, future dexterous hands, pumps) to share the same physical
 * CAN wire via Layer-2 tail-slot scheduling with zero interference.
 *
 * Exposes the standard ROS 2 node `openarmx_<arm_prefix>hardware_params` with
 * full telemetry topics and diagnostic/recovery services for RViz2 & Manager.
 */
class ArmHardware : public hardware_interface::SystemInterface {
 public:
  static constexpr std::size_t ARM_DOF = 7;

  enum class ControlMode { MIT, CSP, SPEED };

  ArmHardware();
  ~ArmHardware() override;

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

  // Inspection accessors (used by diagnostics and unit tests).
  ControlMode control_mode() const noexcept { return control_mode_; }
  const std::string& can_interface() const noexcept { return can_interface_; }
  const std::string& arm_prefix() const noexcept { return arm_prefix_; }
  std::shared_ptr<CanBusChannel> channel() const noexcept { return channel_; }

 private:
  friend struct ModularHardwareTestPeer;

  struct WriteTraceRecord {
    uint64_t sequence{0};
    uint8_t result{0};  // 0=normal, 1=fatal safety fault, 2=motor fault hold
    uint64_t write_enter_ns{0};
    uint64_t lock_acquired_ns{0};
    uint64_t arm_tx_begin_ns{0};
    uint64_t arm_tx_end_ns{0};
    uint64_t gripper_tx_begin_ns{0};
    uint64_t gripper_tx_end_ns{0};
    uint64_t recv_begin_ns{0};
    uint64_t recv_end_ns{0};
    uint64_t write_exit_ns{0};
  };
  static constexpr std::size_t kWriteTraceCapacity = 2048;
  struct WriteTraceRing {
    std::array<WriteTraceRecord, kWriteTraceCapacity> records{};
    std::atomic<uint64_t> head{0};
    std::atomic<uint64_t> tail{0};
    std::atomic<uint64_t> dropped{0};
    bool push(const WriteTraceRecord& record) noexcept {
      const auto w = head.load(std::memory_order_relaxed);
      if (w - tail.load(std::memory_order_acquire) >= kWriteTraceCapacity) {
        dropped.fetch_add(1, std::memory_order_relaxed);
        return false;
      }
      records[w % kWriteTraceCapacity] = record;
      head.store(w + 1, std::memory_order_release);
      return true;
    }
    bool pop(WriteTraceRecord& record) noexcept {
      const auto r = tail.load(std::memory_order_relaxed);
      if (r == head.load(std::memory_order_acquire)) return false;
      record = records[r % kWriteTraceCapacity];
      tail.store(r + 1, std::memory_order_release);
      return true;
    }
  };

  struct ControlCycleTraceRecord {
    uint64_t sequence{0};
    uint64_t read_sequence{0};
    uint8_t result{0};
    uint64_t read_begin_ns{0};
    uint64_t read_end_ns{0};
    uint64_t write_enter_ns{0};
    uint64_t write_exit_ns{0};
    uint64_t period_ns{0};
  };
  static constexpr std::size_t kControlCycleTraceCapacity = 2048;
  struct ControlCycleTraceRing {
    std::array<ControlCycleTraceRecord, kControlCycleTraceCapacity> records{};
    std::atomic<uint64_t> head{0};
    std::atomic<uint64_t> tail{0};
    std::atomic<uint64_t> dropped{0};
    bool push(const ControlCycleTraceRecord& record) noexcept {
      const auto w = head.load(std::memory_order_relaxed);
      if (w - tail.load(std::memory_order_acquire) >= kControlCycleTraceCapacity) {
        dropped.fetch_add(1, std::memory_order_relaxed);
        return false;
      }
      records[w % kControlCycleTraceCapacity] = record;
      head.store(w + 1, std::memory_order_release);
      return true;
    }
    bool pop(ControlCycleTraceRecord& record) noexcept {
      const auto r = tail.load(std::memory_order_relaxed);
      if (r == head.load(std::memory_order_acquire)) return false;
      record = records[r % kControlCycleTraceCapacity];
      tail.store(r + 1, std::memory_order_release);
      return true;
    }
  };

  struct MotorHealthSample {
    bool present{false};
    int pattern{-1};
    uint32_t fault{0};
    uint64_t rx_ns{0};
    uint64_t sequence{0};
  };

  struct MotorFilterTransaction {
    std::shared_ptr<openarmx_interfaces::srv::MotorFilterParameter::Request> request;
    std::shared_ptr<std::promise<openarmx_interfaces::srv::MotorFilterParameter::Response>> promise;
    uint8_t phase{0};
    uint64_t started_ns{0};
  };

  struct RecoverMotorTransaction {
    std::shared_ptr<openarmx_interfaces::srv::RecoverMotor::Request> request;
    std::shared_ptr<std::promise<openarmx_interfaces::srv::RecoverMotor::Response>> promise;
    uint8_t phase{0};
    uint8_t stable_samples{0};
    bool force_recovery_after_refresh{false};
    uint64_t started_ns{0};
    uint64_t clear_sent_ns{0};
    uint64_t last_poll_ns{0};
    uint64_t enable_sent_ns{0};
    uint64_t previous_sequence{0};
  };

  static uint64_t steady_now_ns() noexcept;
  static std::array<double, ARM_DOF> motor_direction_multipliers() noexcept;

  bool parse_config(const hardware_interface::HardwareInfo& info);
  bool request_fresh_arm_states(const std::string& context);
  bool verify_preserved_current_limits();
  bool prepare_mit_motors();
  bool prepare_csp_motors();
  bool prepare_speed_motors();
  bool activate_prepared_motors();

  void configure_motor_mit_mode(
      openarmx::oribot_motor::Motor* motor,
      openarmx::oribot_motor::OribotCANDevice* device);
  void configure_motor_csp_mode(
      openarmx::oribot_motor::Motor* motor,
      openarmx::oribot_motor::OribotCANDevice* device);
  void configure_motor_speed_mode(
      openarmx::oribot_motor::Motor* motor,
      openarmx::oribot_motor::OribotCANDevice* device);

  bool send_cycle_packet(
      std::size_t joint,
      openarmx::oribot_motor::OribotCANDevice* device,
      const openarmx::oribot_motor::CANPacket& packet,
      MotorFaultHold::TxPhase phase);
  bool poll_single_arm_state(std::size_t joint);
  void poll_arm_states();
  void observe_arm_faults();
  void write_motor_fault_hold(double dt);
  void suspend_faulted_controllers();
  bool query_controllers_sync(
      std::vector<ControllerSnapshot>& out, std::string& error,
      std::chrono::milliseconds timeout = std::chrono::milliseconds(1500));
  void rollback_group_arm_controllers_sync(
      const std::array<bool, 2>& arm_configured,
      const std::array<std::vector<std::string>, 2>& arm_joints);
  bool rearm_motion_controllers(uint64_t request_id, std::string& message);
  bool validate_motor_state(
      std::size_t index, double position, double velocity,
      double torque, double temperature, double dt, int& reason_code) const;

  bool cycle_burst_pacing_enabled() noexcept;
  uint64_t min_cycle_tx_interval_ns() const noexcept;
  bool should_skip_catchup_tx(uint64_t now_ns) noexcept;

  void latch_safety_fault(const std::string& reason);
  rcl_interfaces::msg::SetParametersResult parameters_callback(
      const std::vector<rclcpp::Parameter>& parameters);

  // Telemetry & trace publishers
  void publish_kp_kd_state();
  void publish_telemetry();
  void publish_motor_health();
  void publish_motor_state_trace();
  void publish_velocity_trace();
  void publish_write_trace();
  void publish_control_cycle_trace();
  void record_control_cycle(
      const WriteTraceRecord& write, const rclcpp::Duration& period) noexcept;
  void publish_safety_alert();
  void publish_bus_stats();

  // Hardware diagnostic & recovery services (J1..J7 arm-scoped)
  bool parameter_access_gate_ok(
      const std::vector<openarmx::oribot_motor::Motor*>& motors,
      std::string& reason) const;
  bool read_watchdog_values(std::vector<uint32_t>& values, std::string& error);
  void watchdog_callback(
      const std::shared_ptr<openarmx_interfaces::srv::Watchdog::Request> request,
      std::shared_ptr<openarmx_interfaces::srv::Watchdog::Response> response);
  void motor_filter_parameter_callback(
      const std::shared_ptr<openarmx_interfaces::srv::MotorFilterParameter::Request> request,
      std::shared_ptr<openarmx_interfaces::srv::MotorFilterParameter::Response> response);
  void motor_parameter_directory_callback(
      const std::shared_ptr<openarmx_interfaces::srv::MotorParameterDirectory::Request> request,
      std::shared_ptr<openarmx_interfaces::srv::MotorParameterDirectory::Response> response);
  void recover_motor_callback(
      const std::shared_ptr<openarmx_interfaces::srv::RecoverMotor::Request> request,
      std::shared_ptr<openarmx_interfaces::srv::RecoverMotor::Response> response);
  void process_motor_filter_transaction(bool before_receive);
  void process_recover_motor_transaction(bool before_receive);

  const std::vector<openarmx::oribot_motor::MotorType> default_motor_types_ = {
      openarmx::oribot_motor::MotorType::OB04,
      openarmx::oribot_motor::MotorType::OB04,
      openarmx::oribot_motor::MotorType::OB03,
      openarmx::oribot_motor::MotorType::OB03,
      openarmx::oribot_motor::MotorType::OB00,
      openarmx::oribot_motor::MotorType::OB00,
      openarmx::oribot_motor::MotorType::OB00,
  };
  const std::vector<uint32_t> default_can_ids_ = {1, 2, 3, 4, 5, 6, 7};

  // Configuration
  std::string can_interface_{"can1"};
  std::string arm_prefix_;
  std::string node_namespace_;
  bool can_fd_{false};
  ControlMode control_mode_{ControlMode::MIT};

  std::atomic<double> csp_speed_limit_{0.5};
  std::atomic<double> speed_mode_limit_{0.5};
  std::atomic<int> speed_velocity_law_{0};
  std::atomic<double> speed_kout_{20.0};
  std::atomic<double> speed_acceleration_{10.0};
  std::atomic<uint32_t> state_polling_divider_{0};
  std::atomic<int64_t> mit_write_recv_timeout_us_{0};

  // Shared CAN bus channel (Layer 1 owner)
  std::shared_ptr<CanBusChannel> channel_;

  // Safety modules (7-DOF arm only)
  TorqueGuardRuntime torque_guard_;
  MotorFaultHold motor_fault_hold_;
  bool pause_logged_{false};
  bool transport_logged_{false};
  bool pause_cleanup_busy_{false};
  uint64_t logged_pause_epoch_{0};
  std::chrono::steady_clock::time_point pause_cleanup_attempt_{};
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr pause_list_client_;
  rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr pause_switch_client_;
  rclcpp::Node::SharedPtr rearm_client_node_;
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr rearm_list_client_;
  rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr rearm_switch_client_;

  std::atomic<bool> health_expected_active_{false};
  std::atomic<bool> safety_fault_active_{false};
  std::atomic<bool> safety_disable_sent_{false};
  std::mutex safety_fault_mutex_;
  std::string safety_fault_reason_;

  // Joint names and interfaces (strictly 7 joints)
  std::array<std::string, ARM_DOF> joint_names_{};
  std::array<double, ARM_DOF> pos_commands_{};
  std::array<double, ARM_DOF> vel_commands_{};
  std::array<double, ARM_DOF> tau_commands_{};
  std::array<double, ARM_DOF> kp_commands_{};
  std::array<double, ARM_DOF> kd_commands_{};
  std::array<double, ARM_DOF> pos_states_{};
  std::array<double, ARM_DOF> vel_states_{};
  std::array<double, ARM_DOF> tau_states_{};

  std::array<double, ARM_DOF> last_valid_pos_states_{};
  std::array<double, ARM_DOF> last_valid_vel_states_{};
  std::array<double, ARM_DOF> last_valid_tau_states_{};
  std::array<double, ARM_DOF> last_valid_temperature_states_{};
  std::array<uint64_t, ARM_DOF> last_valid_rx_steady_ns_{};
  std::array<bool, ARM_DOF> state_initialized_{};
  std::array<uint64_t, ARM_DOF> rejected_state_counts_{};
  std::array<int, ARM_DOF> last_reject_reason_{};

  // Dynamic gains (7 arm joints only)
  std::array<double, ARM_DOF> kp_values_{150.0, 150.0, 150.0, 150.0, 50.0, 50.0, 50.0};
  std::array<double, ARM_DOF> kd_values_{15.0, 15.0, 20.0, 15.0, 2.5, 2.5, 2.5};
  std::mutex kp_kd_mutex_;

  // Telemetry & trace caches
  std::mutex telemetry_mutex_;
  std::array<double, ARM_DOF + 1> latest_torque_{};
  std::array<double, ARM_DOF + 1> latest_temperature_{};
  uint64_t kp_kd_sequence_{0};
  uint64_t motor_torque_sequence_{0};
  uint64_t motor_temperature_sequence_{0};
  uint64_t motor_health_sequence_{0};
  uint64_t motor_state_trace_sequence_{0};
  uint64_t velocity_trace_sequence_{0};

  std::mutex motor_health_mutex_;
  std::array<MotorHealthSample, 8> motor_health_samples_{};
  std::array<int, 8> last_health_alarm_{};
  std::array<uint64_t, 8> last_health_log_ns_{};

  std::mutex velocity_trace_mutex_;
  std::array<double, ARM_DOF> latest_target_velocity_{};
  std::array<double, ARM_DOF> latest_measured_velocity_{};

  WriteTraceRing write_trace_ring_;
  uint64_t write_trace_sequence_{0};
  ControlCycleTraceRing control_cycle_trace_ring_;
  uint64_t control_cycle_read_sequence_{0};
  uint64_t control_cycle_read_begin_ns_{0};
  uint64_t control_cycle_read_end_ns_{0};

  // Non-blocking CAN transactions processed on read()
  std::mutex motor_filter_request_mutex_;
  std::shared_ptr<MotorFilterTransaction> motor_filter_transaction_;
  std::mutex recover_motor_request_mutex_;
  std::shared_ptr<RecoverMotorTransaction> recover_motor_transaction_;

  // Burst pacing & polling state
  uint64_t state_polling_cycle_{0};
  bool paused_poll_initialized_{false};
  uint64_t paused_poll_epoch_{0};
  uint64_t last_paused_poll_ns_{0};
  std::size_t paused_poll_index_{0};
  bool paused_hold_sent_{false};
  uint64_t last_paused_hold_epoch_{0};
  uint64_t last_cycle_tx_ns_{0};
  int cached_can_socket_fd_{-1};
  bool cached_socket_is_af_can_{false};
  int cycle_burst_pacing_override_{0};
  bool skip_startup_sleeps_{false};

  // Parameter, telemetry & service ROS 2 node
  rclcpp::Node::SharedPtr param_node_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr kp_kd_state_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr motor_torque_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr motor_temperature_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr motor_health_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr motor_state_trace_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr velocity_trace_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr write_trace_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr control_cycle_trace_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr bus_stats_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr safety_alert_publisher_;

  rclcpp::TimerBase::SharedPtr kp_kd_state_timer_;
  rclcpp::TimerBase::SharedPtr telemetry_timer_;
  rclcpp::TimerBase::SharedPtr motor_health_timer_;
  rclcpp::TimerBase::SharedPtr motor_state_trace_timer_;
  rclcpp::TimerBase::SharedPtr velocity_trace_timer_;
  rclcpp::TimerBase::SharedPtr write_trace_timer_;
  rclcpp::TimerBase::SharedPtr control_cycle_trace_timer_;
  rclcpp::TimerBase::SharedPtr safety_alert_timer_;
  rclcpp::TimerBase::SharedPtr bus_stats_timer_;

  rclcpp::Service<openarmx_interfaces::srv::Watchdog>::SharedPtr watchdog_service_;
  rclcpp::Service<openarmx_interfaces::srv::MotorFilterParameter>::SharedPtr
      motor_filter_parameter_service_;
  rclcpp::Service<openarmx_interfaces::srv::MotorParameterDirectory>::SharedPtr
      motor_parameter_directory_service_;
  rclcpp::Service<openarmx_interfaces::srv::RecoverMotor>::SharedPtr recover_motor_service_;

  rclcpp::executors::SingleThreadedExecutor::SharedPtr param_executor_;
  std::thread param_spin_thread_;
  std::atomic<bool> param_spin_thread_active_{false};
};

}  // namespace openarmx_hardware
