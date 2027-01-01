// Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
//
// Copyright (c) 2026 Tianjin Oribot Intelligent Robot Co., Ltd.
// https://www.openarmx.com

#include "openarmx_hardware/arm_hardware.hpp"
#include "openarmx_hardware/startup_handshake.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <sys/socket.h>
#include <thread>
#include <utility>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"
#include <openarmx/oribot_motor/oribot_motor_control.hpp>

namespace openarmx_hardware {

namespace {

std::string to_lower_copy(std::string value) {
  std::transform(value.begin(), value.end(), value.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return value;
}

}  // namespace

uint64_t ArmHardware::steady_now_ns() noexcept {
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count());
}

std::array<double, ArmHardware::ARM_DOF> ArmHardware::motor_direction_multipliers() noexcept {
  return {-1.0, -1.0, -1.0, -1.0, -1.0, -1.0, -1.0};
}

ArmHardware::ArmHardware() {
  kp_commands_.fill(std::numeric_limits<double>::quiet_NaN());
  kd_commands_.fill(std::numeric_limits<double>::quiet_NaN());
  last_valid_temperature_states_.fill(25.0);
  latest_torque_.fill(std::numeric_limits<double>::quiet_NaN());
  latest_temperature_.fill(std::numeric_limits<double>::quiet_NaN());
  latest_target_velocity_.fill(0.0);
  latest_measured_velocity_.fill(0.0);
}

ArmHardware::~ArmHardware() {
  if (auto group = motor_fault_hold_.group()) {
    const std::size_t arm_idx = (arm_prefix_ == "right_") ? 1 : 0;
    group->arm_active[arm_idx].store(false, std::memory_order_release);
    group->arm_ready[arm_idx].store(false, std::memory_order_release);
    group->arm_configured[arm_idx].store(false, std::memory_order_release);
  }
  if (param_spin_thread_active_.exchange(false)) {
    if (param_executor_) {
      param_executor_->cancel();
    }
    if (param_spin_thread_.joinable()) {
      param_spin_thread_.join();
    }
  }
  if (channel_) {
    channel_->unregister_arm();
    channel_.reset();
  }
}

bool ArmHardware::parse_config(const hardware_interface::HardwareInfo& info) {
  auto get_param = [&](const std::string& key, const std::string& fallback) {
    const auto it = info.hardware_parameters.find(key);
    return it != info.hardware_parameters.end() ? it->second : fallback;
  };

  can_interface_ = get_param("can_interface", "can1");
  arm_prefix_ = get_param("arm_prefix", "");
  node_namespace_ = get_param("node_namespace", "");
  can_fd_ = (to_lower_copy(get_param("can_fd", "false")) == "true");

  const std::string mode_str = to_lower_copy(get_param("control_mode", "mit"));
  if (mode_str == "csp") {
    control_mode_ = ControlMode::CSP;
  } else if (mode_str == "speed") {
    control_mode_ = ControlMode::SPEED;
  } else if (mode_str == "mit") {
    control_mode_ = ControlMode::MIT;
  } else {
    RCLCPP_ERROR(rclcpp::get_logger("ArmHardware"),
                 "Unsupported control_mode '%s' (expected mit, csp, or speed)",
                 mode_str.c_str());
    return false;
  }

  auto parse_positive = [&](const std::string& key, double fallback, bool allow_zero = false) {
    const auto it = info.hardware_parameters.find(key);
    if (it == info.hardware_parameters.end()) return fallback;
    try {
      const double v = std::stod(it->second);
      if (std::isfinite(v) && (allow_zero ? v >= 0.0 : v > 0.0)) return v;
    } catch (const std::exception&) {
    }
    return fallback;
  };

  csp_speed_limit_.store(parse_positive("csp_speed_limit", 0.5), std::memory_order_relaxed);
  const double default_speed_cap = (control_mode_ == ControlMode::SPEED)
                                       ? csp_speed_limit_.load(std::memory_order_relaxed)
                                       : 0.5;
  speed_mode_limit_.store(
      parse_positive("speed_mode_limit", default_speed_cap), std::memory_order_relaxed);
  speed_kout_.store(parse_positive("speed_kout", 20.0, true), std::memory_order_relaxed);
  speed_acceleration_.store(
      parse_positive("speed_acceleration", 10.0, true), std::memory_order_relaxed);

  const auto law_it = info.hardware_parameters.find("speed_velocity_law");
  if (law_it != info.hardware_parameters.end()) {
    try {
      const int law = std::stoi(law_it->second);
      if (law >= 0 && law <= 2) {
        speed_velocity_law_.store(law, std::memory_order_relaxed);
      }
    } catch (const std::exception&) {
    }
  }

  // Enforce strict 7-DOF boundary (zero J8 / gripper coupling).
  if (info.joints.size() != ARM_DOF) {
    RCLCPP_ERROR(rclcpp::get_logger("ArmHardware"),
                 "ArmHardware strictly expects %zu joints (J1..J7), got %zu. "
                 "Mount J8/gripper via openarmx_hardware/GripperHardware.",
                 ARM_DOF, info.joints.size());
    return false;
  }
  for (std::size_t i = 0; i < ARM_DOF; ++i) {
    const std::string& jname = info.joints[i].name;
    const std::string lower = to_lower_copy(jname);
    if (lower.find("finger") != std::string::npos ||
        lower.find("gripper") != std::string::npos) {
      RCLCPP_ERROR(rclcpp::get_logger("ArmHardware"),
                   "ArmHardware refuses gripper/end-effector joint '%s'", jname.c_str());
      return false;
    }
    joint_names_[i] = jname;
  }

  RCLCPP_INFO(rclcpp::get_logger("ArmHardware"),
              "Configured pure 7-DOF ArmHardware: CAN=%s, prefix='%s', can_fd=%s, mode=%s",
              can_interface_.c_str(), arm_prefix_.c_str(),
              can_fd_ ? "true" : "false", mode_str.c_str());
  return true;
}

hardware_interface::CallbackReturn ArmHardware::on_init(
    const hardware_interface::HardwareInfo& info) {
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  if (!parse_config(info)) {
    return CallbackReturn::ERROR;
  }

  // Acquire shared physical CAN bus channel and register Layer-1 arm motors (J1..J7).
  try {
    channel_ = CanBusScheduler::instance().acquire(can_interface_, can_fd_);
    channel_->register_arm(default_motor_types_, default_can_ids_, default_can_ids_);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("ArmHardware"),
                 "Failed to acquire/register CAN bus '%s': %s",
                 can_interface_.c_str(), e.what());
    channel_.reset();
    return CallbackReturn::ERROR;
  }

  // Standard ROS 2 parameter, telemetry, and diagnostic node name expected by
  // RViz2 panels (MotorLoadPanel, KpKdPanel, RepeatabilityPanel) and Manager.
  const std::string node_name = "openarmx_" + arm_prefix_ + "hardware_params";
  const std::string node_ns = node_namespace_.empty() ? "" : ("/" + node_namespace_);
  param_node_ = std::make_shared<rclcpp::Node>(node_name, node_ns);

  try {
    torque_guard_.configure(info, param_node_);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(param_node_->get_logger(), "Torque guard configuration failed: %s", e.what());
    return CallbackReturn::ERROR;
  }

  try {
    std::vector<std::string> joints(joint_names_.begin(), joint_names_.end());
    const auto gravity = param_node_->has_parameter("torque_guard_gravity")
                             ? param_node_->get_parameter("torque_guard_gravity").as_double_array()
                             : std::vector<double>{0.0, 0.0, -9.81};
    const double ff_scale = param_node_->has_parameter("torque_guard_feedforward_scale")
                                ? param_node_->get_parameter("torque_guard_feedforward_scale").as_double()
                                : 0.8;
    motor_fault_hold_.configure(
        info.original_xml, joints, fault_pause_group(node_namespace_),
        arm_prefix_ == "right_", {gravity.at(0), gravity.at(1), gravity.at(2)}, ff_scale);

    const std::string manager =
        (node_namespace_.empty() ? "" : ("/" + node_namespace_)) + "/controller_manager/";
    pause_list_client_ =
        param_node_->create_client<controller_manager_msgs::srv::ListControllers>(
            manager + "list_controllers");
    pause_switch_client_ =
        param_node_->create_client<controller_manager_msgs::srv::SwitchController>(
            manager + "switch_controller");
    rearm_client_node_ = std::make_shared<rclcpp::Node>(node_name + "_rearm", node_ns);
    rearm_list_client_ =
        rearm_client_node_->create_client<controller_manager_msgs::srv::ListControllers>(
            manager + "list_controllers");
    rearm_switch_client_ =
        rearm_client_node_->create_client<controller_manager_msgs::srv::SwitchController>(
            manager + "switch_controller");
  } catch (const std::exception& e) {
    RCLCPP_ERROR(param_node_->get_logger(), "Motor fault hold configuration failed: %s", e.what());
    return CallbackReturn::ERROR;
  }

  for (std::size_t i = 0; i < ARM_DOF; ++i) {
    param_node_->declare_parameter("kp_joint" + std::to_string(i + 1), kp_values_[i]);
    param_node_->declare_parameter("kd_joint" + std::to_string(i + 1), kd_values_[i]);
  }
  param_node_->declare_parameter<int64_t>("state_polling_divider", 0);
  param_node_->declare_parameter<int64_t>("mit_write_recv_timeout_us", 0);
  int64_t resolved_polling_divider = 0;
  param_node_->get_parameter("state_polling_divider", resolved_polling_divider);
  state_polling_divider_.store(
      static_cast<uint32_t>(std::clamp<int64_t>(resolved_polling_divider, 0, 100)),
      std::memory_order_relaxed);
  int64_t resolved_mit_timeout_us = 0;
  param_node_->get_parameter("mit_write_recv_timeout_us", resolved_mit_timeout_us);
  mit_write_recv_timeout_us_.store(
      std::clamp<int64_t>(resolved_mit_timeout_us, 0, 1000),
      std::memory_order_relaxed);

  param_node_->declare_parameter<double>("csp_speed_limit", csp_speed_limit_.load());
  param_node_->declare_parameter<double>("speed_mode_limit", speed_mode_limit_.load());
  param_node_->declare_parameter<double>("speed_kout", speed_kout_.load());
  param_node_->declare_parameter<double>("speed_acceleration", speed_acceleration_.load());
  param_node_->declare_parameter<int64_t>("speed_velocity_law", speed_velocity_law_.load());

  const auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  kp_kd_state_publisher_ =
      param_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
          "~/kp_kd_state", latched_qos);
  motor_torque_publisher_ =
      param_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
          "~/motor_torque", rclcpp::SensorDataQoS());
  motor_temperature_publisher_ =
      param_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
          "~/motor_temperature", rclcpp::SensorDataQoS());
  motor_health_publisher_ =
      param_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
          "~/motor_health", rclcpp::SensorDataQoS());
  motor_state_trace_publisher_ =
      param_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
          "~/motor_state_trace", rclcpp::SensorDataQoS());
  velocity_trace_publisher_ =
      param_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
          "~/velocity_trace", rclcpp::SensorDataQoS());
  write_trace_publisher_ =
      param_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
          "~/write_trace", rclcpp::SensorDataQoS());
  control_cycle_trace_publisher_ =
      param_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
          "~/control_cycle_trace", rclcpp::SensorDataQoS());
  bus_stats_publisher_ =
      param_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
          "~/bus_stats", rclcpp::SensorDataQoS());
  safety_alert_publisher_ =
      param_node_->create_publisher<std_msgs::msg::String>(
          "~/safety_alert", latched_qos);

  kp_kd_state_timer_ = param_node_->create_wall_timer(
      std::chrono::milliseconds(100), std::bind(&ArmHardware::publish_kp_kd_state, this));
  telemetry_timer_ = param_node_->create_wall_timer(
      std::chrono::milliseconds(20), std::bind(&ArmHardware::publish_telemetry, this));
  motor_health_timer_ = param_node_->create_wall_timer(
      std::chrono::milliseconds(100), std::bind(&ArmHardware::publish_motor_health, this));
  motor_state_trace_timer_ = param_node_->create_wall_timer(
      std::chrono::milliseconds(20), std::bind(&ArmHardware::publish_motor_state_trace, this));
  velocity_trace_timer_ = param_node_->create_wall_timer(
      std::chrono::milliseconds(20), std::bind(&ArmHardware::publish_velocity_trace, this));
  write_trace_timer_ = param_node_->create_wall_timer(
      std::chrono::milliseconds(20), std::bind(&ArmHardware::publish_write_trace, this));
  control_cycle_trace_timer_ = param_node_->create_wall_timer(
      std::chrono::milliseconds(20), std::bind(&ArmHardware::publish_control_cycle_trace, this));
  safety_alert_timer_ = param_node_->create_wall_timer(
      std::chrono::milliseconds(100), std::bind(&ArmHardware::publish_safety_alert, this));
  bus_stats_timer_ = param_node_->create_wall_timer(
      std::chrono::milliseconds(100), std::bind(&ArmHardware::publish_bus_stats, this));

  watchdog_service_ = param_node_->create_service<openarmx_interfaces::srv::Watchdog>(
      "~/watchdog",
      std::bind(&ArmHardware::watchdog_callback, this,
                std::placeholders::_1, std::placeholders::_2));
  motor_filter_parameter_service_ =
      param_node_->create_service<openarmx_interfaces::srv::MotorFilterParameter>(
          "~/motor_filter_parameter",
          std::bind(&ArmHardware::motor_filter_parameter_callback, this,
                    std::placeholders::_1, std::placeholders::_2));
  motor_parameter_directory_service_ =
      param_node_->create_service<openarmx_interfaces::srv::MotorParameterDirectory>(
          "~/motor_parameter_directory",
          std::bind(&ArmHardware::motor_parameter_directory_callback, this,
                    std::placeholders::_1, std::placeholders::_2));
  recover_motor_service_ =
      param_node_->create_service<openarmx_interfaces::srv::RecoverMotor>(
          "~/recover_motor",
          std::bind(&ArmHardware::recover_motor_callback, this,
                    std::placeholders::_1, std::placeholders::_2));

  param_callback_handle_ = param_node_->add_on_set_parameters_callback(
      std::bind(&ArmHardware::parameters_callback, this, std::placeholders::_1));

  param_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  param_executor_->add_node(param_node_);
  param_spin_thread_active_.store(true);
  param_spin_thread_ = std::thread([this]() {
    while (param_spin_thread_active_.load() && rclcpp::ok()) {
      param_executor_->spin_some(std::chrono::milliseconds(10));
    }
  });

  publish_safety_alert();
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> ArmHardware::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> interfaces;
  interfaces.reserve(ARM_DOF * 3 + 2);
  for (std::size_t i = 0; i < ARM_DOF; ++i) {
    interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_POSITION, &pos_states_[i]);
    interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_VELOCITY, &vel_states_[i]);
    interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_EFFORT, &tau_states_[i]);
  }
  if (torque_guard_.enabled()) {
    interfaces.emplace_back(joint_names_[0], "torque_guard_state", &torque_guard_.state_interface);
    interfaces.emplace_back(joint_names_[0], "torque_guard_event", &torque_guard_.event_interface);
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> ArmHardware::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.reserve(ARM_DOF * 5);
  for (std::size_t i = 0; i < ARM_DOF; ++i) {
    interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_POSITION, &pos_commands_[i]);
    interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_VELOCITY, &vel_commands_[i]);
    interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_EFFORT, &tau_commands_[i]);
    for (const auto& iface : info_.joints[i].command_interfaces) {
      if (iface.name == "kp") {
        interfaces.emplace_back(joint_names_[i], "kp", &kp_commands_[i]);
      } else if (iface.name == "kd") {
        interfaces.emplace_back(joint_names_[i], "kd", &kd_commands_[i]);
      }
    }
  }
  return interfaces;
}

bool ArmHardware::request_fresh_arm_states(const std::string& context) {
  auto motors = channel_->bus().get_arm().get_motors();
  if (motors.size() != ARM_DOF) {
    RCLCPP_ERROR(rclcpp::get_logger("ArmHardware"),
                 "%s: expected %zu arm motors, got %zu", context.c_str(), ARM_DOF, motors.size());
    return false;
  }

  const auto begin_ns = steady_now_ns();
  const auto deadline_ns = begin_ns + 250000000ULL;
  const auto max_age_ns = static_cast<uint64_t>(
      (torque_guard_.enabled() ? torque_guard_.feedback_timeout_s() : 0.250) * 1e9);

  while (channel_->receive_epoch().lower_bound_ns() < begin_ns) {
    if (steady_now_ns() >= deadline_ns) {
      RCLCPP_ERROR(rclcpp::get_logger("ArmHardware"),
                   "%s: no empty CAN receive boundary within 250 ms", context.c_str());
      return false;
    }
    channel_->drain_rx_bounded(1000, 64, 1000);
    if (channel_->receive_epoch().lower_bound_ns() < begin_ns) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  const auto boundary_ns = channel_->receive_epoch().lower_bound_ns();
  std::array<uint64_t, ARM_DOF> prev_seq{};
  for (std::size_t i = 0; i < ARM_DOF; ++i) {
    prev_seq[i] = motors[i]->get_state_sequence();
  }

  // Targeted refresh of arm motors ONLY (never touches co-bus end-effectors).
  channel_->bus().get_arm().refresh_all();

  while (steady_now_ns() < deadline_ns) {
    channel_->drain_rx_bounded(1000, 64, 1000);
    const uint64_t now_ns = steady_now_ns();
    if (now_ns >= deadline_ns) break;
    bool all_fresh = true;
    for (std::size_t i = 0; i < ARM_DOF; ++i) {
      all_fresh = all_fresh && fresh_startup_state(
          motors[i]->get_state_sequence(), prev_seq[i],
          motors[i]->get_last_rx_steady_ns(), boundary_ns, now_ns, max_age_ns);
    }
    if (all_fresh) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return false;
}

bool ArmHardware::verify_preserved_current_limits() {
  using namespace openarmx::oribot_motor;
  auto& arm = channel_->bus().get_arm();
  const auto motors = arm.get_all_motors();
  const auto devices = arm.get_all_devices();
  if (motors.size() != ARM_DOF || devices.size() != ARM_DOF) return false;

  arm.set_callback_mode_all(CallbackMode::STATE_AND_PARAM);
  bool valid = true;
  for (std::size_t i = 0; i < ARM_DOF; ++i) {
    motors[i]->clear_param(MotorParam::LIMIT_CUR);
    const auto query = CanPacketEncoder::create_query_param_command(*motors[i], MotorParam::LIMIT_CUR);
    const bool sent = channel_->send_blocking_frame(devices[i], query);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (sent && !motors[i]->has_param(MotorParam::LIMIT_CUR) &&
           std::chrono::steady_clock::now() < deadline) {
      channel_->drain_rx_bounded(1000, 64, 1000);
    }
    const double amperes = motors[i]->has_param(MotorParam::LIMIT_CUR)
                               ? motors[i]->get_param(MotorParam::LIMIT_CUR)
                               : std::numeric_limits<double>::quiet_NaN();
    if (!sent || !valid_position_speed_current_limit(motors[i]->get_motor_type(), amperes)) {
      RCLCPP_ERROR(rclcpp::get_logger("ArmHardware"),
                   "Refusing CSP/Speed activation: J%zu LIMIT_CUR invalid (%.6f A)",
                   i + 1, amperes);
      valid = false;
      break;
    }
  }
  arm.set_callback_mode_all(CallbackMode::STATE);
  return valid;
}

void ArmHardware::configure_motor_mit_mode(
    openarmx::oribot_motor::Motor* motor,
    openarmx::oribot_motor::OribotCANDevice* device) {
  channel_->send_blocking_frame(device, openarmx::oribot_motor::mit_set_mode_packet(*motor));
  if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(2));
}

void ArmHardware::configure_motor_csp_mode(
    openarmx::oribot_motor::Motor* motor,
    openarmx::oribot_motor::OribotCANDevice* device) {
  using namespace openarmx::oribot_motor;
  channel_->send_blocking_frame(device, csp_set_mode_packet(*motor));
  if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(2));

  const auto& limits = MOTOR_LIMIT_PARAMS[static_cast<std::size_t>(motor->get_motor_type())];
  const double applied = std::min(
      csp_speed_limit_.load(std::memory_order_relaxed), static_cast<double>(limits.vMax));
  channel_->send_blocking_frame(
      device, csp_set_speed_limit_packet(*motor, static_cast<float>(applied)));
  if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(2));
}

void ArmHardware::configure_motor_speed_mode(
    openarmx::oribot_motor::Motor* motor,
    openarmx::oribot_motor::OribotCANDevice* device) {
  using namespace openarmx::oribot_motor;
  channel_->send_blocking_frame(device, speed_set_mode_packet(*motor));
  if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(2));

  channel_->send_blocking_frame(
      device, speed_set_acceleration_packet(
                  *motor, static_cast<float>(speed_acceleration_.load(std::memory_order_relaxed))));
  if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(2));

  channel_->send_blocking_frame(device, speed_set_target_velocity_packet(*motor, 0.0f));
  if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(2));
}

bool ArmHardware::prepare_mit_motors() {
  std::lock_guard<std::mutex> lock(channel_->bus_mutex());
  auto& arm = channel_->bus().get_arm();
  auto motors = arm.get_all_motors();
  auto devices = arm.get_all_devices();
  for (std::size_t i = 0; i < motors.size() && i < devices.size(); ++i) {
    if (!channel_->disable_motor(motors[i], devices[i])) return false;
  }
  if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  for (std::size_t i = 0; i < motors.size() && i < devices.size(); ++i) {
    configure_motor_mit_mode(motors[i], devices[i]);
  }
  return true;
}

bool ArmHardware::prepare_csp_motors() {
  std::lock_guard<std::mutex> lock(channel_->bus_mutex());
  auto& arm = channel_->bus().get_arm();
  auto motors = arm.get_all_motors();
  auto devices = arm.get_all_devices();
  for (std::size_t i = 0; i < motors.size() && i < devices.size(); ++i) {
    if (!channel_->disable_motor(motors[i], devices[i])) return false;
  }
  if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  if (!verify_preserved_current_limits()) {
    return false;
  }
  for (std::size_t i = 0; i < motors.size() && i < devices.size(); ++i) {
    configure_motor_csp_mode(motors[i], devices[i]);
  }
  return true;
}

bool ArmHardware::prepare_speed_motors() {
  std::lock_guard<std::mutex> lock(channel_->bus_mutex());
  auto& arm = channel_->bus().get_arm();
  auto motors = arm.get_all_motors();
  auto devices = arm.get_all_devices();
  for (std::size_t i = 0; i < motors.size() && i < devices.size(); ++i) {
    if (!channel_->disable_motor(motors[i], devices[i])) return false;
  }
  if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  if (!verify_preserved_current_limits()) {
    return false;
  }
  for (std::size_t i = 0; i < motors.size() && i < devices.size(); ++i) {
    configure_motor_speed_mode(motors[i], devices[i]);
  }
  return true;
}

hardware_interface::CallbackReturn ArmHardware::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  if (!channel_) return CallbackReturn::ERROR;

  {
    std::lock_guard<std::mutex> lock(channel_->bus_mutex());
    channel_->bus().get_arm().set_callback_mode_all(
        openarmx::oribot_motor::CallbackMode::STATE);
    if (!request_fresh_arm_states("arm configure preflight")) {
      latch_safety_fault("missing fresh arm motor state during configure");
      return CallbackReturn::ERROR;
    }
    const auto motors = channel_->bus().get_arm().get_motors();
    for (std::size_t i = 0; i < ARM_DOF && i < motors.size(); ++i) {
      if (motors[i]->has_error()) {
        latch_safety_fault("arm J" + std::to_string(i + 1) + " configure preflight fault");
        return CallbackReturn::ERROR;
      }
    }
  }

  if (control_mode_ == ControlMode::MIT && !prepare_mit_motors()) {
    return CallbackReturn::ERROR;
  }
  if (control_mode_ == ControlMode::CSP && !prepare_csp_motors()) {
    return CallbackReturn::ERROR;
  }
  if (control_mode_ == ControlMode::SPEED && !prepare_speed_motors()) {
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

bool ArmHardware::activate_prepared_motors() {
  using namespace openarmx::oribot_motor;
  const bool csp = (control_mode_ == ControlMode::CSP);
  const bool speed = (control_mode_ == ControlMode::SPEED);
  std::lock_guard<std::mutex> lock(channel_->bus_mutex());
  auto& arm = channel_->bus().get_arm();
  auto motors = arm.get_all_motors();
  auto devices = arm.get_all_devices();
  if (motors.size() != ARM_DOF || devices.size() != ARM_DOF) return false;

  const auto fail = [&](const char* reason) {
    RCLCPP_ERROR(rclcpp::get_logger("ArmHardware"),
                 "[%s] arm activation failed: %s; disabling arm J1..J7",
                 arm_prefix_.c_str(), reason);
    for (std::size_t i = 0; i < ARM_DOF; ++i) {
      channel_->disable_motor(motors[i], devices[i]);
    }
    return false;
  };

  std::vector<CANPacket> hold_packets;
  std::array<uint64_t, ARM_DOF> before{};
  const auto directions = motor_direction_multipliers();
  const auto max_age_ns = static_cast<uint64_t>(
      (torque_guard_.enabled() ? torque_guard_.feedback_timeout_s() : 0.250) * 1e9);

  for (std::size_t i = 0; i < ARM_DOF; ++i) {
    const double raw = motors[i]->get_position();
    if (!std::isfinite(raw) || motors[i]->has_error() ||
        !fresh_startup_state(motors[i]->get_state_sequence(), 0,
                             motors[i]->get_last_rx_steady_ns(), 1,
                             steady_now_ns(), max_age_ns)) {
      return fail("invalid measured arm position or motor fault");
    }
    before[i] = motors[i]->get_state_sequence();
    const double joint_pos = raw * directions[i];
    pos_commands_[i] = joint_pos;
    vel_commands_[i] = 0.0;
    tau_commands_[i] = 0.0;
    pos_states_[i] = joint_pos;
    vel_states_[i] = 0.0;
    last_valid_pos_states_[i] = joint_pos;
    last_valid_vel_states_[i] = 0.0;
    if (motors[i]->get_last_rx_steady_ns() > 0) {
      last_valid_rx_steady_ns_[i] = motors[i]->get_last_rx_steady_ns();
    }
    state_initialized_[i] = true;

    if (csp) {
      hold_packets.push_back(csp_set_target_position_packet(*motors[i], static_cast<float>(raw)));
      if (!channel_->send_blocking_frame(devices[i], hold_packets.back())) {
        return fail("initial LOC_REF transmission failed");
      }
      if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::microseconds(200));
    } else if (speed) {
      hold_packets.push_back(speed_set_target_velocity_packet(*motors[i], 0.0f));
      if (!channel_->send_blocking_frame(devices[i], hold_packets.back())) {
        return fail("initial SPD_REF zero-hold transmission failed");
      }
      if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::microseconds(200));
    } else {
      MotionControlParam cmd{};
      {
        std::lock_guard<std::mutex> gain_lock(kp_kd_mutex_);
        cmd.kp = kp_values_[i];
        cmd.kd = kd_values_[i];
      }
      cmd.position = raw;
      hold_packets.push_back(CanPacketEncoder::create_motion_control_command(*motors[i], cmd));
    }
  }

  const auto started = std::chrono::steady_clock::now();
  const auto started_ns = static_cast<uint64_t>(std::chrono::duration_cast<
      std::chrono::nanoseconds>(started.time_since_epoch()).count());
  const char* err = startup_handshake(
      ARM_DOF,
      [&](std::size_t i) {
        if (motors[i]->has_error() ||
            !fresh_startup_state(motors[i]->get_state_sequence(), 0,
                                 motors[i]->get_last_rx_steady_ns(), 1,
                                 steady_now_ns(), max_age_ns)) {
          return false;
        }
        const bool sent = channel_->send_blocking_frame(
            devices[i], CanPacketEncoder::create_enable_command(*motors[i]));
        if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::microseconds(200));
        return sent;
      },
      [&](std::size_t i) {
        const bool sent = channel_->send_blocking_frame(devices[i], hold_packets[i]);
        if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::microseconds(200));
        return sent;
      },
      [&] {
        arm.refresh_all();
        channel_->drain_rx_bounded(1000, 64, 1000);
      },
      [&](std::size_t i) {
        if (motors[i]->has_error()) return StartupObservation::Fault;
        return fresh_startup_state(motors[i]->get_state_sequence(), before[i],
                                   motors[i]->get_last_rx_steady_ns(), started_ns,
                                   steady_now_ns(), max_age_ns) &&
                       motors[i]->get_pattern() == 2
                   ? StartupObservation::Ready
                   : StartupObservation::Waiting;
      },
      [&] { return std::chrono::steady_clock::now() - started < std::chrono::milliseconds(150); },
      [&] {
        if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(2));
      });
  if (err != nullptr) {
    return fail(err);
  }
  return true;
}

hardware_interface::CallbackReturn ArmHardware::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  if (!channel_) return CallbackReturn::ERROR;

  {
    std::lock_guard<std::mutex> lock(channel_->bus_mutex());
    channel_->bus().get_arm().set_callback_mode_all(
        openarmx::oribot_motor::CallbackMode::STATE);
    if (!request_fresh_arm_states("arm activation preflight")) {
      latch_safety_fault("missing fresh arm motor state before enable");
      return CallbackReturn::ERROR;
    }
    const auto motors = channel_->bus().get_arm().get_motors();
    if (torque_guard_.enabled()) {
      openarmx_control_core::Seven q{};
      const auto dirs = motor_direction_multipliers();
      for (std::size_t i = 0; i < ARM_DOF; ++i) {
        q[i] = motors[i]->get_position() * dirs[i];
      }
      std::size_t invalid_joint = 0;
      if (!torque_guard_.activation_position_valid(q, invalid_joint)) {
        latch_safety_fault("J" + std::to_string(invalid_joint + 1) +
                           " outside protected model limits before enable");
        return CallbackReturn::ERROR;
      }
    }
    for (std::size_t i = 0; i < ARM_DOF; ++i) {
      if (motors[i]->has_error()) {
        latch_safety_fault("arm J" + std::to_string(i + 1) + " activation preflight fault");
        return CallbackReturn::ERROR;
      }
    }
  }

  if (!activate_prepared_motors()) return CallbackReturn::ERROR;

  torque_guard_.activate();
  {
    std::lock_guard<std::mutex> lock(channel_->bus_mutex());
    last_cycle_tx_ns_ = steady_now_ns();
    paused_hold_sent_ = false;
    last_paused_hold_epoch_ = 0;
    paused_poll_initialized_ = false;
    paused_poll_epoch_ = 0;
    last_paused_poll_ns_ = 0;
    paused_poll_index_ = 0;
  }
  health_expected_active_.store(true, std::memory_order_release);
  if (auto group = motor_fault_hold_.group()) {
    const std::size_t arm_idx = (arm_prefix_ == "right_") ? 1 : 0;
    group->arm_active[arm_idx].store(true, std::memory_order_release);
  }
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ArmHardware::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  torque_guard_.deactivate();
  health_expected_active_.store(false, std::memory_order_release);
  if (auto group = motor_fault_hold_.group()) {
    const std::size_t arm_idx = (arm_prefix_ == "right_") ? 1 : 0;
    group->arm_active[arm_idx].store(false, std::memory_order_release);
    group->arm_ready[arm_idx].store(false, std::memory_order_release);
    group->torque_guard_locked[arm_idx].store(false, std::memory_order_release);
  }
  if (!channel_) return CallbackReturn::SUCCESS;

  using namespace openarmx::oribot_motor;
  std::lock_guard<std::mutex> lock(channel_->bus_mutex());
  last_cycle_tx_ns_ = 0;
  paused_hold_sent_ = false;
  last_paused_hold_epoch_ = 0;
  paused_poll_initialized_ = false;
  paused_poll_epoch_ = 0;
  last_paused_poll_ns_ = 0;
  paused_poll_index_ = 0;

  auto& arm = channel_->bus().get_arm();
  auto motors = arm.get_all_motors();
  auto devices = arm.get_all_devices();

  if (control_mode_ == ControlMode::SPEED) {
    for (std::size_t i = 0; i < motors.size() && i < devices.size(); ++i) {
      channel_->send_blocking_frame(
          devices[i], openarmx::oribot_motor::speed_set_target_velocity_packet(*motors[i], 0.0f));
    }
    if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  // Strictly disable ONLY arm J1..J7 (never touches co-bus end-effectors!).
  for (std::size_t i = 0; i < motors.size() && i < devices.size(); ++i) {
    channel_->disable_motor(motors[i], devices[i]);
  }
  channel_->drain_rx_bounded(0, 64, 500);
  return CallbackReturn::SUCCESS;
}

bool ArmHardware::send_cycle_packet(
    std::size_t joint,
    openarmx::oribot_motor::OribotCANDevice* device,
    const openarmx::oribot_motor::CANPacket& packet,
    MotorFaultHold::TxPhase phase) {
  int err = 0;
  if (channel_->try_send_arm_frame(device, packet, &err)) {
    return true;
  }
  motor_fault_hold_.transmit_failed(joint, err, phase);
  torque_guard_.motor_fault_pause();
  return false;
}

bool ArmHardware::poll_single_arm_state(std::size_t joint) {
  using namespace openarmx::oribot_motor;
  if (joint >= ARM_DOF) return true;
  auto& arm = channel_->bus().get_arm();
  auto* motor = arm.get_motor(static_cast<int>(joint));
  if (motor == nullptr) return false;
  auto* device = arm.get_device(motor->get_send_can_id());
  return send_cycle_packet(
      joint, device, CanPacketEncoder::create_state_request_command(*motor),
      MotorFaultHold::TxPhase::Poll);
}

void ArmHardware::poll_arm_states() {
  for (std::size_t i = 0; i < ARM_DOF; ++i) {
    if (!poll_single_arm_state(i)) {
      break;
    }
  }
}

void ArmHardware::observe_arm_faults() {
  std::array<FaultObservation, 8> obs{};
  const auto now_ns = steady_now_ns();
  uint64_t max_valid_age_ns = 0;
  int worst_reject_reason = 0;
  {
    std::lock_guard<std::mutex> lock(motor_health_mutex_);
    for (std::size_t i = 0; i < ARM_DOF; ++i) {
      const auto& s = motor_health_samples_[i];
      obs[i] = {s.present, s.pattern, s.fault, s.sequence,
                (s.rx_ns > 0 && now_ns >= s.rx_ns) ? (now_ns - s.rx_ns) : UINT64_MAX};
      const auto accepted = last_valid_rx_steady_ns_[i];
      const uint64_t valid_age =
          (accepted > 0 && now_ns >= accepted) ? (now_ns - accepted) : UINT64_MAX;
      max_valid_age_ns = std::max(max_valid_age_ns, valid_age);
      if (last_reject_reason_[i] != 0 && worst_reject_reason == 0) {
        worst_reject_reason = last_reject_reason_[i];
      }
      obs[i].age_ns = std::max(obs[i].age_ns, valid_age);
    }
  }
  // Index 7 (J8) is NOT controlled by ArmHardware — strictly decoupled!
  obs[7].present = false;

  if (auto group = motor_fault_hold_.group()) {
    const std::size_t arm_idx = (arm_prefix_ == "right_") ? 1 : 0;
    group->arm_max_valid_age_ns[arm_idx].store(max_valid_age_ns, std::memory_order_release);
    group->arm_last_reject_reason[arm_idx].store(worst_reject_reason, std::memory_order_release);
  }

  openarmx_control_core::Seven q{}, dq{};
  for (std::size_t i = 0; i < ARM_DOF; ++i) {
    q[i] = pos_states_[i];
    dq[i] = vel_states_[i];
  }
  motor_fault_hold_.observe(obs, q, dq, 0.0, now_ns);
  if (motor_fault_hold_.paused()) {
    torque_guard_.motor_fault_pause();
  }
}

void ArmHardware::write_motor_fault_hold(double dt) {
  using namespace openarmx::oribot_motor;
  openarmx_control_core::Seven q{}, v{}, tau{}, kp{}, kd{};
  {
    std::lock_guard<std::mutex> lock(kp_kd_mutex_);
    for (std::size_t i = 0; i < ARM_DOF; ++i) {
      kp[i] = kp_values_[i];
      kd[i] = kd_values_[i];
    }
  }
  motor_fault_hold_.output(dt, q, v, tau, kp, kd);
  // Keep exported command interfaces aligned with measured positions & zero velocity
  // during pause so reactivated motion controllers never bumpless-handoff back to
  // stale pre-fault commands on manual rearm.
  for (std::size_t i = 0; i < ARM_DOF; ++i) {
    if (std::isfinite(pos_states_[i])) {
      pos_commands_[i] = pos_states_[i];
    }
    vel_commands_[i] = 0.0;
    tau_commands_[i] = (control_mode_ == ControlMode::MIT &&
                        motor_fault_hold_.command_allowed(i) &&
                        std::isfinite(tau[i]))
                           ? tau[i]
                           : 0.0;
  }
  {
    std::lock_guard<std::mutex> vlock(velocity_trace_mutex_);
    for (std::size_t i = 0; i < ARM_DOF; ++i) {
      latest_target_velocity_[i] = (control_mode_ == ControlMode::SPEED) ? 0.0 : v[i];
    }
  }

  const uint64_t epoch = motor_fault_hold_.pause_epoch();
  const uint64_t now_ns = steady_now_ns();
  if (paused_hold_sent_ && epoch == last_paused_hold_epoch_ &&
      should_skip_catchup_tx(now_ns)) {
    return;
  }

  const auto dirs = motor_direction_multipliers();
  auto& arm = channel_->bus().get_arm();
  auto motors = arm.get_all_motors();
  auto devices = arm.get_all_devices();
  for (std::size_t i = 0; i < ARM_DOF && i < motors.size() && i < devices.size(); ++i) {
    if (!motor_fault_hold_.command_allowed(i)) continue;
    CANPacket packet;
    if (control_mode_ == ControlMode::MIT) {
      MotionControlParam cmd{};
      cmd.kp = kp[i];
      cmd.kd = kd[i];
      cmd.position = q[i] * dirs[i];
      cmd.velocity = v[i] * dirs[i];
      cmd.torque = tau[i] * dirs[i];
      packet = CanPacketEncoder::create_motion_control_command(*motors[i], cmd);
    } else if (control_mode_ == ControlMode::CSP) {
      packet = csp_set_target_position_packet(*motors[i], static_cast<float>(q[i] * dirs[i]));
    } else {
      packet = speed_set_target_velocity_packet(*motors[i], 0.0f);
    }
    if (!send_cycle_packet(i, devices[i], packet, MotorFaultHold::TxPhase::FaultHold)) {
      break;
    }
  }
  paused_hold_sent_ = true;
  last_paused_hold_epoch_ = epoch;
  last_cycle_tx_ns_ = steady_now_ns();
  channel_->drain_rx_bounded(0, 64, 250);
}

void ArmHardware::suspend_faulted_controllers() {
  auto group = motor_fault_hold_.group();
  const uint64_t pause_ep = motor_fault_hold_.pause_epoch();
  const uint64_t cleanup_fault_epoch = motor_fault_hold_.fault_epoch();
  if (logged_pause_epoch_ != pause_ep) {
    pause_logged_ = false;
    transport_logged_ = false;
    logged_pause_epoch_ = pause_ep;
  }
  if (motor_fault_hold_.transport_failed() && !transport_logged_) {
    RCLCPP_ERROR(param_node_->get_logger(),
                 "CAN TRANSMISSION FAILED [%s]: %s; stop/hold delivery unconfirmed; "
                 "normal references blocked, no automatic resume",
                 arm_prefix_.c_str(), motor_fault_hold_.description().c_str());
    transport_logged_ = true;
  }
  if (!pause_logged_) {
    RCLCPP_ERROR(param_node_->get_logger(),
                 "MOTION PAUSED [%s]: %s (group=%s fault_epoch=%llu); "
                 "healthy motors attempt hold (delivery unconfirmed), "
                 "faulted motors inhibited; no automatic resume/enable",
                 arm_prefix_.c_str(), motor_fault_hold_.description().c_str(),
                 group ? group->group_id.c_str() : "none",
                 static_cast<unsigned long long>(cleanup_fault_epoch));
    pause_logged_ = true;
  }
  // Never deactivate controllers while a group-level manual rearm transaction is active.
  if (group && group->rearm_in_progress.load(std::memory_order_acquire)) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  if (!pause_list_client_ || !pause_switch_client_ || pause_cleanup_busy_ ||
      now - pause_cleanup_attempt_ < std::chrono::seconds(1)) {
    return;
  }
  pause_cleanup_attempt_ = now;
  if (!pause_list_client_->service_is_ready() || !pause_switch_client_->service_is_ready()) {
    RCLCPP_ERROR_THROTTLE(param_node_->get_logger(), *param_node_->get_clock(), 5000,
                          "Motion remains blocked in hardware; controller-manager cleanup service unavailable");
    return;
  }

  // The list callback and any follow-up switch share one cleanup operation.
  struct CleanupOpGuard {
    ArmHardware* self;
    std::shared_ptr<FaultPauseGroup> grp;
    CleanupOpGuard(ArmHardware* owner, const std::shared_ptr<FaultPauseGroup>& group)
        : self(owner), grp(group) {
      self->pause_cleanup_busy_ = true;
      if (grp) {
        grp->pending_cleanup_ops.fetch_add(1, std::memory_order_acq_rel);
      }
    }
    CleanupOpGuard(const CleanupOpGuard&) = delete;
    CleanupOpGuard& operator=(const CleanupOpGuard&) = delete;
    ~CleanupOpGuard() {
      self->pause_cleanup_busy_ = false;
      if (grp) {
        grp->pending_cleanup_ops.fetch_sub(1, std::memory_order_acq_rel);
      }
    }
  };
  auto op_guard = std::make_shared<CleanupOpGuard>(this, group);

  using List = controller_manager_msgs::srv::ListControllers;
  using Switch = controller_manager_msgs::srv::SwitchController;
  const std::size_t arm_idx = (arm_prefix_ == "right_") ? 1 : 0;
  pause_list_client_->async_send_request(
      std::make_shared<List::Request>(),
      [this, group, cleanup_fault_epoch, arm_idx, op_guard](
          rclcpp::Client<List>::SharedFuture future) {
        // Fence stale async callback against unlock, newer fault epoch, or active rearm.
        if (!motor_fault_hold_.paused() ||
            motor_fault_hold_.fault_epoch() != cleanup_fault_epoch ||
            (group && group->rearm_in_progress.load(std::memory_order_acquire))) {
          return;
        }
        const auto list_resp = future.get();
        if (!list_resp) {
          return;
        }
        std::vector<std::string> active_arm_ctrls;
        for (const auto& controller : list_resp->controller) {
          if (controller.state != "active") continue;
          bool owns = false;
          for (const auto& iface : controller.claimed_interfaces) {
            for (const auto& joint : joint_names_) {
              if (iface.compare(0, joint.size() + 1, joint + "/") == 0) {
                owns = true;
                break;
              }
            }
            if (owns) break;
          }
          if (owns) active_arm_ctrls.push_back(controller.name);
        }

        if (group) {
          std::lock_guard<std::mutex> lock(group->controller_mutex);
          if (motor_fault_hold_.fault_epoch() != cleanup_fault_epoch) {
            return;
          }
          if (group->snapshot_fault_epoch != cleanup_fault_epoch) {
            group->snapshot_fault_epoch = cleanup_fault_epoch;
            group->snapshot_captured = {false, false};
            group->restore_target_controller = {};
            group->restore_target_ambiguous = {false, false};
            group->cleanup_history = {};
            group->paused_controllers.clear();
          }
          // Capture the verified pre-fault restore target ONLY ONCE per arm per fault epoch.
          if (!group->snapshot_captured[arm_idx]) {
            group->snapshot_captured[arm_idx] = true;
            if (active_arm_ctrls.size() == 1) {
              group->restore_target_controller[arm_idx] = active_arm_ctrls[0];
              group->restore_target_ambiguous[arm_idx] = false;
            } else if (active_arm_ctrls.size() > 1) {
              group->restore_target_controller[arm_idx].clear();
              group->restore_target_ambiguous[arm_idx] = true;
            } else {
              group->restore_target_controller[arm_idx].clear();
              group->restore_target_ambiguous[arm_idx] = false;
            }
            group->paused_controllers.clear();
            for (std::size_t a = 0; a < 2; ++a) {
              if (!group->restore_target_controller[a].empty()) {
                group->paused_controllers.push_back(group->restore_target_controller[a]);
              }
            }
          }
          // Subsequent deactivations update ONLY cleanup_history, never the restore target!
          for (const auto& name : active_arm_ctrls) {
            auto& hist = group->cleanup_history[arm_idx];
            if (std::find(hist.begin(), hist.end(), name) == hist.end()) {
              hist.push_back(name);
            }
          }
        }

        if (active_arm_ctrls.empty()) {
          return;
        }
        auto request = std::make_shared<Switch::Request>();
        request->deactivate_controllers = active_arm_ctrls;
        request->strictness = Switch::Request::BEST_EFFORT;
        request->timeout.sec = 1;
        pause_switch_client_->async_send_request(
            request,
            [this, group, cleanup_fault_epoch, active_arm_ctrls, op_guard](
                rclcpp::Client<Switch>::SharedFuture result) {
              const bool ok = result.get()->ok;
              const bool stale =
                  !motor_fault_hold_.paused() ||
                  motor_fault_hold_.fault_epoch() != cleanup_fault_epoch;
              std::string list_str;
              for (const auto& n : active_arm_ctrls) {
                if (!list_str.empty()) list_str += ",";
                list_str += n;
              }
              if (ok) {
                RCLCPP_WARN(param_node_->get_logger(),
                            "Fault pause [%s] (fault_epoch=%llu%s): deactivated [%s]; "
                            "hardware/state broadcaster remain active",
                            arm_prefix_.c_str(),
                            static_cast<unsigned long long>(cleanup_fault_epoch),
                            stale ? ", stale-callback" : "",
                            list_str.c_str());
              } else {
                RCLCPP_ERROR(param_node_->get_logger(),
                             "Fault pause [%s] (fault_epoch=%llu%s): cleanup failed for [%s]; "
                             "hardware hold remains latched",
                             arm_prefix_.c_str(),
                             static_cast<unsigned long long>(cleanup_fault_epoch),
                             stale ? ", stale-callback" : "",
                             list_str.c_str());
              }
            });
      });
}

bool ArmHardware::validate_motor_state(
    std::size_t index, double position, double velocity, double torque,
    double temperature, double dt, int& reason_code) const {
  using openarmx::oribot_motor::MOTION_CONTROL_LIMITS;
  reason_code = 0;
  if (index >= default_motor_types_.size() || !std::isfinite(position) ||
      !std::isfinite(velocity) || !std::isfinite(torque)) {
    reason_code = 1;
    return false;
  }
  const auto& limits =
      MOTION_CONTROL_LIMITS[static_cast<std::size_t>(default_motor_types_[index])];
  if (std::abs(position) > limits.pMax + 0.05 ||
      std::abs(velocity) > limits.vMax + 0.5 ||
      std::abs(torque) > limits.tMax + 1.0) {
    reason_code = 2;
    return false;
  }
  if (std::abs(velocity) >= 0.995 * limits.vMax &&
      std::abs(torque) >= 0.995 * limits.tMax) {
    reason_code = 3;
    return false;
  }
  if (state_initialized_[index] && dt > 1e-6) {
    const double effective_dt = std::min(dt, 0.2);
    const double max_delta = std::max(0.25, limits.vMax * effective_dt * 4.0 + 0.05);
    if (std::abs(position - last_valid_pos_states_[index]) > max_delta) {
      reason_code = 4;
      return false;
    }
  }
  (void)temperature;
  return true;
}

bool ArmHardware::cycle_burst_pacing_enabled() noexcept {
  if (cycle_burst_pacing_override_ > 0) return true;
  if (cycle_burst_pacing_override_ < 0 || can_fd_ || !channel_) return false;
  const int fd = channel_->bus().get_master_can_device_collection().get_socket_fd();
  if (fd < 0) return false;
  if (fd != cached_can_socket_fd_) {
    sockaddr_storage addr{};
    socklen_t len = sizeof(addr);
    cached_socket_is_af_can_ =
        (getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &len) == 0 &&
         addr.ss_family == AF_CAN);
    cached_can_socket_fd_ = fd;
  }
  return cached_socket_is_af_can_;
}

uint64_t ArmHardware::min_cycle_tx_interval_ns() const noexcept {
  return control_mode_ == ControlMode::MIT ? 1300000ULL : 2200000ULL;
}

bool ArmHardware::should_skip_catchup_tx(uint64_t now_ns) noexcept {
  if (!cycle_burst_pacing_enabled()) return false;
  if (last_cycle_tx_ns_ == 0 || now_ns <= last_cycle_tx_ns_) return false;
  return (now_ns - last_cycle_tx_ns_) < min_cycle_tx_interval_ns();
}

hardware_interface::return_type ArmHardware::read(
    const rclcpp::Time& /*time*/, const rclcpp::Duration& period) {
  if (!channel_) return hardware_interface::return_type::ERROR;
  control_cycle_read_begin_ns_ = steady_now_ns();
  std::lock_guard<std::mutex> lock(channel_->bus_mutex());

  process_motor_filter_transaction(true);
  process_recover_motor_transaction(true);

  const auto divider = state_polling_divider_.load(std::memory_order_relaxed);
  const auto cycle = state_polling_cycle_++;
  if (divider > 0) {
    if (!motor_fault_hold_.paused()) {
      paused_poll_initialized_ = false;
    }
    if ((cycle % divider) == 0) {
      poll_arm_states();
    }
  } else if (motor_fault_hold_.paused()) {
    const uint64_t epoch = motor_fault_hold_.pause_epoch();
    if (!paused_poll_initialized_ || paused_poll_epoch_ != epoch) {
      paused_poll_initialized_ = true;
      paused_poll_epoch_ = epoch;
      last_paused_poll_ns_ = control_cycle_read_begin_ns_;
      paused_poll_index_ = 0;
    } else {
      constexpr uint64_t kPausedSinglePollIntervalNs = 12000000ULL;
      if (control_cycle_read_begin_ns_ > last_paused_poll_ns_ &&
          (control_cycle_read_begin_ns_ - last_paused_poll_ns_) >= kPausedSinglePollIntervalNs) {
        poll_single_arm_state(paused_poll_index_ % ARM_DOF);
        ++paused_poll_index_;
        last_paused_poll_ns_ = control_cycle_read_begin_ns_;
      }
    }
  } else {
    paused_poll_initialized_ = false;
  }

  // Shared RX drain: updates arm J1..J7 AND any co-bus Layer-2 end-effectors.
  channel_->drain_rx_bounded(control_mode_ == ControlMode::MIT ? 0 : 500, 64, 500);

  process_recover_motor_transaction(false);
  process_motor_filter_transaction(false);

  const auto arm_motors = channel_->bus().get_arm().get_motors();
  const auto dirs = motor_direction_multipliers();
  for (std::size_t i = 0; i < ARM_DOF && i < arm_motors.size(); ++i) {
    const double sign = dirs[i];
    const double pos = arm_motors[i]->get_position() * sign;
    const double vel = arm_motors[i]->get_velocity() * sign;
    const double tau = arm_motors[i]->get_torque() * sign;
    const double temp = arm_motors[i]->get_temperature();
    const auto rx_ns = arm_motors[i]->get_last_rx_steady_ns();

    double dt = period.seconds();
    if (state_initialized_[i] && rx_ns > last_valid_rx_steady_ns_[i]) {
      dt = static_cast<double>(rx_ns - last_valid_rx_steady_ns_[i]) * 1e-9;
    }
    if (!std::isfinite(dt) || dt <= 1e-6) dt = period.seconds();

    int reason = 0;
    if (validate_motor_state(i, pos, vel, tau, temp, dt, reason)) {
      pos_states_[i] = pos;
      vel_states_[i] = vel;
      tau_states_[i] = tau;
      last_valid_pos_states_[i] = pos;
      last_valid_vel_states_[i] = vel;
      last_valid_tau_states_[i] = tau;
      if (rx_ns > 0) last_valid_rx_steady_ns_[i] = rx_ns;
      if (std::isfinite(temp) && temp >= -40.0 && temp <= 150.0) {
        last_valid_temperature_states_[i] = temp;
      }
      last_reject_reason_[i] = 0;
      state_initialized_[i] = true;
    } else {
      ++rejected_state_counts_[i];
      last_reject_reason_[i] = reason;
      pos_states_[i] = last_valid_pos_states_[i];
      vel_states_[i] = last_valid_vel_states_[i];
      tau_states_[i] = last_valid_tau_states_[i];
    }
  }

  {
    std::lock_guard<std::mutex> vlock(velocity_trace_mutex_);
    for (std::size_t i = 0; i < ARM_DOF; ++i) {
      latest_measured_velocity_[i] = vel_states_[i];
    }
  }

  // Passive read-only peek of co-bus J8 (if registered on this CAN channel)
  // solely for RViz MotorLoadPanel slot-8 telemetry display (zero control coupling).
  auto* co_bus_j8 = channel_->peek_ee_motor_locked(8);
  {
    std::lock_guard<std::mutex> hlock(motor_health_mutex_);
    for (std::size_t i = 0; i < ARM_DOF; ++i) {
      auto* m = (i < arm_motors.size()) ? arm_motors[i] : nullptr;
      auto& s = motor_health_samples_[i];
      s.present = true;
      if (m != nullptr) {
        s.pattern = m->get_pattern();
        s.fault = m->get_error_code();
        s.rx_ns = m->get_last_rx_steady_ns();
        s.sequence = m->get_state_sequence();
      }
    }
    auto& s8 = motor_health_samples_[7];
    s8.present = (co_bus_j8 != nullptr);
    if (co_bus_j8 != nullptr) {
      s8.pattern = co_bus_j8->get_pattern();
      s8.fault = co_bus_j8->get_error_code();
      s8.rx_ns = co_bus_j8->get_last_rx_steady_ns();
      s8.sequence = co_bus_j8->get_state_sequence();
    } else {
      s8.pattern = -1;
      s8.fault = 0;
      s8.rx_ns = 0;
      s8.sequence = 0;
    }
  }

  if (health_expected_active_.load(std::memory_order_acquire)) {
    observe_arm_faults();
    if (torque_guard_.enabled()) {
      openarmx_control_core::GuardSample sample;
      for (std::size_t i = 0; i < ARM_DOF; ++i) {
        sample.q[i] = pos_states_[i];
        sample.dq[i] = vel_states_[i];
        sample.tau[i] = tau_states_[i];
        sample.received[i] = static_cast<double>(last_valid_rx_steady_ns_[i]) * 1e-9;
        sample.sequence[i] = last_valid_rx_steady_ns_[i];
        sample.running[i] = arm_motors[i]->get_pattern() == 2;
        sample.fault[i] = arm_motors[i]->has_error();
      }
      torque_guard_.observe(sample, TorqueGuardRuntime::steady(), motor_fault_hold_.paused());
      if (auto group = motor_fault_hold_.group()) {
        const std::size_t arm_idx = (arm_prefix_ == "right_") ? 1 : 0;
        group->torque_guard_locked[arm_idx].store(
            torque_guard_.state_interface == 7.0, std::memory_order_release);
      }
    } else if (auto group = motor_fault_hold_.group()) {
      const std::size_t arm_idx = (arm_prefix_ == "right_") ? 1 : 0;
      group->torque_guard_locked[arm_idx].store(false, std::memory_order_release);
    }
  }

  {
    std::lock_guard<std::mutex> tlock(telemetry_mutex_);
    for (std::size_t i = 0; i < ARM_DOF; ++i) {
      latest_torque_[i] = tau_states_[i];
      latest_temperature_[i] = last_valid_temperature_states_[i];
    }
    latest_torque_[ARM_DOF] = (co_bus_j8 != nullptr)
                                  ? co_bus_j8->get_torque()
                                  : std::numeric_limits<double>::quiet_NaN();
    if (co_bus_j8 != nullptr) {
      const double t8 = co_bus_j8->get_temperature();
      latest_temperature_[ARM_DOF] =
          (std::isfinite(t8) && t8 >= -40.0 && t8 <= 150.0)
              ? t8
              : std::numeric_limits<double>::quiet_NaN();
    } else {
      latest_temperature_[ARM_DOF] = std::numeric_limits<double>::quiet_NaN();
    }
  }

  control_cycle_read_end_ns_ = steady_now_ns();
  ++control_cycle_read_sequence_;
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type ArmHardware::write(
    const rclcpp::Time& /*time*/, const rclcpp::Duration& period) {
  if (!channel_) return hardware_interface::return_type::ERROR;

  WriteTraceRecord trace{};
  trace.sequence = ++write_trace_sequence_;
  trace.write_enter_ns = steady_now_ns();

  std::lock_guard<std::mutex> lock(channel_->bus_mutex());
  trace.lock_acquired_ns = steady_now_ns();

  if (safety_fault_active_.load(std::memory_order_acquire)) {
    if (!safety_disable_sent_.exchange(true)) {
      auto& arm = channel_->bus().get_arm();
      auto motors = arm.get_all_motors();
      auto devices = arm.get_all_devices();
      for (std::size_t i = 0; i < motors.size() && i < devices.size(); ++i) {
        channel_->disable_motor(motors[i], devices[i]);
      }
    }
    trace.result = 1;
    trace.write_exit_ns = steady_now_ns();
    write_trace_ring_.push(trace);
    record_control_cycle(trace, period);
    return hardware_interface::return_type::ERROR;
  }

  if (!health_expected_active_.load(std::memory_order_acquire)) {
    return hardware_interface::return_type::OK;
  }

  const uint64_t now_ns = steady_now_ns();
  // Advance the 250 Hz master bus tick (Layer 1 priority).
  channel_->begin_arm_tick(now_ns);

  if (motor_fault_hold_.paused()) {
    channel_->mark_arm_tx_fault();
    write_motor_fault_hold(period.seconds());
    trace.result = 2;
    trace.write_exit_ns = steady_now_ns();
    write_trace_ring_.push(trace);
    record_control_cycle(trace, period);
    return hardware_interface::return_type::OK;
  }
  paused_hold_sent_ = false;

  openarmx_control_core::Seven guard_q{}, guard_v{}, guard_tau{}, guard_kp{}, guard_kd{};
  bool guarded = false;
  try {
    guarded = torque_guard_.output(period.seconds(), guard_q, guard_v, guard_tau, guard_kp, guard_kd);
  } catch (const std::exception& e) {
    latch_safety_fault(std::string("invalid protection output: ") + e.what());
    trace.result = 1;
    trace.write_exit_ns = steady_now_ns();
    write_trace_ring_.push(trace);
    record_control_cycle(trace, period);
    return hardware_interface::return_type::ERROR;
  }

  if (should_skip_catchup_tx(now_ns)) {
    trace.write_exit_ns = steady_now_ns();
    write_trace_ring_.push(trace);
    record_control_cycle(trace, period);
    return hardware_interface::return_type::OK;
  }

  const auto dirs = motor_direction_multipliers();
  auto& arm = channel_->bus().get_arm();
  bool tx_ok = true;
  trace.arm_tx_begin_ns = steady_now_ns();

  if (control_mode_ == ControlMode::MIT) {
    using namespace openarmx::oribot_motor;
    std::array<MotionControlParam, ARM_DOF> cmds{};
    {
      std::lock_guard<std::mutex> gain_lock(kp_kd_mutex_);
      for (std::size_t i = 0; i < ARM_DOF; ++i) {
        cmds[i].kp = guarded ? guard_kp[i] : (std::isfinite(kp_commands_[i]) ? kp_commands_[i] : kp_values_[i]);
        cmds[i].kd = guarded ? guard_kd[i] : (std::isfinite(kd_commands_[i]) ? kd_commands_[i] : kd_values_[i]);
        cmds[i].position = (guarded ? guard_q[i] : pos_commands_[i]) * dirs[i];
        const double joint_vel = guarded ? guard_v[i] : vel_commands_[i];
        cmds[i].velocity = joint_vel * dirs[i];
        cmds[i].torque = (guarded ? guard_tau[i] : tau_commands_[i]) * dirs[i];
      }
    }
    {
      std::lock_guard<std::mutex> vlock(velocity_trace_mutex_);
      for (std::size_t i = 0; i < ARM_DOF; ++i) {
        latest_target_velocity_[i] = guarded ? guard_v[i] : vel_commands_[i];
      }
    }
    for (std::size_t i = 0; i < ARM_DOF; ++i) {
      auto* motor = arm.get_motor(static_cast<int>(i));
      auto* device = arm.get_device(motor->get_send_can_id());
      if (!send_cycle_packet(
              i, device, CanPacketEncoder::create_motion_control_command(*motor, cmds[i]),
              MotorFaultHold::TxPhase::ArmCommand)) {
        tx_ok = false;
        break;
      }
    }
  } else if (control_mode_ == ControlMode::CSP) {
    using namespace openarmx::oribot_motor;
    auto motors = arm.get_all_motors();
    auto devices = arm.get_all_devices();
    {
      std::lock_guard<std::mutex> vlock(velocity_trace_mutex_);
      for (std::size_t i = 0; i < ARM_DOF; ++i) {
        latest_target_velocity_[i] = vel_commands_[i];
      }
    }
    for (std::size_t i = 0; i < ARM_DOF && i < motors.size(); ++i) {
      const float target = static_cast<float>((guarded ? guard_q[i] : pos_commands_[i]) * dirs[i]);
      if (!send_cycle_packet(
              i, devices[i], csp_set_target_position_packet(*motors[i], target),
              MotorFaultHold::TxPhase::ArmCommand)) {
        tx_ok = false;
        break;
      }
    }
  } else {
    using namespace openarmx::oribot_motor;
    auto motors = arm.get_all_motors();
    auto devices = arm.get_all_devices();
    const double cap = speed_mode_limit_.load(std::memory_order_acquire);
    const double kout = speed_kout_.load(std::memory_order_acquire);
    const int law = speed_velocity_law_.load(std::memory_order_acquire);
    for (std::size_t i = 0; i < ARM_DOF && i < motors.size(); ++i) {
      const auto& limits = MOTOR_LIMIT_PARAMS[static_cast<std::size_t>(motors[i]->get_motor_type())];
      const double limit = std::min(cap, static_cast<double>(limits.vMax));
      double req = kout * (pos_commands_[i] - pos_states_[i]);
      if (law == 1) req += vel_commands_[i];
      else if (law == 2) req = vel_commands_[i];
      const double joint_target = std::clamp(req, -limit, limit);
      {
        std::lock_guard<std::mutex> vlock(velocity_trace_mutex_);
        latest_target_velocity_[i] = joint_target;
      }
      const float target = static_cast<float>(joint_target * dirs[i]);
      if (!send_cycle_packet(
              i, devices[i], speed_set_target_velocity_packet(*motors[i], target),
              MotorFaultHold::TxPhase::ArmCommand)) {
        tx_ok = false;
        break;
      }
    }
  }
  trace.arm_tx_end_ns = steady_now_ns();

  if (!tx_ok || motor_fault_hold_.paused()) {
    channel_->mark_arm_tx_fault();
    write_motor_fault_hold(period.seconds());
    trace.result = 2;
    trace.write_exit_ns = steady_now_ns();
    write_trace_ring_.push(trace);
    record_control_cycle(trace, period);
    return hardware_interface::return_type::OK;
  }

  last_cycle_tx_ns_ = steady_now_ns();
  trace.recv_begin_ns = last_cycle_tx_ns_;
  const int recv_us = (control_mode_ == ControlMode::MIT)
                          ? static_cast<int>(mit_write_recv_timeout_us_.load(std::memory_order_relaxed))
                          : 0;
  channel_->drain_rx_bounded(recv_us, 64, std::max(250, recv_us));
  trace.recv_end_ns = steady_now_ns();
  trace.write_exit_ns = trace.recv_end_ns;
  write_trace_ring_.push(trace);
  record_control_cycle(trace, period);
  return hardware_interface::return_type::OK;
}

void ArmHardware::latch_safety_fault(const std::string& reason) {
  if (auto group = motor_fault_hold_.group()) {
    group->safety_fault[arm_prefix_ == "right_" ? 1 : 0].store(true);
  }
  bool expected = false;
  if (safety_fault_active_.compare_exchange_strong(expected, true)) {
    {
      std::lock_guard<std::mutex> lock(safety_fault_mutex_);
      safety_fault_reason_ = reason;
    }
    safety_disable_sent_.store(false);
    RCLCPP_ERROR(rclcpp::get_logger("ArmHardware"),
                 "SAFETY FAULT latched [%s]: %s; command writes will stop",
                 arm_prefix_.c_str(), reason.c_str());
    publish_safety_alert();
  }
}

rcl_interfaces::msg::SetParametersResult ArmHardware::parameters_callback(
    const std::vector<rclcpp::Parameter>& parameters) {
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;
  res.reason = "success";

  std::lock_guard<std::mutex> lock(kp_kd_mutex_);
  for (const auto& p : parameters) {
    const std::string& name = p.get_name();
    if (name.rfind("kp_joint", 0) == 0) {
      const int parsed = std::stoi(name.substr(8));
      if (parsed >= 1 && static_cast<std::size_t>(parsed) <= ARM_DOF) {
        kp_values_[static_cast<std::size_t>(parsed - 1)] = p.as_double();
      } else {
        res.successful = false;
        res.reason = "ArmHardware owns J1..J7 only; use gripper_hardware_params for J8";
      }
    } else if (name.rfind("kd_joint", 0) == 0) {
      const int parsed = std::stoi(name.substr(8));
      if (parsed >= 1 && static_cast<std::size_t>(parsed) <= ARM_DOF) {
        kd_values_[static_cast<std::size_t>(parsed - 1)] = p.as_double();
      } else {
        res.successful = false;
        res.reason = "ArmHardware owns J1..J7 only; use gripper_hardware_params for J8";
      }
    } else if (name == "state_polling_divider") {
      const int64_t v = p.as_int();
      if (v < 0 || v > 100) { res.successful = false; res.reason = "out of [0,100]"; }
      else state_polling_divider_.store(static_cast<uint32_t>(v), std::memory_order_relaxed);
    } else if (name == "mit_write_recv_timeout_us") {
      const int64_t v = p.as_int();
      if (v < 0 || v > 1000) { res.successful = false; res.reason = "out of [0,1000]"; }
      else mit_write_recv_timeout_us_.store(v, std::memory_order_relaxed);
    } else if (name == "csp_speed_limit") {
      const double v = p.as_double();
      if (!std::isfinite(v) || v <= 0.0 || v > 15.0) { res.successful = false; res.reason = "invalid csp_speed_limit"; }
      else csp_speed_limit_.store(v, std::memory_order_release);
    } else if (name == "speed_mode_limit") {
      const double v = p.as_double();
      if (!std::isfinite(v) || v <= 0.0 || v > 15.0) { res.successful = false; res.reason = "invalid speed_mode_limit"; }
      else speed_mode_limit_.store(v, std::memory_order_release);
    } else if (name == "speed_kout") {
      const double v = p.as_double();
      if (!std::isfinite(v) || v < 0.0 || v > 1000.0) { res.successful = false; res.reason = "invalid speed_kout"; }
      else speed_kout_.store(v, std::memory_order_release);
    } else if (name == "speed_acceleration") {
      const double v = p.as_double();
      if (!std::isfinite(v) || v < 0.0 || v > 1000.0) { res.successful = false; res.reason = "invalid speed_acceleration"; }
      else speed_acceleration_.store(v, std::memory_order_release);
    } else if (name == "speed_velocity_law") {
      const int64_t v = p.as_int();
      if (v < 0 || v > 2) { res.successful = false; res.reason = "invalid speed_velocity_law"; }
      else speed_velocity_law_.store(static_cast<int>(v), std::memory_order_release);
    }
  }
  return res;
}

// ============================================================================
// Telemetry & Trace Publishers (100% wire-compatible with RViz2 & Manager)
// ============================================================================

void ArmHardware::publish_kp_kd_state() {
  if (!kp_kd_state_publisher_ || !param_node_) return;
  // v2 20-float schema: [2.0, seq, stamp_sec, stamp_nsec, kp_1..7, NaN, kd_1..7, NaN]
  std_msgs::msg::Float64MultiArray msg;
  constexpr std::size_t kGainSlots = ARM_DOF + 1;
  msg.data.assign(4 + 2 * kGainSlots, std::numeric_limits<double>::quiet_NaN());
  const auto stamp_ns = param_node_->now().nanoseconds();
  msg.data[0] = 2.0;
  msg.data[1] = static_cast<double>(kp_kd_sequence_++);
  msg.data[2] = static_cast<double>(stamp_ns / 1000000000LL);
  msg.data[3] = static_cast<double>(stamp_ns % 1000000000LL);
  {
    std::lock_guard<std::mutex> lock(kp_kd_mutex_);
    for (std::size_t i = 0; i < ARM_DOF; ++i) {
      msg.data[4 + i] = kp_values_[i];
      msg.data[4 + kGainSlots + i] = kd_values_[i];
    }
  }
  kp_kd_state_publisher_->publish(msg);
}

void ArmHardware::publish_telemetry() {
  if ((!motor_torque_publisher_ && !motor_temperature_publisher_) || !param_node_) return;
  std::array<double, ARM_DOF + 1> tq{};
  std::array<double, ARM_DOF + 1> tp{};
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    tq = latest_torque_;
    tp = latest_temperature_;
  }
  const auto stamp_ns = param_node_->now().nanoseconds();

  if (motor_torque_publisher_) {
    // v1 12-float schema: [1.0, seq, sec, nsec, tau_J1..J7, tau_co_bus_J8_or_NaN]
    std_msgs::msg::Float64MultiArray tq_msg;
    tq_msg.data.assign(12, std::numeric_limits<double>::quiet_NaN());
    tq_msg.data[0] = 1.0;
    tq_msg.data[1] = static_cast<double>(motor_torque_sequence_++);
    tq_msg.data[2] = static_cast<double>(stamp_ns / 1000000000LL);
    tq_msg.data[3] = static_cast<double>(stamp_ns % 1000000000LL);
    for (std::size_t i = 0; i < ARM_DOF + 1; ++i) {
      tq_msg.data[4 + i] = tq[i];
    }
    motor_torque_publisher_->publish(tq_msg);
  }

  if (motor_temperature_publisher_) {
    // v1 12-float schema: [1.0, seq, sec, nsec, temp_J1..J7, temp_co_bus_J8_or_NaN]
    std_msgs::msg::Float64MultiArray tp_msg;
    tp_msg.data.assign(12, std::numeric_limits<double>::quiet_NaN());
    tp_msg.data[0] = 1.0;
    tp_msg.data[1] = static_cast<double>(motor_temperature_sequence_++);
    tp_msg.data[2] = static_cast<double>(stamp_ns / 1000000000LL);
    tp_msg.data[3] = static_cast<double>(stamp_ns % 1000000000LL);
    for (std::size_t i = 0; i < ARM_DOF + 1; ++i) {
      tp_msg.data[4 + i] = tp[i];
    }
    motor_temperature_publisher_->publish(tp_msg);
  }
}

void ArmHardware::publish_motor_health() {
  if (!motor_health_publisher_ || !param_node_) return;
  std::array<MotorHealthSample, 8> samples{};
  {
    std::lock_guard<std::mutex> lock(motor_health_mutex_);
    samples = motor_health_samples_;
  }
  const auto now = steady_now_ns();
  const bool active = health_expected_active_.load(std::memory_order_acquire);
  const auto stamp_ns = param_node_->now().nanoseconds();

  // v1 61-float schema: [1, seq, ros_sec, ros_nsec, expected_active, 8 * 7-field records]
  std_msgs::msg::Float64MultiArray msg;
  msg.data.assign(5 + 8 * 7, 0.0);
  msg.data[0] = 1.0;
  msg.data[1] = static_cast<double>(motor_health_sequence_++);
  msg.data[2] = static_cast<double>(stamp_ns / 1000000000LL);
  msg.data[3] = static_cast<double>(stamp_ns % 1000000000LL);
  msg.data[4] = active ? 1.0 : 0.0;

  for (std::size_t i = 0; i < 8; ++i) {
    const auto& s = samples[i];
    const auto age = (s.rx_ns > 0 && now >= s.rx_ns) ? (now - s.rx_ns) : UINT64_MAX;
    const auto health = motor_health(s.present, s.sequence, s.pattern, s.fault, age);
    const std::size_t b = 5 + i * 7;
    msg.data[b + 0] = static_cast<double>(i + 1);
    msg.data[b + 1] = s.present ? 1.0 : 0.0;
    msg.data[b + 2] = static_cast<double>(s.pattern);
    msg.data[b + 3] = static_cast<double>(s.fault);
    msg.data[b + 4] = s.sequence ? (static_cast<double>(age) * 1e-6) : -1.0;
    msg.data[b + 5] = static_cast<double>(s.sequence);
    msg.data[b + 6] = static_cast<double>(static_cast<int>(health));

    if (i < ARM_DOF) {
      const int alarm = motor_health_alarm(health, active) ? static_cast<int>(health) : 0;
      if (alarm && (alarm != last_health_alarm_[i] || now - last_health_log_ns_[i] >= 5000000000ULL)) {
        RCLCPP_ERROR(rclcpp::get_logger("ArmHardware"),
                     "[%s] J%zu motor health=%s pattern=%d fault=0x%08X feedback_age_ms=%.1f expected_active=%d",
                     arm_prefix_.c_str(), i + 1, motor_health_name(health), s.pattern,
                     s.fault, msg.data[b + 4], active);
        last_health_log_ns_[i] = now;
      } else if (!alarm && last_health_alarm_[i]) {
        RCLCPP_INFO(rclcpp::get_logger("ArmHardware"),
                    "[%s] J%zu motor health now %s expected_active=%d (alarm cleared)",
                    arm_prefix_.c_str(), i + 1, motor_health_name(health), active);
      }
      last_health_alarm_[i] = alarm;
    }
  }
  motor_health_publisher_->publish(msg);
}

void ArmHardware::publish_motor_state_trace() {
  if (!motor_state_trace_publisher_ || !channel_ || !param_node_) return;
  std::lock_guard<std::mutex> lock(channel_->bus_mutex());
  const auto motors = channel_->bus().get_arm().get_motors();
  if (motors.size() < ARM_DOF) return;

  constexpr std::size_t kRecord = 17;
  std_msgs::msg::Float64MultiArray msg;
  msg.data.assign(4 + ARM_DOF * kRecord, 0.0);
  msg.data[0] = 2.0;
  msg.data[1] = static_cast<double>(motor_state_trace_sequence_++);
  const auto stamp_ns = param_node_->now().nanoseconds();
  msg.data[2] = static_cast<double>(stamp_ns / 1000000000LL);
  msg.data[3] = static_cast<double>(stamp_ns % 1000000000LL);
  for (std::size_t i = 0; i < ARM_DOF; ++i) {
    const auto* motor = motors[i];
    const std::size_t base = 4 + i * kRecord;
    const auto& raw = motor->get_last_rx_data();
    const auto rx_ns = motor->get_last_rx_steady_ns();
    msg.data[base + 0] = static_cast<double>(i + 1);
    msg.data[base + 1] = static_cast<double>(rx_ns / 1000000000ULL);
    msg.data[base + 2] = static_cast<double>(rx_ns % 1000000000ULL);
    msg.data[base + 3] = static_cast<double>(motor->get_state_sequence());
    msg.data[base + 4] = motor->get_position();
    msg.data[base + 5] = motor->get_velocity();
    msg.data[base + 6] = motor->get_torque();
    msg.data[base + 7] = motor->get_temperature();
    msg.data[base + 8] = static_cast<double>(motor->get_last_rx_can_id());
    for (std::size_t b = 0; b < 8; ++b) {
      msg.data[base + 9 + b] = static_cast<double>(raw[b]);
    }
  }
  motor_state_trace_publisher_->publish(msg);
}

void ArmHardware::publish_velocity_trace() {
  if (!velocity_trace_publisher_ || !param_node_) return;
  std_msgs::msg::Float64MultiArray msg;
  msg.data.assign(19, std::numeric_limits<double>::quiet_NaN());
  const auto stamp_ns = param_node_->now().nanoseconds();
  msg.data[0] = 1.0;
  msg.data[1] = static_cast<double>(velocity_trace_sequence_++);
  msg.data[2] = static_cast<double>(stamp_ns / 1000000000LL);
  msg.data[3] = static_cast<double>(stamp_ns % 1000000000LL);
  msg.data[4] = (control_mode_ == ControlMode::MIT)
                    ? 0.0
                    : (control_mode_ == ControlMode::CSP ? 1.0 : 2.0);
  {
    std::lock_guard<std::mutex> lock(velocity_trace_mutex_);
    for (std::size_t i = 0; i < ARM_DOF; ++i) {
      msg.data[5 + i] = latest_target_velocity_[i];
      msg.data[12 + i] = latest_measured_velocity_[i];
    }
  }
  velocity_trace_publisher_->publish(msg);
}

void ArmHardware::publish_write_trace() {
  if (!write_trace_publisher_) return;
  std_msgs::msg::Float64MultiArray msg;
  msg.data.reserve(3 + 32 * 11);
  msg.data.push_back(1.0);
  msg.data.push_back(static_cast<double>(write_trace_ring_.dropped.load(std::memory_order_relaxed)));
  const auto count_idx = msg.data.size();
  msg.data.push_back(0.0);
  WriteTraceRecord rec{};
  std::size_t count = 0;
  while (count < 32 && write_trace_ring_.pop(rec)) {
    msg.data.insert(msg.data.end(), {
        static_cast<double>(rec.sequence),
        static_cast<double>(rec.result),
        static_cast<double>(rec.write_enter_ns),
        static_cast<double>(rec.lock_acquired_ns),
        static_cast<double>(rec.arm_tx_begin_ns),
        static_cast<double>(rec.arm_tx_end_ns),
        static_cast<double>(rec.gripper_tx_begin_ns),
        static_cast<double>(rec.gripper_tx_end_ns),
        static_cast<double>(rec.recv_begin_ns),
        static_cast<double>(rec.recv_end_ns),
        static_cast<double>(rec.write_exit_ns)});
    ++count;
  }
  if (count == 0) return;
  msg.data[count_idx] = static_cast<double>(count);
  write_trace_publisher_->publish(msg);
}

void ArmHardware::publish_control_cycle_trace() {
  if (!control_cycle_trace_publisher_) return;
  std_msgs::msg::Float64MultiArray msg;
  msg.data.reserve(3 + 32 * 8);
  msg.data.push_back(1.0);
  msg.data.push_back(static_cast<double>(
      control_cycle_trace_ring_.dropped.load(std::memory_order_relaxed)));
  const auto count_idx = msg.data.size();
  msg.data.push_back(0.0);
  ControlCycleTraceRecord rec{};
  std::size_t count = 0;
  while (count < 32 && control_cycle_trace_ring_.pop(rec)) {
    msg.data.insert(msg.data.end(), {
        static_cast<double>(rec.sequence),
        static_cast<double>(rec.read_sequence),
        static_cast<double>(rec.result),
        static_cast<double>(rec.read_begin_ns),
        static_cast<double>(rec.read_end_ns),
        static_cast<double>(rec.write_enter_ns),
        static_cast<double>(rec.write_exit_ns),
        static_cast<double>(rec.period_ns)});
    ++count;
  }
  if (count == 0) return;
  msg.data[count_idx] = static_cast<double>(count);
  control_cycle_trace_publisher_->publish(msg);
}

void ArmHardware::record_control_cycle(
    const WriteTraceRecord& write, const rclcpp::Duration& period) noexcept {
  ControlCycleTraceRecord rec{};
  rec.sequence = write.sequence;
  rec.read_sequence = control_cycle_read_sequence_;
  rec.result = write.result;
  rec.read_begin_ns = control_cycle_read_begin_ns_;
  rec.read_end_ns = control_cycle_read_end_ns_;
  rec.write_enter_ns = write.write_enter_ns;
  rec.write_exit_ns = write.write_exit_ns;
  rec.period_ns = period.nanoseconds() > 0 ? static_cast<uint64_t>(period.nanoseconds()) : 0;
  control_cycle_trace_ring_.push(rec);
}

void ArmHardware::publish_bus_stats() {
  if (!bus_stats_publisher_ || !channel_) return;
  const auto s = channel_->stats();
  std_msgs::msg::Float64MultiArray msg;
  msg.data = {
      1.0,
      static_cast<double>(s.master_ticks),
      static_cast<double>(s.arm_tx_frames),
      static_cast<double>(s.ee_tx_frames),
      static_cast<double>(s.ee_deferred_quota),
      static_cast<double>(s.ee_deferred_arm_fault),
      static_cast<double>(s.tx_errors),
      s.last_estimated_load_pct,
      s.peak_estimated_load_pct,
  };
  bus_stats_publisher_->publish(msg);
}

void ArmHardware::publish_safety_alert() {
  if (!safety_alert_publisher_) return;
  std_msgs::msg::String message;
  std::string motor_faults;
  std::string health_faults;
  std::array<MotorHealthSample, 8> samples{};
  {
    std::lock_guard<std::mutex> lock(motor_health_mutex_);
    samples = motor_health_samples_;
  }
  const auto now = steady_now_ns();
  for (std::size_t i = 0; i < ARM_DOF; ++i) {
    const auto& s = samples[i];
    if (!s.present) continue;
    char buf[40];
    std::snprintf(buf, sizeof(buf), "%sJ%zu:0x%08X",
                  motor_faults.empty() ? "" : ",", i + 1, s.fault);
    motor_faults += buf;
    const auto age = (s.rx_ns > 0 && now >= s.rx_ns) ? (now - s.rx_ns) : UINT64_MAX;
    const auto health = motor_health(s.present, s.sequence, s.pattern, s.fault, age);
    if (motor_health_alarm(health, health_expected_active_.load(std::memory_order_acquire))) {
      health_faults += (health_faults.empty() ? "" : ",") + std::string("J") +
                       std::to_string(i + 1) + ":" + motor_health_name(health);
    }
  }

  auto group = motor_fault_hold_.group();
  const std::string group_id = group ? group->group_id : "none";
  const uint64_t f_epoch = motor_fault_hold_.fault_epoch();
  const uint64_t p_epoch = motor_fault_hold_.pause_epoch();
  const bool rearming = group && group->rearm_in_progress.load(std::memory_order_acquire);
  const bool group_ready =
      motor_fault_hold_.group_ready_for_rearm(now, 500000000ULL, /*require_active=*/true);
  std::string configured_arms;
  std::string restore_target = "none";
  if (group) {
    if (group->arm_configured[0].load(std::memory_order_acquire)) configured_arms += "left";
    if (group->arm_configured[1].load(std::memory_order_acquire)) {
      if (!configured_arms.empty()) configured_arms += ",";
      configured_arms += "right";
    }
    const std::size_t arm_idx = (arm_prefix_ == "right_") ? 1 : 0;
    std::lock_guard<std::mutex> lock(group->controller_mutex);
    if (group->restore_target_ambiguous[arm_idx]) {
      restore_target = "ambiguous";
    } else if (!group->restore_target_controller[arm_idx].empty()) {
      restore_target = group->restore_target_controller[arm_idx];
    }
  }
  if (configured_arms.empty()) configured_arms = "none";

  const std::string meta =
      " group=" + group_id +
      " fault_epoch=" + std::to_string(f_epoch) +
      " pause_epoch=" + std::to_string(p_epoch) +
      " rearm=" + std::string(rearming ? "IN_PROGRESS" : "IDLE") +
      " group_ready=" + std::string(group_ready ? "1" : "0") +
      " configured_arms=" + configured_arms +
      " restore_target=" + restore_target;

  if (motor_fault_hold_.paused()) {
    suspend_faulted_controllers();
    std::string inhibited_list;
    for (std::size_t i = 0; i < ARM_DOF; ++i) {
      if (motor_fault_hold_.inhibited(i)) {
        inhibited_list += (inhibited_list.empty() ? "" : ",") + std::string("J") + std::to_string(i + 1);
      }
    }
    if (inhibited_list.empty()) inhibited_list = "none";
    message.data = "MOTION_PAUSED arm=" + arm_prefix_ + " " +
                   motor_fault_hold_.description() +
                   " healthy_motors=HOLD_ATTEMPT delivery=UNCONFIRMED inhibited=" +
                   inhibited_list + meta + " motors=" + motor_faults;
  } else if (safety_fault_active_.load(std::memory_order_acquire)) {
    std::string reason;
    {
      std::lock_guard<std::mutex> lock(safety_fault_mutex_);
      reason = safety_fault_reason_;
    }
    message.data = "FAULT_LATCHED arm=" + arm_prefix_ + " reason=" + reason +
                   meta + " motors=" + motor_faults;
  } else if (!health_faults.empty()) {
    message.data = "MOTOR_HEALTH_FAULT arm=" + arm_prefix_ + " reason=" + health_faults +
                   meta + " motors=" + motor_faults;
  } else {
    message.data = "OK arm=" + arm_prefix_ + meta + " motors=" + motor_faults;
  }
  safety_alert_publisher_->publish(message);
}

// ============================================================================
// Diagnostic, Parameter & Recovery Services (J1..J7 Arm-Scoped)
// ============================================================================

bool ArmHardware::parameter_access_gate_ok(
    const std::vector<openarmx::oribot_motor::Motor*>& motors,
    std::string& reason) const {
  if (motors.size() < ARM_DOF) {
    reason = "parameter access requires all seven arm motor states";
    return false;
  }
  const auto now_ns = steady_now_ns();
  for (std::size_t i = 0; i < ARM_DOF; ++i) {
    auto* motor = motors[i];
    const auto rx_ns = (motor != nullptr) ? motor->get_last_rx_steady_ns() : 0;
    if (motor == nullptr || rx_ns == 0 || now_ns < rx_ns ||
        now_ns - rx_ns > 100000000ULL) {
      reason = "parameter access requires fresh feedback from every joint";
      return false;
    }
  }
  return true;
}

bool ArmHardware::read_watchdog_values(std::vector<uint32_t>& values, std::string& error) {
  values.clear();
  if (!channel_) {
    error = "CAN backend is not initialized";
    return false;
  }
  auto& arm = channel_->bus().get_arm();
  auto arm_motors = arm.get_motors();
  auto arm_devices = arm.get_all_devices();
  arm.set_callback_mode_all(openarmx::oribot_motor::CallbackMode::STATE_AND_PARAM);
  const auto restore = [&arm]() {
    arm.set_callback_mode_all(openarmx::oribot_motor::CallbackMode::STATE);
  };
  for (auto* m : arm_motors) {
    m->clear_param(openarmx::oribot_motor::MotorParam::CAN_TIMEOUT);
  }
  for (std::size_t i = 0; i < arm_motors.size() && i < arm_devices.size(); ++i) {
    channel_->send_blocking_frame(
        arm_devices[i],
        openarmx::oribot_motor::CanPacketEncoder::create_query_param_command(
            *arm_motors[i], openarmx::oribot_motor::MotorParam::CAN_TIMEOUT));
  }
  for (int iter = 0; iter < 10; ++iter) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    channel_->drain_rx_bounded(2000, 64, 2000);
  }
  for (auto* m : arm_motors) {
    if (!m->has_param(openarmx::oribot_motor::MotorParam::CAN_TIMEOUT)) {
      restore();
      error = "one or more arm motors did not return CAN watchdog parameter";
      return false;
    }
    if (!m->has_param_u32(openarmx::oribot_motor::MotorParam::CAN_TIMEOUT)) {
      restore();
      error = "arm motor returned an invalid CAN watchdog value type";
      return false;
    }
    values.push_back(m->get_param_u32(openarmx::oribot_motor::MotorParam::CAN_TIMEOUT));
  }
  restore();
  return true;
}

void ArmHardware::watchdog_callback(
    const std::shared_ptr<openarmx_interfaces::srv::Watchdog::Request> request,
    std::shared_ptr<openarmx_interfaces::srv::Watchdog::Response> response) {
  response->success = false;
  response->read_complete = false;
  response->enabled = false;
  response->timeout_ticks = 0;
  response->timeout_ms = 0.0;
  response->motor_ids.clear();
  response->timeout_ticks_per_motor.clear();

  if (!channel_) {
    response->message = "CAN backend is not initialized";
    return;
  }
  if (request->write && request->enabled && request->timeout_ticks == 0) {
    response->message = "enabled watchdog requires timeout_ticks > 0";
    return;
  }

  std::lock_guard<std::mutex> lock(channel_->bus_mutex());
  auto& arm = channel_->bus().get_arm();
  auto arm_motors = arm.get_motors();
  auto arm_devices = arm.get_all_devices();

  if (request->write) {
    const uint32_t ticks = request->enabled ? request->timeout_ticks : 0u;
    for (std::size_t i = 0; i < arm_motors.size() && i < arm_devices.size(); ++i) {
      channel_->send_blocking_frame(
          arm_devices[i],
          openarmx::oribot_motor::CanPacketEncoder::create_write_param_command(
              *arm_motors[i], openarmx::oribot_motor::MotorParam::CAN_TIMEOUT,
              ticks));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  std::vector<uint32_t> values;
  std::string error;
  if (!read_watchdog_values(values, error)) {
    response->message =
        (request->write ? "write sent, but readback failed: " : "read failed: ") + error;
    return;
  }

  for (auto* m : arm_motors) {
    response->motor_ids.push_back(m->get_send_can_id());
  }
  response->timeout_ticks_per_motor = values;
  response->read_complete = true;
  if (values.empty()) {
    response->message = "no arm motors configured for watchdog readback";
    return;
  }
  const bool all_equal = std::all_of(
      values.begin(), values.end(), [&](uint32_t v) { return v == values.front(); });
  response->enabled = std::all_of(values.begin(), values.end(), [](uint32_t v) { return v > 0; });
  response->timeout_ticks = all_equal ? values.front() : 0u;
  response->timeout_ms =
      all_equal ? (static_cast<double>(values.front()) * 1000.0 / 20000.0) : 0.0;
  response->message = all_equal
                          ? "watchdog readback complete (20000 ticks ~= 1 s)"
                          : "watchdog values differ between arm motors; see per-motor array";
  response->success = true;
}

void ArmHardware::motor_filter_parameter_callback(
    const std::shared_ptr<openarmx_interfaces::srv::MotorFilterParameter::Request> request,
    std::shared_ptr<openarmx_interfaces::srv::MotorFilterParameter::Response> response) {
  using Service = openarmx_interfaces::srv::MotorFilterParameter;
  using openarmx::oribot_motor::MotorParam;

  response->success = false;
  response->value_valid = false;
  response->value = 0.0f;
  response->parameter_name = "";
  response->value_type = "";
  response->writable = false;
  response->minimum = 0.0f;
  response->maximum = 0.0f;

  if (!channel_) {
    response->message = "CAN backend is not initialized";
    return;
  }
  if (request->joint_index < 1 || request->joint_index > ARM_DOF) {
    response->message =
        "parameter access is restricted to arm joints J1..J7; J8 gripper is decoupled";
    return;
  }

  auto normalized = std::make_shared<Service::Request>(*request);
  MotorParam param = MotorParam::NONE;
  if (!request->parameter_name.empty()) {
    const std::vector<std::pair<std::string, MotorParam>> names = {
        {"run_mode", MotorParam::RUN_MODE},
        {"mech_pos", MotorParam::MECH_POS},
        {"cur_filt_gain", MotorParam::CUR_FILT_GAIN},
        {"spd_filt_gain", MotorParam::SPD_FILT_GAIN},
        {"cur_kp", MotorParam::CUR_KP},
        {"cur_ki", MotorParam::CUR_KI},
        {"loc_kp", MotorParam::LOC_KP},
        {"spd_kp", MotorParam::SPD_KP},
        {"spd_ki", MotorParam::SPD_KI},
        {"acc_rad", MotorParam::ACC_RAD},
        {"limit_spd", MotorParam::LIMIT_SPD},
        {"alveolous_open", MotorParam::ALVEOLOUS_OPEN}};
    const auto found = std::find_if(names.begin(), names.end(), [&](const auto& entry) {
      return entry.first == request->parameter_name;
    });
    if (found == names.end()) {
      response->message = "parameter name is not in the reviewed J1..J7 catalog";
      return;
    }
    param = found->second;
    normalized->parameter_index = static_cast<uint16_t>(param);
  } else {
    openarmx::oribot_motor::motor_param_from_id(request->parameter_index, param);
    normalized->parameter_index = static_cast<uint16_t>(param);
  }

  const auto describe = [&](const char* name, const char* type, bool writable,
                            float minimum, float maximum) {
    response->parameter_name = name;
    response->value_type = type;
    response->writable = writable;
    response->minimum = minimum;
    response->maximum = maximum;
  };

  const bool filter_param = (param == MotorParam::CUR_FILT_GAIN || param == MotorParam::SPD_FILT_GAIN);
  const bool run_mode_param = (param == MotorParam::RUN_MODE);
  const bool mech_pos_param = (param == MotorParam::MECH_POS);
  const bool cur_pi_param = (param == MotorParam::CUR_KP || param == MotorParam::CUR_KI);
  const bool pos_spd_param = (param == MotorParam::LOC_KP || param == MotorParam::SPD_KP ||
                              param == MotorParam::SPD_KI || param == MotorParam::LIMIT_SPD);
  const bool acc_param = (param == MotorParam::ACC_RAD);

  auto apply_descriptor = [&]() {
    if (run_mode_param) describe("run_mode", "uint8", false, 0.0f, 5.0f);
    else if (mech_pos_param) describe("mech_pos", "float32", false, -100000.0f, 100000.0f);
    else if (param == MotorParam::CUR_FILT_GAIN) describe("cur_filt_gain", "float32", true, 0.0f, 1.0f);
    else if (param == MotorParam::SPD_FILT_GAIN) describe("spd_filt_gain", "float32", true, 0.0f, 1.0f);
    else if (param == MotorParam::CUR_KP) describe("cur_kp", "float32", true, 0.0f, 0.55f);
    else if (param == MotorParam::CUR_KI) describe("cur_ki", "float32", true, 0.0f, 0.037f);
    else if (param == MotorParam::LOC_KP) describe("loc_kp", "float32", true, 0.0f, 5000.0f);
    else if (param == MotorParam::SPD_KP) describe("spd_kp", "float32", true, 0.0f, 1000.0f);
    else if (param == MotorParam::SPD_KI) describe("spd_ki", "float32", true, 0.0f, 100.0f);
    else if (acc_param) describe("acc_rad", "float32", true, 0.0f, 1000.0f);
    else if (param == MotorParam::LIMIT_SPD) describe("limit_spd", "float32", true, 0.0f, 100.0f);
    else if (param == MotorParam::ALVEOLOUS_OPEN) describe("alveolous_open", "uint8", false, 0.0f, 1.0f);
  };
  apply_descriptor();

  const bool readable_float =
      request->operation == Service::Request::SAVE || filter_param || run_mode_param ||
      cur_pi_param || pos_spd_param || acc_param || mech_pos_param;
  const bool readable_flag = (param == MotorParam::ALVEOLOUS_OPEN);
  if (!readable_float && !readable_flag) {
    response->message = "parameter is outside the reviewed diagnostic whitelist";
    return;
  }
  if (request->operation != Service::Request::READ &&
      request->operation != Service::Request::WRITE &&
      request->operation != Service::Request::SAVE) {
    response->message = "operation must be READ, WRITE, or SAVE";
    return;
  }
  if (request->operation == Service::Request::SAVE) {
    normalized->parameter_index = 0;
  }
  if (request->operation == Service::Request::WRITE &&
      !filter_param && !cur_pi_param && !pos_spd_param && !acc_param) {
    response->message = "parameter is read-only from this interface";
    return;
  }

  const float allowed_max =
      (param == MotorParam::CUR_KP) ? 0.55f :
      (param == MotorParam::CUR_KI) ? 0.037f :
      (param == MotorParam::LOC_KP) ? 5000.0f :
      (param == MotorParam::SPD_KP) ? 1000.0f :
      (param == MotorParam::SPD_KI) ? 100.0f :
      (param == MotorParam::LIMIT_SPD) ? (request->joint_index <= 2 ? 15.0f : (request->joint_index <= 4 ? 20.0f : 33.0f)) :
      (param == MotorParam::ACC_RAD) ? 1000.0f : 1.0f;

  if (request->operation == Service::Request::WRITE &&
      (!std::isfinite(request->value) || request->value < 0.0f || request->value > allowed_max)) {
    response->message = (cur_pi_param || pos_spd_param || acc_param)
                            ? "value is outside the provisional engineering bounds for this parameter"
                            : "filter value must be finite and in [0, 1]";
    return;
  }

  if (request->operation == Service::Request::READ) {
    std::lock_guard<std::mutex> lock(channel_->bus_mutex());
    auto motors = channel_->bus().get_arm().get_motors();
    std::string gate_reason;
    if (!parameter_access_gate_ok(motors, gate_reason)) {
      response->message = "read " + gate_reason;
      return;
    }
  }

  auto transaction = std::make_shared<MotorFilterTransaction>();
  transaction->request = normalized;
  transaction->promise = std::make_shared<std::promise<Service::Response>>();
  transaction->started_ns = steady_now_ns();
  auto future = transaction->promise->get_future();
  {
    std::lock_guard<std::mutex> rlock(motor_filter_request_mutex_);
    if (motor_filter_transaction_) {
      response->message = "another motor parameter transaction is already in progress";
      return;
    }
    motor_filter_transaction_ = transaction;
  }

  if (future.wait_for(std::chrono::milliseconds(1500)) != std::future_status::ready) {
    std::lock_guard<std::mutex> rlock(motor_filter_request_mutex_);
    if (motor_filter_transaction_ == transaction) {
      motor_filter_transaction_.reset();
    }
    response->message = "parameter transaction timed out; verify the control loop and CAN feedback";
    return;
  }
  *response = future.get();
  apply_descriptor();
}

void ArmHardware::motor_parameter_directory_callback(
    const std::shared_ptr<openarmx_interfaces::srv::MotorParameterDirectory::Request> request,
    std::shared_ptr<openarmx_interfaces::srv::MotorParameterDirectory::Response> response) {
  using openarmx::oribot_motor::MotorParam;
  response->success = false;
  response->names.clear();
  response->parameter_indices.clear();
  response->value_types.clear();
  response->units.clear();
  response->minimum.clear();
  response->maximum.clear();
  response->readable.clear();
  response->writable.clear();

  if (!request || request->joint_index < 1 || request->joint_index > ARM_DOF) {
    response->message = "directory is restricted to arm joints J1..J7; J8 gripper is decoupled";
    return;
  }
  response->motor_type =
      request->joint_index <= 2 ? "OB04" : (request->joint_index <= 4 ? "OB03" : "OB00");

  struct Entry {
    const char* name;
    MotorParam param;
    const char* type;
    const char* units;
    float minimum;
    float maximum;
    bool writable;
  };
  const std::vector<Entry> catalog = {
      {"run_mode", MotorParam::RUN_MODE, "uint8", "enum: 0=MIT, 1=位置, 2=速度, 3=电流, 4=混合, 5=CSP", 0.0f, 5.0f, false},
      {"mech_pos", MotorParam::MECH_POS, "float32", "rad; read-only mechanical motor position", -100000.0f, 100000.0f, false},
      {"cur_filt_gain", MotorParam::CUR_FILT_GAIN, "float32", "unitless", 0.0f, 1.0f, true},
      {"spd_filt_gain", MotorParam::SPD_FILT_GAIN, "float32", "unitless", 0.0f, 1.0f, true},
      {"cur_kp", MotorParam::CUR_KP, "float32", "vendor-defined", 0.0f, 0.55f, true},
      {"cur_ki", MotorParam::CUR_KI, "float32", "vendor-defined", 0.0f, 0.037f, true},
      {"loc_kp", MotorParam::LOC_KP, "float32", "vendor-defined; provisional cap 0..5000", 0.0f, 5000.0f, true},
      {"spd_kp", MotorParam::SPD_KP, "float32", "vendor-defined; provisional cap 0..1000", 0.0f, 1000.0f, true},
      {"spd_ki", MotorParam::SPD_KI, "float32", "vendor-defined; provisional cap 0..100", 0.0f, 100.0f, true},
      {"acc_rad", MotorParam::ACC_RAD, "float32", "rad/s^2; engineering cap 0..1000 (manual reference 10)", 0.0f, 1000.0f, true},
      {"limit_spd", MotorParam::LIMIT_SPD, "float32", "rad/s; CSP motor-side limit", 0.0f, 100.0f, true},
      {"alveolous_open", MotorParam::ALVEOLOUS_OPEN, "uint8", "boolean", 0.0f, 1.0f, false}};

  for (const auto& entry : catalog) {
    response->names.emplace_back(entry.name);
    response->parameter_indices.push_back(static_cast<uint16_t>(entry.param));
    response->value_types.emplace_back(entry.type);
    response->units.emplace_back(entry.units);
    response->minimum.push_back(entry.minimum);
    const float max_val =
        (entry.param == MotorParam::LIMIT_SPD)
            ? (request->joint_index <= 2 ? 15.0f : (request->joint_index <= 4 ? 20.0f : 33.0f))
            : entry.maximum;
    response->maximum.push_back(max_val);
    response->readable.push_back(true);
    response->writable.push_back(entry.writable);
  }
  response->success = true;
  response->message =
      "reviewed J1..J7 catalog; internal-loop write caps are provisional and must be verified by CAN readback before motion";
}

bool ArmHardware::query_controllers_sync(
    std::vector<ControllerSnapshot>& out, std::string& error,
    std::chrono::milliseconds timeout) {
  out.clear();
  if (!rearm_client_node_ || !rearm_list_client_) {
    error = "controller_manager list_controllers 客户端未初始化";
    return false;
  }
  if (!rearm_list_client_->wait_for_service(std::chrono::milliseconds(500))) {
    error = "controller_manager list_controllers 服务尚未就绪";
    return false;
  }
  using List = controller_manager_msgs::srv::ListControllers;
  auto future = rearm_list_client_->async_send_request(std::make_shared<List::Request>());
  const auto status = rclcpp::spin_until_future_complete(rearm_client_node_, future, timeout);
  if (status != rclcpp::FutureReturnCode::SUCCESS) {
    error = "查询 controller_manager 控制器列表超时";
    return false;
  }
  const auto resp = future.get();
  if (!resp) {
    error = "查询 controller_manager 控制器列表返回空响应";
    return false;
  }
  out.reserve(resp->controller.size());
  for (const auto& c : resp->controller) {
    ControllerSnapshot snap;
    snap.name = c.name;
    snap.state = c.state;
    snap.type = c.type;
    snap.claimed_interfaces = c.claimed_interfaces;
    snap.required_command_interfaces = c.required_command_interfaces;
    out.push_back(std::move(snap));
  }
  return true;
}

void ArmHardware::rollback_group_arm_controllers_sync(
    const std::array<bool, 2>& arm_configured,
    const std::array<std::vector<std::string>, 2>& arm_joints) {
  if (!rearm_client_node_ || !rearm_switch_client_ || !rearm_list_client_) return;
  std::vector<ControllerSnapshot> current;
  std::string err;
  if (!query_controllers_sync(current, err, std::chrono::milliseconds(800))) {
    return;
  }
  std::vector<std::string> to_deactivate;
  for (const auto& ctrl : current) {
    if (ctrl.state != "active") continue;
    bool owns_arm = false;
    for (std::size_t a = 0; a < 2; ++a) {
      if (!arm_configured[a]) continue;
      if (controller_claims_any_joint(ctrl, arm_joints[a])) {
        owns_arm = true;
        break;
      }
    }
    if (owns_arm) {
      to_deactivate.push_back(ctrl.name);
    }
  }
  if (to_deactivate.empty()) return;
  if (!rearm_switch_client_->service_is_ready()) return;
  using Switch = controller_manager_msgs::srv::SwitchController;
  auto req = std::make_shared<Switch::Request>();
  req->deactivate_controllers = to_deactivate;
  req->strictness = Switch::Request::BEST_EFFORT;
  req->timeout.sec = 1;
  auto future = rearm_switch_client_->async_send_request(req);
  (void)rclcpp::spin_until_future_complete(
      rearm_client_node_, future, std::chrono::milliseconds(1000));
}

bool ArmHardware::rearm_motion_controllers(uint64_t request_id, std::string& message) {
  auto group = motor_fault_hold_.group();
  if (!group) {
    message = "暂停组未初始化";
    return false;
  }
  if (!rearm_client_node_ || !rearm_list_client_ || !rearm_switch_client_) {
    message = "controller_manager 同步恢复客户端未初始化，拒绝未核验的异步恢复";
    return false;
  }

  const uint64_t target_fault_epoch = motor_fault_hold_.fault_epoch();
  auto fmt_age = [](uint64_t ns) -> double {
    return (ns == UINT64_MAX) ? -1.0 : (static_cast<double>(ns) * 1e-6);
  };
  auto join_vec = [](const std::vector<std::string>& v) -> std::string {
    if (v.empty()) return "none";
    std::string s;
    for (const auto& x : v) {
      if (!s.empty()) s += ",";
      s += x;
    }
    return s;
  };

  // 1. Our own cleanup callback needs this single-threaded executor to finish.
  if (pause_cleanup_busy_) {
    message = "本臂控制器仍在清理，运动保持暂停，请稍后重试";
    return false;
  }
  // A peer arm can finish cleanup on its own executor.
  const auto cleanup_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
  while (group->pending_cleanup_ops.load(std::memory_order_acquire) > 0) {
    if (std::chrono::steady_clock::now() >= cleanup_deadline) {
      message = "等待故障期控制器清理完成超时，全局锁存保持";
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  // 2. Verify services & full per-arm preflight conditions at current fault_epoch.
  if (!rearm_switch_client_->wait_for_service(std::chrono::milliseconds(500)) ||
      !rearm_list_client_->wait_for_service(std::chrono::milliseconds(500))) {
    message = "controller_manager 重新布防服务尚未就绪";
    return false;
  }
  if (motor_fault_hold_.fault_epoch() != target_fault_epoch) {
    message = "恢复检查期间发生新的故障事件，全局锁存保持";
    return false;
  }
  std::string preflight_err;
  if (!motor_fault_hold_.group_ready_for_rearm(
          steady_now_ns(), 500000000ULL, /*require_active=*/true, &preflight_err)) {
    message = "恢复条件不满足（" + preflight_err + "），全局锁存保持";
    return false;
  }

  // 3. Query real controller_manager state & snapshot per-arm restore metadata.
  std::vector<ControllerSnapshot> before_ctrls;
  std::string list_err;
  if (!query_controllers_sync(before_ctrls, list_err, std::chrono::milliseconds(1500))) {
    message = list_err + "，全局锁存保持";
    return false;
  }

  std::array<bool, 2> arm_configured{
      group->arm_configured[0].load(std::memory_order_acquire),
      group->arm_configured[1].load(std::memory_order_acquire)};
  std::array<std::vector<std::string>, 2> arm_joints{};
  std::array<bool, 2> snap_captured{false, false};
  std::array<std::string, 2> snap_targets{};
  std::array<bool, 2> snap_ambiguous{false, false};
  {
    std::lock_guard<std::mutex> lock(group->controller_mutex);
    arm_joints = group->arm_joint_names;
    if (group->snapshot_fault_epoch == target_fault_epoch) {
      snap_captured = group->snapshot_captured;
      snap_targets = group->restore_target_controller;
      snap_ambiguous = group->restore_target_ambiguous;
    }
  }

  // 4. Plan conflict-free single-controller-per-arm STRICT switch.
  const RearmPlan plan = plan_group_rearm(
      arm_configured, arm_joints, snap_captured, snap_targets, snap_ambiguous, before_ctrls);
  if (!plan.ok) {
    RCLCPP_ERROR(
        param_node_->get_logger(),
        "REARM_AUDIT group=%s req=%llu src=%s fault_epoch=%llu result=PLAN_REJECTED "
        "active_before=[%s] reason=\"%s\" paused=1",
        group->group_id.c_str(), static_cast<unsigned long long>(request_id),
        arm_prefix_.c_str(), static_cast<unsigned long long>(target_fault_epoch),
        join_vec(plan.active_arm_controllers_before).c_str(), plan.error.c_str());
    message = plan.error;
    return false;
  }

  // Re-check fault epoch & readiness immediately before invoking SwitchController.
  if (motor_fault_hold_.fault_epoch() != target_fault_epoch ||
      !motor_fault_hold_.group_ready_for_rearm(
          steady_now_ns(), 500000000ULL, /*require_active=*/true, &preflight_err)) {
    message = "切换前状态已变化（" + preflight_err + "），取消重新布防并保持全局锁存";
    return false;
  }

  // 5. Execute STRICT diff-only switch (only if state differs from target).
  bool switch_ok = true;
  if (!plan.activate_controllers.empty() || !plan.deactivate_controllers.empty()) {
    using Switch = controller_manager_msgs::srv::SwitchController;
    auto req = std::make_shared<Switch::Request>();
    req->activate_controllers = plan.activate_controllers;
    req->deactivate_controllers = plan.deactivate_controllers;
    req->strictness = Switch::Request::STRICT;
    req->activate_asap = true;
    req->timeout.sec = 2;

    auto future = rearm_switch_client_->async_send_request(req);
    const auto status = rclcpp::spin_until_future_complete(
        rearm_client_node_, future, std::chrono::seconds(2));
    if (status != rclcpp::FutureReturnCode::SUCCESS) {
      rollback_group_arm_controllers_sync(arm_configured, arm_joints);
      RCLCPP_ERROR(
          param_node_->get_logger(),
          "REARM_AUDIT group=%s req=%llu src=%s fault_epoch=%llu result=SWITCH_TIMEOUT "
          "act=[%s] deact=[%s] paused=1",
          group->group_id.c_str(), static_cast<unsigned long long>(request_id),
          arm_prefix_.c_str(), static_cast<unsigned long long>(target_fault_epoch),
          join_vec(plan.activate_controllers).c_str(),
          join_vec(plan.deactivate_controllers).c_str());
      message = "等待 controller_manager STRICT 切换超时，已清理并保持全局锁存";
      return false;
    }
    const auto resp = future.get();
    switch_ok = resp && resp->ok;
    if (!switch_ok) {
      rollback_group_arm_controllers_sync(arm_configured, arm_joints);
      RCLCPP_ERROR(
          param_node_->get_logger(),
          "REARM_AUDIT group=%s req=%llu src=%s fault_epoch=%llu result=SWITCH_REJECTED "
          "act=[%s] deact=[%s] paused=1",
          group->group_id.c_str(), static_cast<unsigned long long>(request_id),
          arm_prefix_.c_str(), static_cast<unsigned long long>(target_fault_epoch),
          join_vec(plan.activate_controllers).c_str(),
          join_vec(plan.deactivate_controllers).c_str());
      message = "controller_manager 拒绝 STRICT 激活目标运动控制器，已清理并保持全局锁存";
      return false;
    }
  }

  // 6. Post-switch verification: re-query list_controllers and confirm unique interface ownership.
  std::vector<ControllerSnapshot> after_ctrls;
  if (!query_controllers_sync(after_ctrls, list_err, std::chrono::milliseconds(1500))) {
    rollback_group_arm_controllers_sync(arm_configured, arm_joints);
    message = "切换后复核控制器状态失败（" + list_err + "），已回滚并保持全局锁存";
    return false;
  }
  const RearmVerification ver = verify_group_rearm_post_state(
      arm_configured, arm_joints, plan.target_controller, after_ctrls);
  if (!ver.ok) {
    rollback_group_arm_controllers_sync(arm_configured, arm_joints);
    RCLCPP_ERROR(
        param_node_->get_logger(),
        "REARM_AUDIT group=%s req=%llu src=%s fault_epoch=%llu result=VERIFY_FAILED "
        "reason=\"%s\" paused=1",
        group->group_id.c_str(), static_cast<unsigned long long>(request_id),
        arm_prefix_.c_str(), static_cast<unsigned long long>(target_fault_epoch),
        ver.error.c_str());
    message = "切换后接口归属复核失败：" + ver.error + "；已回滚并保持全局锁存";
    return false;
  }

  // 7. Re-check health & fault_epoch, then commit release on RT cycle boundary.
  if (motor_fault_hold_.fault_epoch() != target_fault_epoch ||
      !motor_fault_hold_.group_ready_for_rearm(
          steady_now_ns(), 500000000ULL, /*require_active=*/true, &preflight_err)) {
    rollback_group_arm_controllers_sync(arm_configured, arm_joints);
    message = "控制器激活期间电机或 CAN 状态不再满足就绪条件（" + preflight_err + "），已回滚并保持全局锁存";
    return false;
  }

  if (!motor_fault_hold_.request_rt_release(target_fault_epoch)) {
    rollback_group_arm_controllers_sync(arm_configured, arm_joints);
    message = "申请实时边界解锁失败（期间可能出现新故障），已回滚并保持全局锁存";
    return false;
  }

  const auto release_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
  while (motor_fault_hold_.paused()) {
    if (motor_fault_hold_.fault_epoch() != target_fault_epoch ||
        group->requested_release_fault_epoch.load(std::memory_order_acquire) == 0) {
      break;
    }
    if (std::chrono::steady_clock::now() >= release_deadline) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }

  if (motor_fault_hold_.paused() || motor_fault_hold_.fault_epoch() != target_fault_epoch) {
    motor_fault_hold_.cancel_rt_release();
    rollback_group_arm_controllers_sync(arm_configured, arm_joints);
    RCLCPP_ERROR(
        param_node_->get_logger(),
        "REARM_AUDIT group=%s req=%llu src=%s fault_epoch=%llu->%llu result=RT_RELEASE_FAILED paused=%d",
        group->group_id.c_str(), static_cast<unsigned long long>(request_id),
        arm_prefix_.c_str(), static_cast<unsigned long long>(target_fault_epoch),
        static_cast<unsigned long long>(motor_fault_hold_.fault_epoch()),
        motor_fault_hold_.paused() ? 1 : 0);
    message = "实时控制周期边界确认超时或期间发生新故障，已回滚并保持全局锁存";
    return false;
  }

  // 8. Clear completed pause snapshot metadata and emit full structured audit log.
  {
    std::lock_guard<std::mutex> lock(group->controller_mutex);
    if (group->snapshot_fault_epoch == target_fault_epoch) {
      group->snapshot_captured = {false, false};
      group->restore_target_controller = {};
      group->restore_target_ambiguous = {false, false};
      group->cleanup_history = {};
      group->paused_controllers.clear();
    }
  }

  RCLCPP_WARN(
      param_node_->get_logger(),
      "REARM_AUDIT group=%s req=%llu src=%s fault_epoch=%llu pause_epoch=%llu result=SUCCEEDED "
      "left_age_ms=%.1f(valid=%.1f,rej=%d) right_age_ms=%.1f(valid=%.1f,rej=%d) "
      "active_before=[%s] act=[%s] deact=[%s] verified=[%s] paused=0",
      group->group_id.c_str(), static_cast<unsigned long long>(request_id),
      arm_prefix_.c_str(), static_cast<unsigned long long>(target_fault_epoch),
      static_cast<unsigned long long>(motor_fault_hold_.pause_epoch()),
      fmt_age(group->arm_max_feedback_age_ns[0].load(std::memory_order_acquire)),
      fmt_age(group->arm_max_valid_age_ns[0].load(std::memory_order_acquire)),
      group->arm_last_reject_reason[0].load(std::memory_order_acquire),
      fmt_age(group->arm_max_feedback_age_ns[1].load(std::memory_order_acquire)),
      fmt_age(group->arm_max_valid_age_ns[1].load(std::memory_order_acquire)),
      group->arm_last_reject_reason[1].load(std::memory_order_acquire),
      join_vec(plan.active_arm_controllers_before).c_str(),
      join_vec(plan.activate_controllers).c_str(),
      join_vec(plan.deactivate_controllers).c_str(),
      ver.summary.c_str());

  const bool any_fallback = plan.used_standby_fallback[0] || plan.used_standby_fallback[1];
  message = "重新布防成功（" + ver.summary + "）" +
            (any_fallback ? "；已安全切至待命保持模式，旧轨迹已丢弃，请提交新的运动目标"
                          : "；已核实接口归属唯一并清除全局锁存，请提交新的运动目标");
  return true;
}

void ArmHardware::recover_motor_callback(
    const std::shared_ptr<openarmx_interfaces::srv::RecoverMotor::Request> request,
    std::shared_ptr<openarmx_interfaces::srv::RecoverMotor::Response> response) {
  using Service = openarmx_interfaces::srv::RecoverMotor;
  response->success = false;
  response->verified = false;
  response->pattern = 0;
  response->fault = 0;

  if (!request || (request->operation != Service::Request::CLEAR_AND_ENABLE &&
                   request->operation != Service::Request::REARM_CONTROL)) {
    response->message = "只支持 CLEAR_AND_ENABLE 或 REARM_CONTROL 操作";
    return;
  }

  if (request->operation == Service::Request::REARM_CONTROL) {
    if (!request->operator_confirmed) {
      response->message = "需要操作者确认已排除物理原因并准备重新布防";
      return;
    }
    if (!channel_ || !health_expected_active_.load(std::memory_order_acquire)) {
      response->message = "硬件未处于 active 状态，拒绝重新布防";
      return;
    }
    auto group = motor_fault_hold_.group();
    if (!group) {
      response->message = "暂停组未初始化，拒绝重新布防";
      return;
    }
    if (!motor_fault_hold_.paused()) {
      response->success = true;
      response->verified = false;
      response->message = "当前没有全局运动锁存，无需解锁（未执行控制器核验）";
      return;
    }

    // Group-level single-flight lock: at most one rearm transaction active per group.
    bool expected_in_progress = false;
    if (!group->rearm_in_progress.compare_exchange_strong(
            expected_in_progress, true, std::memory_order_acq_rel)) {
      response->message = "同暂停组已有恢复请求正在执行，请等待本次结果";
      return;
    }
    const uint64_t req_id =
        group->rearm_request_seq.fetch_add(1, std::memory_order_acq_rel) + 1;
    struct RearmGuard {
      ArmHardware* self;
      std::shared_ptr<FaultPauseGroup> grp;
      ~RearmGuard() {
        grp->rearm_in_progress.store(false, std::memory_order_release);
        self->publish_safety_alert();
      }
    } rearm_guard{this, group};

    publish_safety_alert();  // Advertise rearm=IN_PROGRESS immediately to mux & UI.

    std::string msg;
    if (!rearm_motion_controllers(req_id, msg)) {
      response->message = msg;
      return;
    }
    response->success = response->verified = true;
    response->message = msg;
    return;
  }

  const std::size_t joint = request->joint_index;
  if (!request->operator_confirmed) {
    response->message = "需要操作者确认已排除物理原因并完成必要支撑";
    return;
  }
  if (joint < 1 || joint > ARM_DOF) {
    response->message = "ArmHardware 仅负责手臂关节 1..7（J8 夹爪由独立 GripperHardware 管理）";
    return;
  }
  if (!channel_) {
    response->message = "CAN backend is not initialized";
    return;
  }
  if (!health_expected_active_.load(std::memory_order_acquire)) {
    response->message = "硬件未处于 active 状态，拒绝在线恢复";
    return;
  }
  if (safety_fault_active_.load(std::memory_order_acquire)) {
    response->message = "硬件存在不可恢复的安全锁存，请重启控制栈";
    return;
  }
  if (motor_fault_hold_.transport_failed()) {
    response->message = "CAN 发送失败锁存仍存在，拒绝恢复";
    return;
  }

  auto transaction = std::make_shared<RecoverMotorTransaction>();
  transaction->request = std::make_shared<Service::Request>(*request);
  transaction->promise = std::make_shared<std::promise<Service::Response>>();
  transaction->started_ns = steady_now_ns();
  auto future = transaction->promise->get_future();
  {
    std::lock_guard<std::mutex> lock(recover_motor_request_mutex_);
    if (recover_motor_transaction_) {
      response->message = "另一个单轴恢复事务正在进行";
      return;
    }
    recover_motor_transaction_ = transaction;
  }

  if (future.wait_for(std::chrono::seconds(2)) == std::future_status::ready) {
    *response = future.get();
    return;
  }
  {
    std::lock_guard<std::mutex> lock(recover_motor_request_mutex_);
    if (recover_motor_transaction_ == transaction) recover_motor_transaction_.reset();
  }
  response->message = "恢复事务超时；硬件仍保持运动锁存，请检查电机状态";
}

void ArmHardware::process_recover_motor_transaction(bool before_receive) {
  using Service = openarmx_interfaces::srv::RecoverMotor;
  using namespace openarmx::oribot_motor;
  constexpr uint64_t kClearSettleNs = 15000000ULL;
  constexpr uint64_t kPollIntervalNs = 25000000ULL;

  std::shared_ptr<RecoverMotorTransaction> transaction;
  {
    std::lock_guard<std::mutex> lock(recover_motor_request_mutex_);
    transaction = recover_motor_transaction_;
  }
  if (!transaction || !channel_) return;

  auto finish = [this, &transaction](Service::Response result) {
    std::shared_ptr<std::promise<Service::Response>> promise;
    {
      std::lock_guard<std::mutex> lock(recover_motor_request_mutex_);
      if (recover_motor_transaction_ != transaction) return;
      promise = transaction->promise;
      recover_motor_transaction_.reset();
    }
    if (promise) {
      try { promise->set_value(std::move(result)); } catch (const std::future_error&) {}
    }
  };

  Service::Response result;
  const auto joint = static_cast<std::size_t>(transaction->request->joint_index);
  if (joint < 1 || joint > ARM_DOF) {
    result.message = "joint_index 超出手臂 1..7 范围";
    finish(std::move(result));
    return;
  }
  const std::size_t hold_index = joint - 1;
  auto& arm = channel_->bus().get_arm();
  auto* motor = arm.get_motor(static_cast<int>(hold_index));
  if (motor == nullptr) {
    result.message = "目标电机未配置";
    finish(std::move(result));
    return;
  }
  auto* device = arm.get_device(motor->get_send_can_id());
  if (device == nullptr) {
    result.message = "目标电机 CAN 设备不存在";
    finish(std::move(result));
    return;
  }

  const auto now = steady_now_ns();
  if (now < transaction->started_ns || now - transaction->started_ns > 1700000000ULL) {
    result.message = "单轴恢复事务等待反馈超时，运动锁存保持";
    result.pattern = static_cast<uint8_t>(std::max(0, motor->get_pattern()));
    result.fault = motor->get_error_code();
    finish(std::move(result));
    return;
  }

  auto& sock = channel_->socket();
  const auto send = [&](const CANPacket& packet) {
    return sock.try_write_can_frame(device->create_can_frame(packet.send_can_id, packet.data));
  };
  const auto send_mit_hold = [&]() {
    MotionControlParam cmd{};
    cmd.position = motor->get_position();
    std::lock_guard<std::mutex> glock(kp_kd_mutex_);
    cmd.kp = std::isfinite(kp_values_[hold_index]) ? kp_values_[hold_index] : 0.0;
    cmd.kd = std::isfinite(kd_values_[hold_index]) ? kd_values_[hold_index] : 0.0;
    return send(CanPacketEncoder::create_motion_control_command(*motor, cmd));
  };

  if (transaction->phase == 0 && before_receive) {
    if (safety_fault_active_.load() || motor_fault_hold_.transport_failed()) {
      result.message = "存在安全或 CAN 发送锁存，拒绝恢复";
      finish(std::move(result));
      return;
    }
    const auto rx = motor->get_last_rx_steady_ns();
    const bool fresh = (rx > 0 && now >= rx && now - rx <= 250000000ULL);
    if (!fresh) {
      transaction->force_recovery_after_refresh = true;
      transaction->previous_sequence = motor->get_state_sequence();
      if (!send(CanPacketEncoder::create_state_request_command(*motor))) {
        result.message = "反馈超时，状态查询发送失败";
        finish(std::move(result));
        return;
      }
      transaction->last_poll_ns = now;
      transaction->phase = 5;
      return;
    }
    if (!std::isfinite(motor->get_position()) || !std::isfinite(motor->get_velocity())) {
      result.message = "目标轴反馈必须先恢复为新鲜且有效，当前拒绝清错/使能";
      finish(std::move(result));
      return;
    }
    if (motor->get_pattern() == 2 && !motor->has_error()) {
      if (!motor_fault_hold_.inhibited(hold_index)) {
        result.pattern = 2;
        result.message = "目标电机已经处于无故障运行状态，未重复使能";
        finish(std::move(result));
        return;
      }
      transaction->enable_sent_ns = now;
      transaction->last_poll_ns = now;
      transaction->previous_sequence = motor->get_state_sequence();
      transaction->stable_samples = 0;
      transaction->phase = 4;
      return;
    }
    channel_->drain_rx_bounded(0, 64, 250);
    transaction->clear_sent_ns = steady_now_ns();
    transaction->previous_sequence = motor->get_state_sequence();
    transaction->last_poll_ns = 0;
    motor->clear_error_code();
    if (!send(CanPacketEncoder::create_clear_fault_command(*motor))) {
      result.message = "清错命令发送失败";
      finish(std::move(result));
      return;
    }
    transaction->phase = 1;
    return;
  }

  if (transaction->phase == 5 && !before_receive) {
    const auto rx = motor->get_last_rx_steady_ns();
    if (motor->get_state_sequence() <= transaction->previous_sequence || !rx || now < rx ||
        now - rx > 250000000ULL) {
      if (now >= transaction->last_poll_ns && now - transaction->last_poll_ns >= kPollIntervalNs) {
        if (!send(CanPacketEncoder::create_state_request_command(*motor))) {
          result.message = "反馈超时，重复状态查询发送失败";
          finish(std::move(result));
          return;
        }
        transaction->last_poll_ns = now;
      }
      return;
    }
    transaction->phase = 0;
    return;
  }

  if (transaction->phase == 1 && !before_receive) {
    if (now < transaction->clear_sent_ns || now - transaction->clear_sent_ns < kClearSettleNs) {
      motor->clear_error_code();
      transaction->previous_sequence = motor->get_state_sequence();
      return;
    }
    if (transaction->last_poll_ns == 0) {
      channel_->drain_rx_bounded(0, 64, 250);
      motor->clear_error_code();
      transaction->previous_sequence = motor->get_state_sequence();
      if (!send(CanPacketEncoder::create_state_request_command(*motor))) {
        result.message = "清错后状态查询发送失败";
        finish(std::move(result));
        return;
      }
      transaction->last_poll_ns = steady_now_ns();
      return;
    }
    const auto rx = motor->get_last_rx_steady_ns();
    const bool post_clear_reply =
        (motor->get_state_sequence() > transaction->previous_sequence &&
         rx > 0 && now >= rx && now - rx <= 250000000ULL);
    if (!post_clear_reply) {
      if (now >= transaction->last_poll_ns && now - transaction->last_poll_ns >= kPollIntervalNs) {
        if (!send(CanPacketEncoder::create_state_request_command(*motor))) {
          result.message = "清错后状态查询发送失败";
          finish(std::move(result));
          return;
        }
        transaction->last_poll_ns = now;
      }
      return;
    }
    if (motor->has_error()) {
      result.message = "清错后反馈仍报告故障，未尝试重新使能";
      result.pattern = static_cast<uint8_t>(std::max(0, motor->get_pattern()));
      result.fault = motor->get_error_code();
      finish(std::move(result));
      return;
    }
    transaction->previous_sequence = motor->get_state_sequence();
    transaction->phase = 2;
    return;
  }

  if (transaction->phase == 2 && before_receive) {
    if (control_mode_ == ControlMode::MIT) {
      if (!send(mit_set_mode_packet(*motor))) {
        result.message = "MIT 运行模式写入失败";
        finish(std::move(result));
        return;
      }
    } else if (control_mode_ == ControlMode::CSP) {
      const auto& limits = MOTOR_LIMIT_PARAMS[static_cast<std::size_t>(motor->get_motor_type())];
      const double applied = std::min(
          csp_speed_limit_.load(std::memory_order_relaxed), static_cast<double>(limits.vMax));
      if (!send(csp_set_mode_packet(*motor)) ||
          !send(csp_set_speed_limit_packet(*motor, static_cast<float>(applied))) ||
          !send(csp_set_target_position_packet(*motor, static_cast<float>(motor->get_position())))) {
        result.message = "CSP 模式配置或当前位姿保持参考发送失败";
        finish(std::move(result));
        return;
      }
    } else {
      const float acc = static_cast<float>(speed_acceleration_.load(std::memory_order_relaxed));
      if (!send(speed_set_mode_packet(*motor)) ||
          !send(speed_set_acceleration_packet(*motor, acc)) ||
          !send(speed_set_target_velocity_packet(*motor, 0.0f))) {
        result.message = "Speed 模式配置或零速保持参考发送失败";
        finish(std::move(result));
        return;
      }
    }
    transaction->phase = 3;
    return;
  }

  if (transaction->phase == 3 && before_receive) {
    if (!send(CanPacketEncoder::create_enable_command(*motor))) {
      result.message = "单轴使能命令发送失败";
      finish(std::move(result));
      return;
    }
    if (control_mode_ == ControlMode::MIT && !send_mit_hold()) {
      result.message = "使能后 MIT 当前位姿保持参考发送失败";
      finish(std::move(result));
      return;
    }
    transaction->enable_sent_ns = now;
    transaction->last_poll_ns = now;
    transaction->previous_sequence = motor->get_state_sequence();
    transaction->stable_samples = 0;
    transaction->phase = 4;
    return;
  }

  if (transaction->phase == 4 && before_receive) {
    if (control_mode_ == ControlMode::MIT && !send_mit_hold()) {
      result.message = "恢复校验阶段 MIT 保持参考发送失败";
      finish(std::move(result));
    }
    return;
  }

  if (transaction->phase == 4 && !before_receive) {
    if (motor->get_state_sequence() <= transaction->previous_sequence) {
      if (now >= transaction->last_poll_ns && now - transaction->last_poll_ns >= kPollIntervalNs) {
        if (!send(CanPacketEncoder::create_state_request_command(*motor))) {
          result.message = "使能后状态查询发送失败";
          finish(std::move(result));
          return;
        }
        transaction->last_poll_ns = now;
      }
      return;
    }
    transaction->previous_sequence = motor->get_state_sequence();
    if (motor->get_pattern() == 2 && !motor->has_error()) ++transaction->stable_samples;
    else transaction->stable_samples = 0;
    if (transaction->stable_samples < 3) return;

    const auto dirs = motor_direction_multipliers();
    const double current_joint_pos = motor->get_position() * dirs[hold_index];
    pos_states_[hold_index] = current_joint_pos;
    vel_states_[hold_index] = 0.0;
    last_valid_pos_states_[hold_index] = current_joint_pos;
    last_valid_vel_states_[hold_index] = 0.0;
    pos_commands_[hold_index] = current_joint_pos;
    vel_commands_[hold_index] = 0.0;
    motor_fault_hold_.mark_motor_recovered(hold_index, current_joint_pos);
    result.success = result.verified = true;
    result.pattern = 2;
    result.fault = 0;
    result.message = "目标电机已清错并收到连续运行反馈，已同步当前保持位姿；全局运动锁存仍需人工重新布防";
    finish(std::move(result));
  }
}

void ArmHardware::process_motor_filter_transaction(bool before_receive) {
  using Service = openarmx_interfaces::srv::MotorFilterParameter;
  using openarmx::oribot_motor::CallbackMode;
  using openarmx::oribot_motor::ParamValueType;

  std::shared_ptr<MotorFilterTransaction> transaction;
  {
    std::lock_guard<std::mutex> lock(motor_filter_request_mutex_);
    transaction = motor_filter_transaction_;
  }
  if (!transaction || !channel_) return;

  auto& arm = channel_->bus().get_arm();
  auto finish = [this, &transaction, &arm](Service::Response result) {
    arm.set_callback_mode_all(CallbackMode::STATE);
    std::shared_ptr<std::promise<Service::Response>> promise;
    {
      std::lock_guard<std::mutex> lock(motor_filter_request_mutex_);
      if (motor_filter_transaction_ != transaction) return;
      promise = transaction->promise;
      motor_filter_transaction_.reset();
    }
    if (promise) {
      try { promise->set_value(std::move(result)); } catch (const std::future_error&) {}
    }
  };

  Service::Response result;
  result.success = false;
  result.value_valid = false;
  const auto now_ns = steady_now_ns();
  if (now_ns < transaction->started_ns || now_ns - transaction->started_ns > 1200000000ULL) {
    result.message = "CAN parameter reply timed out";
    finish(std::move(result));
    return;
  }

  auto arm_motors = arm.get_motors();
  const auto joint = static_cast<std::size_t>(transaction->request->joint_index - 1);
  if (joint >= arm_motors.size() || arm_motors[joint] == nullptr) {
    result.message = "selected arm motor is not configured";
    finish(std::move(result));
    return;
  }
  auto* motor = arm_motors[joint];
  auto* device = arm.get_device(motor->get_send_can_id());
  const auto send_param = [&](const openarmx::oribot_motor::CANPacket& packet) {
    return send_cycle_packet(joint, device, packet, MotorFaultHold::TxPhase::Parameter);
  };
  openarmx::oribot_motor::MotorParam param = openarmx::oribot_motor::MotorParam::NONE;
  openarmx::oribot_motor::motor_param_from_id(transaction->request->parameter_index, param);

  if (before_receive && transaction->phase == 0) {
    if (transaction->request->operation == Service::Request::SAVE) {
      const bool sent = send_param(
          openarmx::oribot_motor::CanPacketEncoder::create_save_parameters_command(*motor));
      result.success = sent;
      result.message = sent
                           ? "Flash save frame sent; persistence must be verified by power-cycle readback"
                           : ("Flash save frame could not be sent; " + motor_fault_hold_.description());
      finish(std::move(result));
      return;
    }
    if (transaction->request->operation == Service::Request::READ) {
      std::string gate_reason;
      if (!parameter_access_gate_ok(arm_motors, gate_reason)) {
        result.message = "read canceled: " + gate_reason;
        finish(std::move(result));
        return;
      }
    }
    arm.set_callback_mode_all(CallbackMode::STATE_AND_PARAM);
    motor->clear_param(param);
    bool sent = false;
    if (transaction->request->operation == Service::Request::WRITE) {
      sent = send_param(openarmx::oribot_motor::CanPacketEncoder::create_write_param_command(
          *motor, param, transaction->request->value, ParamValueType::FLOAT));
      transaction->phase = 2;
    } else {
      sent = send_param(
          openarmx::oribot_motor::CanPacketEncoder::create_query_param_command(*motor, param));
      transaction->phase = 1;
    }
    if (!sent) {
      result.message = "failed to send CAN parameter request; " + motor_fault_hold_.description();
      finish(std::move(result));
    }
    return;
  }

  if (before_receive && transaction->phase == 2) {
    motor->clear_param(param);
    if (!send_param(
            openarmx::oribot_motor::CanPacketEncoder::create_query_param_command(*motor, param))) {
      result.message =
          "write sent but readback query could not be sent; " + motor_fault_hold_.description();
      finish(std::move(result));
      return;
    }
    transaction->phase = 3;
    return;
  }

  if (before_receive) return;

  if ((transaction->phase == 1 || transaction->phase == 3) && motor->has_param(param)) {
    const float value = motor->get_param(param);
    if (!std::isfinite(value)) {
      result.message = "motor returned a non-finite parameter value";
      finish(std::move(result));
      return;
    }
    result.value = value;
    result.value_valid = true;
    if (transaction->phase == 3 && std::abs(value - transaction->request->value) > 1.0e-4f) {
      result.message = "write completed but CAN readback differs from requested value";
      finish(std::move(result));
      return;
    }
    result.success = true;
    result.message = (transaction->phase == 3)
                         ? "parameter write confirmed by CAN readback; motor nonvolatile save was not requested"
                         : "parameter read from CAN reply";
    finish(std::move(result));
  }
}

}  // namespace openarmx_hardware

PLUGINLIB_EXPORT_CLASS(openarmx_hardware::ArmHardware, hardware_interface::SystemInterface)
