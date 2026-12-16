// Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
//
// Copyright (c) 2026 Tianjin Oribot Intelligent Robot Co., Ltd.
// https://www.openarmx.com

#include "openarmx_hardware/gripper_hardware.hpp"
#include "openarmx_hardware/startup_handshake.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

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

uint64_t GripperHardware::steady_now_ns() noexcept {
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count());
}

double GripperHardware::joint_to_motor_radians(double joint_m) noexcept {
  return (joint_m / GRIPPER_MAX_OPEN_M) * GRIPPER_MOTOR_MAX_RAD;
}

double GripperHardware::motor_radians_to_joint(double motor_rad) noexcept {
  return GRIPPER_MAX_OPEN_M * (motor_rad / GRIPPER_MOTOR_MAX_RAD);
}

GripperHardware::GripperHardware() = default;

GripperHardware::~GripperHardware() {
  if (param_spin_thread_active_.exchange(false)) {
    if (param_executor_) {
      param_executor_->cancel();
    }
    if (param_spin_thread_.joinable()) {
      param_spin_thread_.join();
    }
  }
  if (channel_ && slot_registered_) {
    channel_->unregister_end_effector(slot_handle_.slot_id);
    slot_registered_ = false;
  }
  channel_.reset();
}

bool GripperHardware::parse_config(const hardware_interface::HardwareInfo& info) {
  auto get_param = [&](const std::string& key, const std::string& fallback) {
    const auto it = info.hardware_parameters.find(key);
    return it != info.hardware_parameters.end() ? it->second : fallback;
  };

  arm_prefix_ = get_param("arm_prefix", "");
  node_namespace_ = get_param("node_namespace", "");
  can_interface_ = get_param("can_interface", "can1");
  can_fd_ = (to_lower_copy(get_param("can_fd", "false")) == "true");

  const std::string transport_str = to_lower_copy(get_param("transport", "shared_can"));
  if (transport_str == "shared_can") {
    transport_ = EndEffectorTransport::SharedCan;
  } else if (transport_str == "standalone_can") {
    transport_ = EndEffectorTransport::StandaloneCan;
  } else {
    RCLCPP_ERROR(rclcpp::get_logger("GripperHardware"),
                 "Unsupported transport '%s' (expected shared_can or standalone_can)",
                 transport_str.c_str());
    return false;
  }

  const std::string mode_str = to_lower_copy(get_param("control_mode", "mit"));
  if (mode_str == "mit") {
    control_mode_ = GripperControlMode::MIT;
  } else if (mode_str == "csp") {
    control_mode_ = GripperControlMode::CSP;
  } else {
    RCLCPP_ERROR(rclcpp::get_logger("GripperHardware"),
                 "Unsupported GripperHardware control_mode '%s' (expected mit or csp)",
                 mode_str.c_str());
    return false;
  }

  const auto& ob00_limits = openarmx::oribot_motor::MOTOR_LIMIT_PARAMS[
      static_cast<std::size_t>(openarmx::oribot_motor::MotorType::OB00)];
  const double max_csp_speed = static_cast<double>(ob00_limits.vMax);
  double parsed_csp_speed = 1.0;
  try {
    const double candidate = std::stod(get_param("csp_speed_limit", "1.0"));
    if (std::isfinite(candidate) && candidate > 0.0) {
      parsed_csp_speed = candidate;
    } else {
      RCLCPP_WARN(rclcpp::get_logger("GripperHardware"),
                  "Invalid csp_speed_limit '%s'; falling back to 1.0 rad/s",
                  get_param("csp_speed_limit", "1.0").c_str());
    }
  } catch (const std::exception&) {
    RCLCPP_WARN(rclcpp::get_logger("GripperHardware"),
                "Unparseable csp_speed_limit; falling back to 1.0 rad/s");
  }
  csp_speed_limit_.store(std::clamp(parsed_csp_speed, 0.01, max_csp_speed),
                         std::memory_order_relaxed);

  try {
    const unsigned long parsed_id = std::stoul(get_param("motor_id", "8"), nullptr, 0);
    if (parsed_id == 0 || parsed_id > 127) {
      RCLCPP_ERROR(rclcpp::get_logger("GripperHardware"),
                   "motor_id %lu out of valid ORIBOT CAN ID range [1, 127]", parsed_id);
      return false;
    }
    motor_id_ = static_cast<uint32_t>(parsed_id);
  } catch (const std::exception&) {
    RCLCPP_ERROR(rclcpp::get_logger("GripperHardware"), "Invalid motor_id parameter");
    return false;
  }

  try {
    const long div = std::stol(get_param("bus_divider", "5"));
    bus_divider_.store(static_cast<uint32_t>(std::clamp<long>(div, 1L, 50L)),
                       std::memory_order_relaxed);
  } catch (const std::exception&) {
    bus_divider_.store(5U, std::memory_order_relaxed);
  }

  if (info.joints.size() != 1) {
    RCLCPP_ERROR(rclcpp::get_logger("GripperHardware"),
                 "GripperHardware strictly expects 1 actuated joint (J8), got %zu",
                 info.joints.size());
    return false;
  }
  joint_name_ = info.joints[0].name;

  RCLCPP_INFO(rclcpp::get_logger("GripperHardware"),
              "Configured standalone GripperHardware: joint=%s, mode=%s, csp_speed_limit=%.3f, "
              "transport=%s, CAN=%s, motor_id=%u, bus_divider=%u, can_fd=%s",
              joint_name_.c_str(), mode_str.c_str(),
              csp_speed_limit_.load(std::memory_order_relaxed),
              transport_str.c_str(), can_interface_.c_str(),
              static_cast<unsigned>(motor_id_),
              static_cast<unsigned>(bus_divider_.load()),
              can_fd_ ? "true" : "false");
  return true;
}

hardware_interface::CallbackReturn GripperHardware::on_init(
    const hardware_interface::HardwareInfo& info) {
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  if (!parse_config(info)) {
    return CallbackReturn::ERROR;
  }

  // Acquire shared or standalone CAN bus channel and register Layer-2 slot.
  try {
    channel_ = CanBusScheduler::instance().acquire(can_interface_, can_fd_);
    slot_handle_ = channel_->register_end_effector(
        joint_name_, openarmx::oribot_motor::MotorType::OB00,
        motor_id_, motor_id_, bus_divider_.load(std::memory_order_relaxed), transport_);
    slot_registered_ = true;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(rclcpp::get_logger("GripperHardware"),
                 "Failed to acquire/register gripper on '%s': %s",
                 can_interface_.c_str(), e.what());
    channel_.reset();
    return CallbackReturn::ERROR;
  }

  const std::string node_name = "openarmx_" + arm_prefix_ + "gripper_hardware_params";
  const std::string node_ns = node_namespace_.empty() ? "" : ("/" + node_namespace_);
  param_node_ = std::make_shared<rclcpp::Node>(node_name, node_ns);

  param_node_->declare_parameter<std::string>(
      "control_mode", control_mode_ == GripperControlMode::CSP ? "csp" : "mit");
  param_node_->declare_parameter<double>(
      "csp_speed_limit", csp_speed_limit_.load(std::memory_order_relaxed));
  param_node_->declare_parameter<double>("kp_gripper", kp_.load());
  param_node_->declare_parameter<double>("kd_gripper", kd_.load());
  param_node_->declare_parameter<double>("kp_joint8", kp_.load());
  param_node_->declare_parameter<double>("kd_joint8", kd_.load());
  param_node_->declare_parameter<int64_t>("bus_divider", bus_divider_.load());
  adaptive_config_.enabled = param_node_->declare_parameter<bool>("adaptive_grasp_enable", true);
  adaptive_config_.error = param_node_->declare_parameter<double>("gripper_stall_error_m", 0.005);
  adaptive_config_.movement = param_node_->declare_parameter<double>("gripper_stall_movement_m", 0.0005);
  adaptive_config_.settle = param_node_->declare_parameter<double>("gripper_stall_time_s", 0.1);
  adaptive_config_.release = param_node_->declare_parameter<double>("gripper_release_delta_m", 0.003);

  if (!std::isfinite(adaptive_config_.error) || adaptive_config_.error <= 0.0 ||
      !std::isfinite(adaptive_config_.movement) || adaptive_config_.movement <= 0.0 ||
      !std::isfinite(adaptive_config_.settle) || adaptive_config_.settle < 0.01 ||
      !std::isfinite(adaptive_config_.release) || adaptive_config_.release <= 0.0) {
    RCLCPP_ERROR(param_node_->get_logger(), "Invalid adaptive grasp thresholds");
    return CallbackReturn::ERROR;
  }

  adaptive_state_publisher_ =
      param_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
          "~/gripper_adaptive_state", 1);
  telemetry_publisher_ =
      param_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
          "~/gripper_telemetry", rclcpp::SensorDataQoS());
  motor_health_publisher_ =
      param_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
          "~/motor_health", rclcpp::SensorDataQoS());
  recover_motor_service_ =
      param_node_->create_service<openarmx_interfaces::srv::RecoverMotor>(
          "~/recover_motor",
          std::bind(&GripperHardware::recover_motor_callback, this,
                    std::placeholders::_1, std::placeholders::_2));
  diagnostics_timer_ = param_node_->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&GripperHardware::publish_diagnostics, this));

  param_callback_handle_ = param_node_->add_on_set_parameters_callback(
      std::bind(&GripperHardware::parameters_callback, this, std::placeholders::_1));

  param_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  param_executor_->add_node(param_node_);
  param_spin_thread_active_.store(true);
  param_spin_thread_ = std::thread([this]() {
    while (param_spin_thread_active_.load() && rclcpp::ok()) {
      param_executor_->spin_some(std::chrono::milliseconds(10));
    }
  });

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> GripperHardware::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> interfaces;
  interfaces.emplace_back(joint_name_, hardware_interface::HW_IF_POSITION, &pos_state_);
  interfaces.emplace_back(joint_name_, hardware_interface::HW_IF_VELOCITY, &vel_state_);
  interfaces.emplace_back(joint_name_, hardware_interface::HW_IF_EFFORT, &tau_state_);
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> GripperHardware::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.emplace_back(joint_name_, hardware_interface::HW_IF_POSITION, &pos_command_);
  interfaces.emplace_back(joint_name_, hardware_interface::HW_IF_VELOCITY, &vel_command_);
  interfaces.emplace_back(joint_name_, hardware_interface::HW_IF_EFFORT, &tau_command_);
  return interfaces;
}

bool GripperHardware::request_fresh_gripper_state(const std::string& context) {
  auto* motor = slot_handle_.motor;
  auto* device = slot_handle_.device;
  if (motor == nullptr || device == nullptr) return false;

  const auto begin_ns = steady_now_ns();
  const auto deadline_ns = begin_ns + 250000000ULL;
  constexpr uint64_t kMaxAgeNs = 250000000ULL;

  while (channel_->receive_epoch().lower_bound_ns() < begin_ns) {
    if (steady_now_ns() >= deadline_ns) {
      RCLCPP_ERROR(rclcpp::get_logger("GripperHardware"),
                   "%s: no empty CAN receive boundary within 250 ms", context.c_str());
      return false;
    }
    channel_->drain_rx_bounded(1000, 64, 1000);
    if (channel_->receive_epoch().lower_bound_ns() < begin_ns) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  const auto boundary_ns = channel_->receive_epoch().lower_bound_ns();
  const uint64_t prev_seq = motor->get_state_sequence();

  // Targeted refresh of ONLY this gripper motor (never disturbs co-bus arm).
  channel_->refresh_motor(motor, device);

  while (steady_now_ns() < deadline_ns) {
    channel_->drain_rx_bounded(1000, 64, 1000);
    const uint64_t now_ns = steady_now_ns();
    if (now_ns >= deadline_ns) break;
    if (fresh_startup_state(motor->get_state_sequence(), prev_seq,
                            motor->get_last_rx_steady_ns(), boundary_ns,
                            now_ns, kMaxAgeNs)) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return false;
}

bool GripperHardware::verify_preserved_current_limit() {
  using namespace openarmx::oribot_motor;
  auto* motor = slot_handle_.motor;
  auto* device = slot_handle_.device;
  if (motor == nullptr || device == nullptr || !channel_) return false;

  // Strictly query ONLY this gripper motor's preserved current limit; never touch co-bus arm motors.
  device->set_callback_mode(CallbackMode::STATE_AND_PARAM);
  motor->clear_param(MotorParam::LIMIT_CUR);
  const auto query = CanPacketEncoder::create_query_param_command(*motor, MotorParam::LIMIT_CUR);
  const bool sent = channel_->send_blocking_frame(device, query);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  while (sent && !motor->has_param(MotorParam::LIMIT_CUR) &&
         std::chrono::steady_clock::now() < deadline) {
    channel_->drain_rx_bounded(1000, 64, 1000);
  }
  const double amperes = motor->has_param(MotorParam::LIMIT_CUR)
                             ? motor->get_param(MotorParam::LIMIT_CUR)
                             : std::numeric_limits<double>::quiet_NaN();
  device->set_callback_mode(CallbackMode::STATE);
  if (!sent || !valid_position_speed_current_limit(motor->get_motor_type(), amperes)) {
    RCLCPP_ERROR(rclcpp::get_logger("GripperHardware"),
                 "Refusing gripper CSP configure: motor ID=%u LIMIT_CUR invalid (%.6f A)",
                 static_cast<unsigned>(motor_id_), amperes);
    return false;
  }
  return true;
}

hardware_interface::CallbackReturn GripperHardware::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  using namespace openarmx::oribot_motor;
  if (!channel_ || !slot_registered_ || slot_handle_.motor == nullptr ||
      slot_handle_.device == nullptr) {
    return CallbackReturn::ERROR;
  }

  std::lock_guard<std::mutex> lock(channel_->bus_mutex());
  auto* motor = slot_handle_.motor;
  auto* device = slot_handle_.device;
  device->set_callback_mode(CallbackMode::STATE);

  if (!request_fresh_gripper_state("gripper configure preflight")) {
    RCLCPP_ERROR(rclcpp::get_logger("GripperHardware"),
                 "Missing fresh gripper motor ID=%u state during configure",
                 static_cast<unsigned>(motor_id_));
    return CallbackReturn::ERROR;
  }
  if (motor->has_error()) {
    RCLCPP_ERROR(rclcpp::get_logger("GripperHardware"),
                 "Refusing gripper configure: motor ID=%u fault mask 0x%08X",
                 static_cast<unsigned>(motor_id_),
                 static_cast<unsigned>(motor->get_error_code()));
    return CallbackReturn::ERROR;
  }

  // Strictly configure ONLY this gripper motor (never disables/modifies arm motors).
  if (!channel_->disable_motor(motor, device)) {
    return CallbackReturn::ERROR;
  }
  if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(5));

  if (control_mode_ == GripperControlMode::MIT) {
    if (!channel_->send_blocking_frame(device, mit_set_mode_packet(*motor))) {
      return CallbackReturn::ERROR;
    }
    if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(2));
  } else {
    // CSP mode: preserve existing motor LIMIT_CUR (never overwrite), set RUN_MODE=5 and LIMIT_SPD.
    if (!verify_preserved_current_limit()) {
      return CallbackReturn::ERROR;
    }
    if (!channel_->send_blocking_frame(device, csp_set_mode_packet(*motor))) {
      return CallbackReturn::ERROR;
    }
    if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    const auto& limits = MOTOR_LIMIT_PARAMS[static_cast<std::size_t>(motor->get_motor_type())];
    const double applied = std::min(
        csp_speed_limit_.load(std::memory_order_relaxed), static_cast<double>(limits.vMax));
    if (!channel_->send_blocking_frame(
            device, csp_set_speed_limit_packet(*motor, static_cast<float>(applied)))) {
      return CallbackReturn::ERROR;
    }
    if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn GripperHardware::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  using namespace openarmx::oribot_motor;
  if (!channel_ || !slot_registered_ || slot_handle_.motor == nullptr ||
      slot_handle_.device == nullptr) {
    return CallbackReturn::ERROR;
  }

  std::lock_guard<std::mutex> lock(channel_->bus_mutex());
  auto* motor = slot_handle_.motor;
  auto* device = slot_handle_.device;
  device->set_callback_mode(CallbackMode::STATE);

  if (!request_fresh_gripper_state("gripper activation preflight")) {
    return CallbackReturn::ERROR;
  }
  if (motor->has_error()) {
    RCLCPP_ERROR(rclcpp::get_logger("GripperHardware"),
                 "Refusing gripper activation: motor ID=%u fault mask 0x%08X",
                 static_cast<unsigned>(motor_id_),
                 static_cast<unsigned>(motor->get_error_code()));
    return CallbackReturn::ERROR;
  }

  const double raw_pos = motor->get_position();
  if (!std::isfinite(raw_pos)) {
    return CallbackReturn::ERROR;
  }
  const double joint_pos = motor_radians_to_joint(raw_pos);
  pos_command_ = joint_pos;
  vel_command_ = 0.0;
  tau_command_ = 0.0;
  pos_state_ = joint_pos;
  vel_state_ = 0.0;
  tau_state_ = 0.0;

  CANPacket hold_pkt{};
  if (control_mode_ == GripperControlMode::CSP) {
    hold_pkt = csp_set_target_position_packet(*motor, static_cast<float>(raw_pos));
    // Pre-seed LOC_REF with current measured motor angle before enabling CSP motor.
    if (!channel_->send_blocking_frame(device, hold_pkt)) {
      RCLCPP_ERROR(rclcpp::get_logger("GripperHardware"),
                   "Gripper ID=%u initial CSP LOC_REF transmission failed",
                   static_cast<unsigned>(motor_id_));
      return CallbackReturn::ERROR;
    }
    if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::microseconds(200));
  } else {
    MotionControlParam hold_cmd{};
    hold_cmd.kp = kp_.load(std::memory_order_relaxed);
    hold_cmd.kd = kd_.load(std::memory_order_relaxed);
    hold_cmd.position = raw_pos;
    hold_pkt = CanPacketEncoder::create_motion_control_command(*motor, hold_cmd);
  }
  const uint64_t before_seq = motor->get_state_sequence();
  constexpr uint64_t kMaxAgeNs = 250000000ULL;

  const auto started = std::chrono::steady_clock::now();
  const auto started_ns = static_cast<uint64_t>(std::chrono::duration_cast<
      std::chrono::nanoseconds>(started.time_since_epoch()).count());

  const char* err = startup_handshake(
      1,
      [&](std::size_t) {
        return channel_->send_blocking_frame(
            device, CanPacketEncoder::create_enable_command(*motor));
      },
      [&](std::size_t) {
        return channel_->send_blocking_frame(device, hold_pkt);
      },
      [&] {
        channel_->refresh_motor(motor, device);
        channel_->drain_rx_bounded(1000, 64, 1000);
      },
      [&](std::size_t) {
        if (motor->has_error()) return StartupObservation::Fault;
        return fresh_startup_state(motor->get_state_sequence(), before_seq,
                                   motor->get_last_rx_steady_ns(), started_ns,
                                   steady_now_ns(), kMaxAgeNs) &&
                       motor->get_pattern() == 2
                   ? StartupObservation::Ready
                   : StartupObservation::Waiting;
      },
      [&] { return std::chrono::steady_clock::now() - started < std::chrono::milliseconds(150); },
      [&] {
        if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(2));
      });

  if (err != nullptr) {
    RCLCPP_ERROR(rclcpp::get_logger("GripperHardware"),
                 "Gripper ID=%u activation failed: %s; disabling gripper only",
                 static_cast<unsigned>(motor_id_), err);
    channel_->disable_motor(motor, device);
    return CallbackReturn::ERROR;
  }

  adaptive_grasp_.reset();
  active_.store(true, std::memory_order_release);
  return CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn GripperHardware::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  active_.store(false, std::memory_order_release);
  adaptive_grasp_.reset();
  if (!channel_ || !slot_registered_) return CallbackReturn::SUCCESS;

  std::lock_guard<std::mutex> lock(channel_->bus_mutex());
  // Strictly disable ONLY this gripper motor (never touches co-bus arm J1..J7).
  channel_->disable_motor(slot_handle_.motor, slot_handle_.device);
  channel_->drain_rx_bounded(0, 32, 500);
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type GripperHardware::read(
    const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/) {
  if (!channel_ || !slot_registered_ || slot_handle_.motor == nullptr) {
    return hardware_interface::return_type::ERROR;
  }

  std::lock_guard<std::mutex> lock(channel_->bus_mutex());
  channel_->drain_rx_for_ee(500, 32, 500);

  auto* motor = slot_handle_.motor;
  pos_state_ = motor_radians_to_joint(motor->get_position());
  vel_state_ = motor_radians_to_joint(motor->get_velocity());
  tau_state_ = 0.0;

  {
    std::lock_guard<std::mutex> dlock(diag_mutex_);
    latest_motor_torque_ = motor->get_torque();
    latest_motor_temperature_ = motor->get_temperature();
    latest_pattern_ = motor->get_pattern();
    latest_error_code_ = motor->get_error_code();
    latest_rx_steady_ns_ = motor->get_last_rx_steady_ns();
    latest_state_sequence_ = motor->get_state_sequence();
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type GripperHardware::write(
    const rclcpp::Time& /*time*/, const rclcpp::Duration& period) {
  if (!channel_ || !slot_registered_ || slot_handle_.motor == nullptr) {
    return hardware_interface::return_type::ERROR;
  }
  if (!active_.load(std::memory_order_acquire)) {
    return hardware_interface::return_type::OK;
  }

  std::lock_guard<std::mutex> lock(channel_->bus_mutex());
  const uint64_t now_ns = steady_now_ns();

  // Always update AdaptiveGrasp on every control tick so stall timing is exact.
  const double requested = std::clamp(pos_command_, 0.0005, GRIPPER_MAX_OPEN_M - 0.0005);
  const uint64_t rx_ns = slot_handle_.motor->get_last_rx_steady_ns();
  const bool fresh = rx_ns > 0 && now_ns >= rx_ns && (now_ns - rx_ns) < 100000000ULL;

  AdaptiveGrasp::Config cfg;
  {
    std::lock_guard<std::mutex> clock(config_mutex_);
    cfg = adaptive_config_;
  }
  const double effective_target = adaptive_grasp_.update(
      requested, pos_state_, period.seconds(), fresh, cfg);

  {
    std::lock_guard<std::mutex> dlock(diag_mutex_);
    adaptive_diagnostics_ = {
        1.0, requested, effective_target, pos_state_,
        adaptive_grasp_.locked() ? 1.0 : 0.0,
        fresh ? static_cast<double>(now_ns - rx_ns) * 1e-9 : -1.0,
    };
  }

  // Ask CanBusChannel Layer-2 tail-slot scheduler whether this tick has TX quota.
  const SlotDecision decision = channel_->request_ee_tx_slot(slot_handle_.slot_id, now_ns);
  if (decision != SlotDecision::Allowed) {
    if (decision == SlotDecision::DeferredQuotaFull ||
        decision == SlotDecision::DeferredArmFault) {
      std::lock_guard<std::mutex> dlock(diag_mutex_);
      ++tx_deferred_count_;
    }
    return hardware_interface::return_type::OK;
  }

  const double motor_target_rad = joint_to_motor_radians(effective_target);
  openarmx::oribot_motor::CANPacket pkt{};
  if (control_mode_ == GripperControlMode::CSP) {
    pkt = openarmx::oribot_motor::csp_set_target_position_packet(
        *slot_handle_.motor, static_cast<float>(motor_target_rad));
  } else {
    openarmx::oribot_motor::MotionControlParam cmd{};
    cmd.kp = kp_.load(std::memory_order_relaxed);
    cmd.kd = kd_.load(std::memory_order_relaxed);
    cmd.position = motor_target_rad;
    cmd.velocity = 0.0;
    cmd.torque = 0.0;
    pkt = openarmx::oribot_motor::CanPacketEncoder::create_motion_control_command(
        *slot_handle_.motor, cmd);
  }
  if (channel_->try_send_ee_frame(slot_handle_.slot_id, pkt)) {
    std::lock_guard<std::mutex> dlock(diag_mutex_);
    ++tx_sent_count_;
  }
  return hardware_interface::return_type::OK;
}

rcl_interfaces::msg::SetParametersResult GripperHardware::parameters_callback(
    const std::vector<rclcpp::Parameter>& parameters) {
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;
  res.reason = "success";

  const auto& ob00_limits = openarmx::oribot_motor::MOTOR_LIMIT_PARAMS[
      static_cast<std::size_t>(openarmx::oribot_motor::MotorType::OB00)];
  const double max_csp_speed = static_cast<double>(ob00_limits.vMax);

  for (const auto& p : parameters) {
    const std::string& name = p.get_name();
    if (name == "control_mode") {
      const std::string expected =
          control_mode_ == GripperControlMode::CSP ? "csp" : "mit";
      if (to_lower_copy(p.as_string()) != expected) {
        res.successful = false;
        res.reason = "control_mode cannot be changed at runtime";
      }
    } else if (name == "csp_speed_limit") {
      const double v = p.as_double();
      if (!std::isfinite(v) || v <= 0.0 || v > max_csp_speed) {
        res.successful = false;
        res.reason = "csp_speed_limit out of (0, OB00 vMax]";
      } else {
        csp_speed_limit_.store(v, std::memory_order_relaxed);
        if (control_mode_ == GripperControlMode::CSP && active_.load(std::memory_order_acquire) &&
            channel_ && slot_registered_ && slot_handle_.motor && slot_handle_.device) {
          std::lock_guard<std::mutex> bus_lock(channel_->bus_mutex());
          channel_->send_blocking_frame(
              slot_handle_.device,
              openarmx::oribot_motor::csp_set_speed_limit_packet(
                  *slot_handle_.motor, static_cast<float>(v)));
        }
      }
    } else if (name == "kp_gripper" || name == "kp_joint8") {
      const double v = p.as_double();
      if (!std::isfinite(v) || v < 0.0 || v > 500.0) {
        res.successful = false;
        res.reason = name + " out of [0, 500]";
      } else {
        kp_.store(v, std::memory_order_relaxed);
      }
    } else if (name == "kd_gripper" || name == "kd_joint8") {
      const double v = p.as_double();
      if (!std::isfinite(v) || v < 0.0 || v > 20.0) {
        res.successful = false;
        res.reason = name + " out of [0, 20]";
      } else {
        kd_.store(v, std::memory_order_relaxed);
      }
    } else if (name == "bus_divider") {
      const int64_t div = p.as_int();
      if (div < 1 || div > 50) {
        res.successful = false;
        res.reason = "bus_divider must be in [1, 50]";
      } else {
        const auto clamped = static_cast<uint32_t>(div);
        bus_divider_.store(clamped, std::memory_order_relaxed);
        if (channel_ && slot_registered_) {
          channel_->set_ee_bus_divider(slot_handle_.slot_id, clamped);
        }
      }
    } else if (name == "adaptive_grasp_enable") {
      std::lock_guard<std::mutex> lock(config_mutex_);
      adaptive_config_.enabled = p.as_bool();
    }
  }
  return res;
}

void GripperHardware::recover_motor_callback(
    const std::shared_ptr<openarmx_interfaces::srv::RecoverMotor::Request> request,
    std::shared_ptr<openarmx_interfaces::srv::RecoverMotor::Response> response) {
  using namespace openarmx::oribot_motor;
  response->success = false;
  response->verified = false;
  response->pattern = 0;
  response->fault = 0;

  if (!request->operator_confirmed) {
    response->message = "需要操作者确认已排除物理原因并完成必要支撑";
    return;
  }
  if (request->joint_index != 8) {
    response->message = "GripperHardware 仅负责 J8 夹爪（joint_index 必须为 8）";
    return;
  }
  if (!channel_ || !slot_registered_ || slot_handle_.motor == nullptr ||
      slot_handle_.device == nullptr) {
    response->message = "夹爪 CAN 硬件后端未初始化";
    return;
  }
  if (!active_.load(std::memory_order_acquire)) {
    response->message = "夹爪硬件未处于 active 状态，拒绝在线恢复";
    return;
  }

  std::lock_guard<std::mutex> lock(channel_->bus_mutex());
  auto* motor = slot_handle_.motor;
  auto* device = slot_handle_.device;
  device->set_callback_mode(CallbackMode::STATE);

  const uint64_t now0 = steady_now_ns();
  const uint64_t rx0 = motor->get_last_rx_steady_ns();
  const bool fresh0 = (rx0 > 0 && now0 >= rx0 && now0 - rx0 <= 250000000ULL);
  if (fresh0 && motor->get_pattern() == 2 && !motor->has_error()) {
    response->success = true;
    response->verified = true;
    response->pattern = 2;
    response->fault = 0;
    response->message = "J8 夹爪电机已处于无故障运行状态，未重复使能";
    return;
  }

  // 1. Clear fault strictly on J8 (never disturbs co-bus arm J1..J7).
  channel_->drain_rx_bounded(0, 64, 250);
  motor->clear_error_code();
  if (!channel_->send_blocking_frame(
          device, CanPacketEncoder::create_clear_fault_command(*motor))) {
    response->message = "J8 夹爪清错命令发送失败";
    return;
  }
  if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(15));

  if (!request_fresh_gripper_state("gripper recover post-clear")) {
    response->pattern = static_cast<uint8_t>(std::max(0, motor->get_pattern()));
    response->fault = motor->get_error_code();
    response->message = "J8 夹爪清错后未收到新鲜状态反馈";
    return;
  }
  if (motor->has_error()) {
    response->pattern = static_cast<uint8_t>(std::max(0, motor->get_pattern()));
    response->fault = motor->get_error_code();
    response->message = "J8 夹爪清错后仍报告故障，未尝试重新使能";
    return;
  }

  // 2. Reconfigure configured mode (MIT or CSP) strictly for J8.
  const double raw_pos = motor->get_position();
  if (!std::isfinite(raw_pos)) {
    response->message = "J8 夹爪实测位置无效，拒绝使能";
    return;
  }

  CANPacket hold_pkt{};
  if (control_mode_ == GripperControlMode::MIT) {
    if (!channel_->send_blocking_frame(device, mit_set_mode_packet(*motor))) {
      response->message = "J8 夹爪 MIT 运行模式写入失败";
      return;
    }
    if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    MotionControlParam hold_cmd{};
    hold_cmd.kp = kp_.load(std::memory_order_relaxed);
    hold_cmd.kd = kd_.load(std::memory_order_relaxed);
    hold_cmd.position = raw_pos;
    hold_pkt = CanPacketEncoder::create_motion_control_command(*motor, hold_cmd);
  } else {
    if (!verify_preserved_current_limit()) {
      response->message = "J8 夹爪 CSP 电流限幅校验失败，拒绝恢复";
      return;
    }
    if (!channel_->send_blocking_frame(device, csp_set_mode_packet(*motor))) {
      response->message = "J8 夹爪 CSP 运行模式写入失败";
      return;
    }
    if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    const auto& limits = MOTOR_LIMIT_PARAMS[static_cast<std::size_t>(motor->get_motor_type())];
    const double applied = std::min(
        csp_speed_limit_.load(std::memory_order_relaxed), static_cast<double>(limits.vMax));
    if (!channel_->send_blocking_frame(
            device, csp_set_speed_limit_packet(*motor, static_cast<float>(applied)))) {
      response->message = "J8 夹爪 CSP 速度限幅写入失败";
      return;
    }
    if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(2));
    hold_pkt = csp_set_target_position_packet(*motor, static_cast<float>(raw_pos));
    if (!channel_->send_blocking_frame(device, hold_pkt)) {
      response->message = "J8 夹爪 CSP 当前位姿保持参考发送失败";
      return;
    }
    if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::microseconds(200));
  }

  // 3. Enable J8 and verify 3 consecutive clean running feedback frames.
  if (!channel_->send_blocking_frame(device, CanPacketEncoder::create_enable_command(*motor))) {
    response->message = "J8 夹爪使能命令发送失败";
    return;
  }
  if (!channel_->send_blocking_frame(device, hold_pkt)) {
    response->message = "J8 夹爪使能后保持参考发送失败";
    return;
  }

  uint64_t prev_seq = motor->get_state_sequence();
  uint8_t stable_samples = 0;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(600);
  while (std::chrono::steady_clock::now() < deadline) {
    channel_->send_blocking_frame(device, hold_pkt);
    channel_->refresh_motor(motor, device);
    channel_->drain_rx_bounded(1000, 64, 1000);
    if (motor->get_state_sequence() > prev_seq) {
      prev_seq = motor->get_state_sequence();
      if (motor->get_pattern() == 2 && !motor->has_error()) {
        ++stable_samples;
        if (stable_samples >= 3) break;
      } else {
        stable_samples = 0;
      }
    }
    if (!skip_startup_sleeps_) std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  {
    std::lock_guard<std::mutex> dlock(diag_mutex_);
    latest_pattern_ = motor->get_pattern();
    latest_error_code_ = motor->get_error_code();
    latest_rx_steady_ns_ = motor->get_last_rx_steady_ns();
    latest_state_sequence_ = motor->get_state_sequence();
  }

  if (stable_samples < 3) {
    response->pattern = static_cast<uint8_t>(std::max(0, motor->get_pattern()));
    response->fault = motor->get_error_code();
    response->message = "J8 夹爪使能后未在时限内收到连续 3 帧无故障运行反馈";
    return;
  }

  const double synced_joint = motor_radians_to_joint(motor->get_position());
  pos_state_ = synced_joint;
  vel_state_ = 0.0;
  pos_command_ = synced_joint;
  vel_command_ = 0.0;
  adaptive_grasp_.reset();

  response->success = true;
  response->verified = true;
  response->pattern = 2;
  response->fault = 0;
  response->message = "J8 夹爪电机已清错并收到连续 3 帧无故障运行反馈，已同步当前保持位置";
}

void GripperHardware::publish_diagnostics() {
  if (!adaptive_state_publisher_ || !telemetry_publisher_) return;
  std::array<double, 6> diag{};
  double torque = 0.0;
  double temp = 25.0;
  int pattern = -1;
  uint32_t error_code = 0;
  uint64_t rx_ns = 0;
  uint64_t seq = 0;
  uint64_t sent = 0;
  uint64_t deferred = 0;
  {
    std::lock_guard<std::mutex> dlock(diag_mutex_);
    diag = adaptive_diagnostics_;
    torque = latest_motor_torque_;
    temp = latest_motor_temperature_;
    pattern = latest_pattern_;
    error_code = latest_error_code_;
    rx_ns = latest_rx_steady_ns_;
    seq = latest_state_sequence_;
    sent = tx_sent_count_;
    deferred = tx_deferred_count_;
  }
  const uint64_t now_ns = steady_now_ns();
  const uint64_t age_ns = (rx_ns > 0 && now_ns >= rx_ns) ? (now_ns - rx_ns) : UINT64_MAX;
  const double age_ms = seq > 0 ? (static_cast<double>(age_ns) * 1e-6) : -1.0;
  const auto health = motor_health(true, seq, pattern, error_code, age_ns);
  const bool expected_active = active_.load(std::memory_order_acquire);

  std_msgs::msg::Float64MultiArray amsg;
  amsg.data.assign(diag.begin(), diag.end());
  adaptive_state_publisher_->publish(amsg);

  std_msgs::msg::Float64MultiArray tmsg;
  tmsg.data = {
      1.0,
      static_cast<double>(motor_id_),
      static_cast<double>(bus_divider_.load(std::memory_order_relaxed)),
      torque,
      temp,
      static_cast<double>(sent),
      static_cast<double>(deferred),
      control_mode_ == GripperControlMode::CSP ? 1.0 : 0.0,
      static_cast<double>(pattern),
      static_cast<double>(error_code),
      age_ms,
      static_cast<double>(seq),
      static_cast<double>(static_cast<int>(health)),
      expected_active ? 1.0 : 0.0,
  };
  telemetry_publisher_->publish(tmsg);

  if (motor_health_publisher_ && param_node_) {
    const auto stamp_ns = param_node_->now().nanoseconds();
    std_msgs::msg::Float64MultiArray hmsg;
    hmsg.data = {
        2.0,
        static_cast<double>(motor_health_sequence_++),
        static_cast<double>(stamp_ns / 1000000000LL),
        static_cast<double>(stamp_ns % 1000000000LL),
        expected_active ? 1.0 : 0.0,
        static_cast<double>(motor_id_),
        1.0,
        static_cast<double>(pattern),
        static_cast<double>(error_code),
        age_ms,
        static_cast<double>(seq),
        static_cast<double>(static_cast<int>(health)),
    };
    motor_health_publisher_->publish(hmsg);
  }
}

}  // namespace openarmx_hardware

PLUGINLIB_EXPORT_CLASS(openarmx_hardware::GripperHardware, hardware_interface::SystemInterface)
