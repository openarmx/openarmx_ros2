#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <openarmx_interfaces/srv/motor_filter_parameter.hpp>
#include <openarmx_interfaces/srv/motor_parameter_directory.hpp>
#include <openarmx/can/socket/openarmx.hpp>
#include <openarmx/oribot_motor/oribot_motor_constants.hpp>

namespace {
using FilterSrv = openarmx_interfaces::srv::MotorFilterParameter;
using DirectorySrv = openarmx_interfaces::srv::MotorParameterDirectory;
using openarmx::oribot_motor::MotorParam;
using openarmx::oribot_motor::MotorType;
using openarmx::oribot_motor::ParamValueType;
using openarmx::oribot_motor::CallbackMode;
using OpenArmX = openarmx::can::socket::OpenArmX;

struct ParamInfo {
  const char* name;
  MotorParam param;
  const char* type;
  const char* unit;
  float minimum;
  float maximum;
  bool writable;
};

const std::vector<ParamInfo>& catalog() {
  static const std::vector<ParamInfo> entries = {
    {"mech_pos", MotorParam::MECH_POS, "float32", "rad", -100000.0f, 100000.0f, false},
    {"cur_kp", MotorParam::CUR_KP, "float32", "vendor-defined", 0.0f, 0.55f, true},
    {"cur_ki", MotorParam::CUR_KI, "float32", "vendor-defined", 0.0f, 0.037f, true},
    {"cur_filt_gain", MotorParam::CUR_FILT_GAIN, "float32", "unitless", 0.0f, 1.0f, true},
    {"loc_kp", MotorParam::LOC_KP, "float32", "vendor-defined", 0.0f, 5000.0f, true},
    {"spd_kp", MotorParam::SPD_KP, "float32", "vendor-defined", 0.0f, 1000.0f, true},
    {"spd_ki", MotorParam::SPD_KI, "float32", "vendor-defined", 0.0f, 100.0f, true},
    {"spd_filt_gain", MotorParam::SPD_FILT_GAIN, "float32", "unitless", 0.0f, 1.0f, true},
    {"acc_rad", MotorParam::ACC_RAD, "float32", "rad/s^2", 0.0f, 1000.0f, true},
    {"limit_spd", MotorParam::LIMIT_SPD, "float32", "rad/s", 0.0f, 100.0f, true},
  };
  return entries;
}

class MotorParameterServer : public rclcpp::Node {
 public:
  MotorParameterServer() : Node("openarmx_motor_parameter_service") {
    const auto left_if = declare_parameter<std::string>("left_can_interface", "can0");
    const auto right_if = declare_parameter<std::string>("right_can_interface", "can1");
    left_ = make_arm(left_if);
    right_ = make_arm(right_if);
    left_filter_ = create_service<FilterSrv>("/openarmx_left_hardware_params/motor_filter_parameter",
      [this](std::shared_ptr<FilterSrv::Request> req, std::shared_ptr<FilterSrv::Response> res) { parameter(left_, left_mutex_, req, res); });
    right_filter_ = create_service<FilterSrv>("/openarmx_right_hardware_params/motor_filter_parameter",
      [this](std::shared_ptr<FilterSrv::Request> req, std::shared_ptr<FilterSrv::Response> res) { parameter(right_, right_mutex_, req, res); });
    left_directory_ = create_service<DirectorySrv>("/openarmx_left_hardware_params/motor_parameter_directory",
      [this](std::shared_ptr<DirectorySrv::Request> req, std::shared_ptr<DirectorySrv::Response> res) { directory(req, res); });
    right_directory_ = create_service<DirectorySrv>("/openarmx_right_hardware_params/motor_parameter_directory",
      [this](std::shared_ptr<DirectorySrv::Request> req, std::shared_ptr<DirectorySrv::Response> res) { directory(req, res); });
    RCLCPP_INFO(get_logger(), "Lightweight parameter service ready; motors remain disabled; no motion commands are sent");
  }

 private:
  static std::unique_ptr<OpenArmX> make_arm(const std::string& iface) {
    auto arm = std::make_unique<OpenArmX>(iface, false);
    const std::vector<MotorType> types = {MotorType::OB04, MotorType::OB04,
      MotorType::OB03, MotorType::OB03, MotorType::OB00, MotorType::OB00, MotorType::OB00};
    const std::vector<uint32_t> ids = {1, 2, 3, 4, 5, 6, 7};
    arm->init_arm_motors(types, ids, ids);
    return arm;
  }

  static void directory(const std::shared_ptr<DirectorySrv::Request> req,
                        std::shared_ptr<DirectorySrv::Response> res) {
    res->success = false;
    if (!req || req->joint_index < 1 || req->joint_index > 7) {
      res->message = "joint_index must be 1..7";
      return;
    }
    res->motor_type = req->joint_index <= 2 ? "OB04" : (req->joint_index <= 4 ? "OB03" : "OB00");
    for (const auto& p : catalog()) {
      res->names.emplace_back(p.name);
      res->parameter_indices.push_back(static_cast<uint16_t>(p.param));
      res->value_types.emplace_back(p.type);
      res->units.emplace_back(p.unit);
      res->minimum.push_back(p.minimum);
      const float maximum = p.param == MotorParam::LIMIT_SPD
          ? (req->joint_index <= 2 ? 15.0f : (req->joint_index <= 4 ? 20.0f : 33.0f))
          : p.maximum;
      res->maximum.push_back(maximum);
      res->readable.push_back(true);
      res->writable.push_back(p.writable);
    }
    res->success = true;
    res->message = "standalone SocketCAN owner; ros2_control is not running";
  }

  static void parameter(std::unique_ptr<OpenArmX>& arm, std::mutex& mutex,
      const std::shared_ptr<FilterSrv::Request> req,
      std::shared_ptr<FilterSrv::Response> res) {
    res->success = false;
    res->value_valid = false;
    if (!arm || !req || req->joint_index < 1 || req->joint_index > 7) {
      res->message = "joint_index must be 1..7";
      return;
    }
    const ParamInfo* info = nullptr;
    if (!req->parameter_name.empty()) {
      for (const auto& p : catalog()) {
        if (req->parameter_name == p.name) { info = &p; break; }
      }
      if (!info) { res->message = "unknown parameter name"; return; }
    } else {
      MotorParam resolved = MotorParam::NONE;
      if (openarmx::oribot_motor::motor_param_from_id(req->parameter_index, resolved)) {
        for (const auto& p : catalog()) {
          if (p.param == resolved) { info = &p; break; }
        }
      }
    }
    if (req->operation != FilterSrv::Request::SAVE && !info) {
      res->message = "parameter is not in writable catalog";
      return;
    }
    if (req->operation == FilterSrv::Request::WRITE && !info->writable) {
      res->message = "parameter is read-only";
      return;
    }
    if (req->operation == FilterSrv::Request::SAVE) {
      std::lock_guard<std::mutex> lock(mutex);
      const auto motors = arm->get_arm().get_motors();
      if (req->joint_index > motors.size() || motors[req->joint_index - 1] == nullptr) {
        res->message = "selected motor is not configured";
        return;
      }
      res->success = arm->save_arm_param_motor(
          motors[req->joint_index - 1]->get_send_can_id());
      res->message = res->success
          ? "Flash save command sent; verify persistence by power-cycle readback"
          : "Flash save command send failed";
      return;
    }
    const float maximum = info->param == MotorParam::LIMIT_SPD
        ? (req->joint_index <= 2 ? 15.0f : (req->joint_index <= 4 ? 20.0f : 33.0f))
        : info->maximum;
    res->parameter_name = info->name;
    res->value_type = info->type;
    res->minimum = info->minimum;
    res->maximum = maximum;
    res->writable = info->writable;
    if (req->operation != FilterSrv::Request::READ && req->operation != FilterSrv::Request::WRITE) {
      res->message = "operation must be READ/WRITE/SAVE";
      return;
    }
    if (req->operation == FilterSrv::Request::WRITE &&
        (!std::isfinite(req->value) || req->value < info->minimum || req->value > maximum)) {
      res->message = "value outside catalog bounds for this motor model";
      return;
    }
    std::lock_guard<std::mutex> lock(mutex);
    auto motors = arm->get_arm().get_motors();
    auto* motor = motors[req->joint_index - 1];
    const auto motor_id = motor->get_send_can_id();
    const auto param = info->param;
    arm->set_callback_mode_all(CallbackMode::STATE_AND_PARAM);
    motor->clear_param(param);
    if (req->operation == FilterSrv::Request::WRITE) {
      if (!arm->write_arm_param_motor(motor_id, param, req->value, ParamValueType::FLOAT)) {
        arm->set_callback_mode_all(CallbackMode::STATE);
        res->message = "parameter write frame send failed";
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    motor->clear_param(param);
    if (!arm->query_arm_param_motor(motor_id, param)) {
      arm->set_callback_mode_all(CallbackMode::STATE);
      res->message = "parameter query frame send failed";
      return;
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    while (std::chrono::steady_clock::now() < deadline && !motor->has_param(param)) {
      arm->recv_all(1000);
    }
    if (!motor->has_param(param)) {
      arm->set_callback_mode_all(CallbackMode::STATE);
      res->message = "CAN parameter reply timeout";
      return;
    }
    const float actual = motor->get_param(param);
    arm->set_callback_mode_all(CallbackMode::STATE);
    if (!std::isfinite(actual)) {
      res->message = "non-finite parameter reply";
      return;
    }
    res->value = actual;
    res->value_valid = true;
    if (req->operation == FilterSrv::Request::WRITE && std::abs(actual - req->value) > 1.0e-4f) {
      res->message = "write readback mismatch";
      return;
    }
    res->success = true;
    res->message = req->operation == FilterSrv::Request::WRITE
        ? "written and verified; Flash persistence save not yet requested"
        : "read from CAN";
  }

  std::unique_ptr<OpenArmX> left_, right_;
  std::mutex left_mutex_, right_mutex_;
  rclcpp::Service<FilterSrv>::SharedPtr left_filter_, right_filter_;
  rclcpp::Service<DirectorySrv>::SharedPtr left_directory_, right_directory_;
};
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<MotorParameterServer>());
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("openarmx_motor_parameter_service"), "%s", e.what());
    rclcpp::shutdown();
    return 2;
  }
  rclcpp::shutdown();
  return 0;
}
