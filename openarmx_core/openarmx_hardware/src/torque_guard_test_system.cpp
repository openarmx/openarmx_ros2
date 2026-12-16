// Explicit test-only backend: no CAN sockets, same production guard runtime.
#include "openarmx_hardware/torque_guard_runtime.hpp"
#include <cstdlib>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <thread>
namespace openarmx_hardware {
class TorqueGuardTestSystem : public hardware_interface::SystemInterface {
  using Seven = openarmx_control_core::Seven;
  TorqueGuardRuntime guard_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
  std::atomic<bool> exiting_{false};
  std::mutex mutex_;
  Seven injected_{};
  bool feedback_{true};
  bool active_{false};
  unsigned running_mask_{127}, fault_mask_{0};
  std::array<double, 8> q_{}, v_{}, tau_{}, qc_{}, vc_{}, tc_{}, kp_{}, kd_{};
  openarmx_control_core::GuardSample sample_;
  uint64_t seq_{0};
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr input_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr motor_state_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr output_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::array<double, 35> sent_{};

public:
  ~TorqueGuardTestSystem() override {
    exiting_ = true;
    executor_.cancel();
    if (thread_.joinable())
      thread_.join();
  }
  hardware_interface::CallbackReturn
  on_init(const hardware_interface::HardwareInfo &info) override {
    if (!std::getenv("OPENARMX_GUARD_TESTING") ||
        std::string(std::getenv("OPENARMX_GUARD_TESTING")) != "1" ||
        !std::getenv("ROS_DOMAIN_ID") ||
        std::string(std::getenv("ROS_DOMAIN_ID")) == "0")
      return hardware_interface::CallbackReturn::ERROR;
    if (hardware_interface::SystemInterface::on_init(info) !=
        hardware_interface::CallbackReturn::SUCCESS)
      return hardware_interface::CallbackReturn::ERROR;
    try {
      const auto arm = info.hardware_parameters.at("arm_prefix");
      const auto ns = info.hardware_parameters.count("node_namespace")
                          ? info.hardware_parameters.at("node_namespace")
                          : "";
      node_ = std::make_shared<rclcpp::Node>(
          "openarmx_" + arm + "hardware_params", ns.empty() ? "" : "/" + ns);
      guard_.configure(info, node_);
      input_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
          "~/test_feedback", 1,
          [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr m) {
            if (m->data.size() != 8)
              return;
            std::lock_guard<std::mutex> lock(mutex_);
            std::copy_n(m->data.begin(), 7, injected_.begin());
            feedback_ = m->data[7] > 0;
          });
      motor_state_ = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
          "~/test_motor_state", 1,
          [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr m) {
            if (m->data.size() != 2)
              return;
            for (double mask : m->data)
              if (!std::isfinite(mask) || mask < 0 || mask > 127 ||
                  std::floor(mask) != mask)
                return;
            std::lock_guard<std::mutex> lock(mutex_);
            running_mask_ = static_cast<unsigned>(m->data[0]);
            fault_mask_ = static_cast<unsigned>(m->data[1]);
          });
      output_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(
          "~/test_sent_command", 1);
      timer_ =
          node_->create_wall_timer(std::chrono::milliseconds(20), [this]() {
            std_msgs::msg::Float64MultiArray m;
            {
              std::lock_guard<std::mutex> lock(mutex_);
              m.data.assign(sent_.begin(), sent_.end());
            }
            output_->publish(m);
          });
      executor_.add_node(node_);
      thread_ = std::thread([this]() { executor_.spin(); });
    } catch (const std::exception &e) {
      if (node_)
        RCLCPP_ERROR(node_->get_logger(), "%s", e.what());
      return hardware_interface::CallbackReturn::ERROR;
    }
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  std::vector<hardware_interface::StateInterface>
  export_state_interfaces() override {
    std::vector<hardware_interface::StateInterface> out;
    for (size_t i = 0; i < info_.joints.size(); ++i) {
      out.emplace_back(info_.joints[i].name, "position", &q_[i]);
      out.emplace_back(info_.joints[i].name, "velocity", &v_[i]);
      out.emplace_back(info_.joints[i].name, "effort", &tau_[i]);
    }
    if (guard_.enabled()) {
      out.emplace_back(info_.joints[0].name, "torque_guard_state",
                       &guard_.state_interface);
      out.emplace_back(info_.joints[0].name, "torque_guard_event",
                       &guard_.event_interface);
    }
    return out;
  }
  std::vector<hardware_interface::CommandInterface>
  export_command_interfaces() override {
    std::vector<hardware_interface::CommandInterface> out;
    for (size_t i = 0; i < info_.joints.size(); ++i)
      for (const auto &interface : info_.joints[i].command_interfaces) {
        double *p = interface.name == "position"   ? &qc_[i]
                    : interface.name == "velocity" ? &vc_[i]
                    : interface.name == "effort"   ? &tc_[i]
                    : interface.name == "kp"       ? &kp_[i]
                                                   : &kd_[i];
        out.emplace_back(info_.joints[i].name, interface.name, p);
      }
    return out;
  }
  hardware_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &) override {
    active_ = true;
    guard_.activate();
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  hardware_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &) override {
    active_ = false;
    guard_.deactivate();
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  hardware_interface::return_type read(const rclcpp::Time &,
                                       const rclcpp::Duration &) override {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (feedback_) {
        sample_.received.fill(TorqueGuardRuntime::steady());
        sample_.sequence.fill(++seq_);
        for (size_t i = 0; i < 7; ++i) {
          sample_.running[i] = active_ && (running_mask_ & (1u << i)) != 0;
          sample_.fault[i] = (fault_mask_ & (1u << i)) != 0;
        }
        sample_.tau = injected_;
      }
    }
    for (size_t i = 0; i < 7; ++i) {
      sample_.q[i] = q_[i];
      sample_.dq[i] = v_[i];
      tau_[i] = sample_.tau[i];
    }
    guard_.observe(sample_, TorqueGuardRuntime::steady());
    return hardware_interface::return_type::OK;
  }
  hardware_interface::return_type
  write(const rclcpp::Time &, const rclcpp::Duration &period) override {
    Seven q, v, t, k, d;
    for (size_t i = 0; i < 7; ++i) {
      q[i] = qc_[i];
      v[i] = vc_[i];
      t[i] = tc_[i];
      k[i] = kp_[i];
      d[i] = kd_[i];
    }
    try {
      guard_.output(period.seconds(), q, v, t, k, d);
    } catch (...) {
      return hardware_interface::return_type::ERROR;
    }
    for (size_t i = 0; i < 7; ++i) {
      const double velocity =
          std::clamp((q[i] - q_[i]) / period.seconds(), -.5, .5);
      q_[i] += velocity * period.seconds();
      v_[i] = velocity;
    }
    for (size_t i = 7; i < info_.joints.size(); ++i)
      q_[i] = qc_[i];
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (size_t i = 0; i < 7; ++i) {
        sent_[5 * i] = q[i];
        sent_[5 * i + 1] = v[i];
        sent_[5 * i + 2] = t[i];
        sent_[5 * i + 3] = k[i];
        sent_[5 * i + 4] = d[i];
      }
    }
    return hardware_interface::return_type::OK;
  }
};
} // namespace openarmx_hardware
PLUGINLIB_EXPORT_CLASS(openarmx_hardware::TorqueGuardTestSystem,
                       hardware_interface::SystemInterface)
