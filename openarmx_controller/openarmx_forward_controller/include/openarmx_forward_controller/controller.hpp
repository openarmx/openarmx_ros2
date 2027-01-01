#pragma once
#include "openarmx_forward_controller/command.hpp"
#include "openarmx_forward_controller/dynamics.hpp"
#include "openarmx_forward_controller/feedforward.hpp"
#include <atomic>
#include <controller_interface/controller_interface.hpp>
#include <map>
#include <mutex>
#include <openarmx_interfaces/msg/joint_reference7.hpp>
#include <openarmx_interfaces/msg/mit_full_command7.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
namespace openarmx_forward_controller {
class ForwardController : public controller_interface::ControllerInterface {
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;
  controller_interface::return_type update(const rclcpp::Time &,
                                           const rclcpp::Duration &) override;

private:
  struct Settings {
    Values kp{150, 150, 150, 150, 50, 50, 50}, kd{15, 15, 20, 15, 2.5, 2.5, 2.5};
    double scale{.8}, kout{5}, timeout{.1};
    bool rnea{true};
    bool ff_limit{true}, ff_slew{true};
    Values ff_max{20, 20, 7, 7, 2, 2, 2}, ff_rate{8, 8, 4, 4, 2, 2, 2};
    bool velocity_limit{true}, acceleration_limit{false};
    Values vmax{4.5, 4.5, 6, 6, 9.9, 9.9, 9.9};
    Values amax{2, 2, 2, 2, 3, 3.5, 3.5};
    std::array<double, 3> gravity{0, 0, -9.81};
    double command_state_publish_rate{100.0};
  };
  std::vector<std::string> joints_, interfaces_;
  std::string mode_, velocity_law_, q_only_derivatives_;
  Values tmax_{}, q_{}, prev_q_{}, prev_dq_{};
  bool legacy_gripper_enable_{false};
  bool guard_enabled_{false}, guard_was_blocked_{false};
  std::array<size_t,2> guard_indices_{};
  std::atomic<bool> guard_blocked_{false};
  std::atomic<bool> hw_paused_{false};
  bool hw_was_paused_{false};
  double guard_source_boundary_{0};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr safety_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr gripper_pub_;
  std::array<std::array<size_t, 5>, 7> cmd_idx_{};
  std::array<size_t, 7> state_idx_{};
  Dynamics dynamics_;
  FeedforwardLimiter feedforward_;
  Settings settings_;
  realtime_tools::RealtimeBuffer<Command> input_;
  realtime_tools::RealtimeBuffer<Settings> settings_buffer_;
  using PublisherKey = std::array<uint8_t, RMW_GID_STORAGE_SIZE + 1>;
  std::map<PublisherKey, StreamOrder> orders_;
  std::mutex input_mutex_;
  std::atomic<bool> active_{false};
  std::atomic<uint64_t> rejected_{0};
  double activation_{0}, cmd_state_pub_accum_s_{0};
  uint64_t simple_seq_{0}, ticks_{0};
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr simple_sub_;
  rclcpp::Subscription<openarmx_interfaces::msg::JointReference7>::SharedPtr
      reference_sub_;
  rclcpp::Subscription<openarmx_interfaces::msg::MitFullCommand7>::SharedPtr
      full_sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr params_;
  std::unique_ptr<
      realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>
      status_;
  std::unique_ptr<
      realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>
      command_joint_state_pub_;
  bool accept(Command &, const std::array<std::string, 7> &, size_t,
              const rclcpp::MessageInfo &);
  bool within_limits(const Command &, const Settings &) const;
  void write(size_t i, size_t interface, double value);
};
} // namespace openarmx_forward_controller
