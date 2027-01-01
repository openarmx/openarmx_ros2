#pragma once

#include "openarmx_cartesian_controller/command_arbiter.hpp"
#include "openarmx_cartesian_controller/kinematics_dynamics.hpp"
#include "openarmx_cartesian_controller/shaper.hpp"
#include "openarmx_cartesian_controller/solvers.hpp"
#include "openarmx_cartesian_controller/types.hpp"

#include <array>
#include <atomic>
#include <controller_interface/controller_interface.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <mutex>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <vector>

namespace openarmx_cartesian_controller {

class OpenArmXCartesianController : public controller_interface::ControllerInterface {
 public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(
      const rclcpp_lifecycle::State &previous_state) override;
  controller_interface::CallbackReturn on_activate(
      const rclcpp_lifecycle::State &previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
      const rclcpp_lifecycle::State &previous_state) override;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;

  controller_interface::return_type update(const rclcpp::Time &time,
                                           const rclcpp::Duration &period) override;

 private:
  static SolverType parse_solver_type(const std::string &name);
  static ResponseMode parse_response_mode(const std::string &name);
  static NonconvergedPolicy parse_nonconverged_policy(const std::string &name);
  void write_cmd(size_t joint_idx, size_t iface_idx, double value);

  // Configuration
  std::vector<std::string> joints_;
  std::vector<std::string> command_interfaces_list_;
  std::string control_mode_{"mit"};
  std::string base_frame_{"openarmx_body_link0"};
  std::string tip_frame_{"openarmx_left_link7_pico"};
  Vec7 tmax_{(Vec7() << 120.0, 120.0, 60.0, 60.0, 14.0, 14.0, 14.0).finished()};

  // Hardware interface index caches (resolved in on_activate)
  std::array<std::array<size_t, 5>, 7> cmd_idx_{};
  std::array<size_t, 7> state_pos_idx_{};
  std::array<size_t, 7> state_vel_idx_{};
  bool has_vel_state_{false};
  bool guard_enabled_{false};
  bool guard_was_blocked_{false};
  std::atomic<bool> hw_paused_{false};
  bool hw_was_paused_{false};
  std::array<size_t, 2> guard_idx_{};

  // Core RT modules (zero dynamic allocation in update())
  KinematicsDynamics kin_dyn_;
  CartesianSolverEngine solver_;
  CommandArbiter arbiter_;
  FeedforwardLimiter ff_limiter_;
  std::array<AxisReference, 7> shaper_{};

  // Persistent RT states
  Vec7 q_solver_{Vec7::Zero()};    // Solver internal integrated configuration (tethered by leash)
  Vec7 q_ref_{Vec7::Zero()};       // Final shaped joint position sent to hardware
  Vec7 prev_dq_{Vec7::Zero()};     // Solver previous joint velocity
  Vec7 prev_out_dq_{Vec7::Zero()}; // Final shaped joint velocity sent to hardware
  Vec7 tracking_i_{Vec7::Zero()};   // Closed-loop MIT integral torque compensation (Nm)
  Vec7 pos_err_filt_{Vec7::Zero()}; // Low-pass filtered MIT position tracking error (rad)
  Vec7 vel_err_filt_{Vec7::Zero()}; // Low-pass filtered MIT velocity tracking error (rad/s)
  Vec7 cog_ws1_{Vec7::Zero()};      // Adaptive 1st-harmonic cogging sine weights (Nm)
  Vec7 cog_wc1_{Vec7::Zero()};      // Adaptive 1st-harmonic cogging cosine weights (Nm)
  Vec7 cog_ws2_{Vec7::Zero()};      // Adaptive 2nd-harmonic cogging sine weights (Nm)
  Vec7 cog_wc2_{Vec7::Zero()};      // Adaptive 2nd-harmonic cogging cosine weights (Nm)
  Vec7 nominal_kp_{(Vec7() << 150.0, 150.0, 150.0, 150.0, 50.0, 50.0, 50.0).finished()};
  Vec7 nominal_kd_{(Vec7() << 15.0, 15.0, 20.0, 15.0, 2.5, 2.5, 2.5).finished()};
  Vec7 comp_gain_scale_{Vec7::Ones()};  // Smoothed bidirectional tracking-comp gain scale
  SolverType last_solver_type_{SolverType::QP};
  uint64_t ticks_{0};
  uint64_t step_jump_guards_{0};
  uint32_t fallback_cycles_{0};
  double cmd_state_pub_accum_s_{0.0};

  // Thread-safe Non-RT -> RT communication
  CartesianSettings settings_;
  std::mutex param_mutex_;
  realtime_tools::RealtimeBuffer<CartesianSettings> settings_buf_;
  realtime_tools::RealtimeBuffer<PoseCommand> pose_buf_;
  realtime_tools::RealtimeBuffer<TwistCommand> twist_buf_;
  realtime_tools::RealtimeBuffer<WrenchCommand> wrench_buf_;

  std::atomic<bool> active_{false};
  std::atomic<uint64_t> pose_seq_{0};
  std::atomic<uint64_t> twist_seq_{0};
  std::atomic<uint64_t> wrench_seq_{0};
  std::atomic<uint64_t> rejected_msgs_{0};

  // ROS 2 subscriptions & RT publishers
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr safety_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;

  std::unique_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>>
      current_pose_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>
      diagnostics_pub_;
  std::unique_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>
      command_joint_state_pub_;
};

}  // namespace openarmx_cartesian_controller
