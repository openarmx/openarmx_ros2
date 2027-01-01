#pragma once

#include "openarmx_controller_mux/mux_state_machine.hpp"

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <openarmx_interfaces/action/follow_cartesian_trajectory.hpp>
#include <openarmx_interfaces/msg/joint_reference7.hpp>
#include <openarmx_interfaces/msg/mit_full_command7.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <trajectory_msgs/msg/multi_dof_joint_trajectory.hpp>

#include <atomic>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace openarmx_controller_mux {

class ControllerMuxNode : public rclcpp::Node {
 public:
  using JointAction = control_msgs::action::FollowJointTrajectory;
  using JointServerGoalHandle = rclcpp_action::ServerGoalHandle<JointAction>;
  using JointClientGoalHandle = rclcpp_action::ClientGoalHandle<JointAction>;

  using CartAction = openarmx_interfaces::action::FollowCartesianTrajectory;
  using CartServerGoalHandle = rclcpp_action::ServerGoalHandle<CartAction>;
  using CartClientGoalHandle = rclcpp_action::ClientGoalHandle<CartAction>;

  explicit ControllerMuxNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  ~ControllerMuxNode() override;

 private:
  static double steady_now_s();
  static ControlMode parse_control_mode(const std::string &mode_str);
  static std::string json_escape(const std::string &in);

  // Low-latency controller_manager switch + readiness barrier
  bool query_managed_active_controllers(const std::string &target_ctrl,
                                        std::vector<std::string> &active_others_out,
                                        bool &target_already_active_out);
  bool execute_switch(const std::string &deactivate_ctrl,
                      const std::string &activate_ctrl,
                      int required_ready_ticks,
                      uint64_t expected_gate_epoch,
                      double &elapsed_ms_out,
                      std::string &error_out);

  // Hardware pause / rearm safety gate handlers
  void handle_safety_alert(const std_msgs::msg::String::ConstSharedPtr &msg);
  void handle_hardware_blocked(HardwareGateState state, const std::string &reason);
  void check_safety_alert_freshness();
  void trigger_post_unlock_resync(uint64_t expected_gate_epoch);
  void clear_pending_rt_buffers();
  void cancel_active_backend_actions();
  bool is_gate_open_at_epoch(uint64_t expected_gate_epoch) const;

  uint64_t current_ready_seq(const std::string &ctrl_name) const;
  void bump_ready_seq(const std::string &ctrl_name);
  bool wait_controller_ready(const std::string &ctrl_name,
                             uint64_t before_seq,
                             int required_ticks);

  // Generic RT topic trigger handler (zero-overhead when active, async switch + replay when idle)
  void handle_rt_trigger(Channel ch,
                         std::function<void()> store_latest,
                         std::function<void()> replay_latest,
                         int required_ready_ticks);

  // Worker thread helpers (tracked & joined on shutdown)
  void launch_worker(std::function<void()> task);
  void reap_finished_workers();
  void reap_stale_pending_goals();

  // Action relay handlers
  void execute_joint_trajectory_goal(
      const std::shared_ptr<JointServerGoalHandle> &server_goal,
      RequestDecision initial_decision);
  void execute_cartesian_trajectory_goal(
      const std::shared_ptr<CartServerGoalHandle> &server_goal,
      RequestDecision initial_decision);

  void publish_status();
  void publish_standby_pose();

  // Parameters
  std::string arm_;
  ControlMode control_mode_{ControlMode::MIT};
  std::string cm_name_;
  std::string base_frame_;
  std::string tip_frame_;
  std::string forward_ctrl_;
  std::string cartesian_ctrl_;
  std::string jtc_backend_ctrl_;
  std::string ctc_backend_ctrl_;
  std::string joint_traj_public_action_;
  std::string joint_traj_backend_action_;
  std::string cart_traj_public_action_;
  std::string cart_traj_backend_action_;
  double idle_release_s_{0.30};
  double switch_timeout_s_{1.0};
  double pending_goal_timeout_s_{2.0};
  int readiness_wait_ms_{40};
  bool enable_raw_ctc_topic_trigger_{false};
  bool require_hardware_safety_gate_{true};
  std::string safety_alert_topic_;
  double safety_alert_timeout_s_{0.8};

  // Hardware safety gate tracking
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr safety_alert_sub_;
  std::atomic<double> last_safety_msg_steady_s_{0.0};
  std::atomic<bool> safety_msg_received_{false};
  std::atomic<bool> resync_in_flight_{false};

  // Active backend trajectory goal handles (canceled immediately on hardware pause)
  std::mutex active_action_mutex_;
  JointClientGoalHandle::SharedPtr active_joint_backend_goal_;
  CartClientGoalHandle::SharedPtr active_cart_backend_goal_;

  // State machine
  mutable std::mutex sm_mutex_;
  std::unique_ptr<MuxStateMachine> sm_;

  // Callback groups (MultiThreadedExecutor deadlock prevention)
  rclcpp::CallbackGroup::SharedPtr service_cb_group_;
  rclcpp::CallbackGroup::SharedPtr monitor_cb_group_;
  rclcpp::CallbackGroup::SharedPtr observer_cb_group_;
  rclcpp::CallbackGroup::SharedPtr action_cb_group_;

  // Controller manager clients
  rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr switch_client_;
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr list_client_;

  // Readiness monitor subscribers & condition variable
  mutable std::mutex ready_mutex_;
  std::condition_variable ready_cv_;
  std::unordered_map<std::string, uint64_t> ready_seq_;

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr fwd_state_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr mit_jtc_state_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr mit_ctc_state_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr cart_diag_sub_;
  rclcpp::Subscription<control_msgs::msg::JointTrajectoryControllerState>::SharedPtr jtc_state_sub_;
  rclcpp::Subscription<control_msgs::msg::JointTrajectoryControllerState>::SharedPtr jtc_ctrl_state_sub_;
  rclcpp::Subscription<control_msgs::msg::JointTrajectoryControllerState>::SharedPtr ctc_ctrl_state_sub_;

  // RT observer subscriptions (ignore_local_publications = true) + replay publishers
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr fwd_cmd_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr fwd_cmd_pub_;
  std_msgs::msg::Float64MultiArray::ConstSharedPtr latest_fwd_cmd_;

  rclcpp::Subscription<openarmx_interfaces::msg::JointReference7>::SharedPtr fwd_ref_sub_;
  rclcpp::Publisher<openarmx_interfaces::msg::JointReference7>::SharedPtr fwd_ref_pub_;
  openarmx_interfaces::msg::JointReference7::ConstSharedPtr latest_fwd_ref_;

  rclcpp::Subscription<openarmx_interfaces::msg::MitFullCommand7>::SharedPtr fwd_mit_full_sub_;
  rclcpp::Publisher<openarmx_interfaces::msg::MitFullCommand7>::SharedPtr fwd_mit_full_pub_;
  openarmx_interfaces::msg::MitFullCommand7::ConstSharedPtr latest_fwd_mit_full_;

  // Standby TF2 current_pose feed while cartesian_controller is INACTIVE (breaks VR Grip deadlock)
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr standby_pose_pub_;
  rclcpp::TimerBase::SharedPtr standby_pose_timer_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr cart_pose_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr cart_pose_pub_;
  geometry_msgs::msg::PoseStamped::ConstSharedPtr latest_cart_pose_;

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cart_twist_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cart_twist_pub_;
  geometry_msgs::msg::TwistStamped::ConstSharedPtr latest_cart_twist_;

  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr cart_wrench_sub_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr cart_wrench_pub_;
  geometry_msgs::msg::WrenchStamped::ConstSharedPtr latest_cart_wrench_;

  rclcpp::Subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>::SharedPtr raw_ctc_sub_;
  rclcpp::Publisher<trajectory_msgs::msg::MultiDOFJointTrajectory>::SharedPtr raw_ctc_pub_;
  trajectory_msgs::msg::MultiDOFJointTrajectory::ConstSharedPtr latest_raw_ctc_;

  std::mutex pending_msg_mutex_;

  // Action relay servers & backend clients
  rclcpp_action::Server<JointAction>::SharedPtr joint_action_server_;
  rclcpp_action::Client<JointAction>::SharedPtr joint_action_client_;

  rclcpp_action::Server<CartAction>::SharedPtr cart_action_server_;
  rclcpp_action::Client<CartAction>::SharedPtr cart_action_client_;

  // Pending decisions map for accepted action goals (goal UUID string -> PendingGoal)
  struct PendingGoal {
    RequestDecision decision;
    double created_steady_s{0.0};
  };
  std::mutex pending_goal_mutex_;
  std::unordered_map<std::string, PendingGoal> pending_joint_goals_;
  std::unordered_map<std::string, PendingGoal> pending_cart_goals_;

  // Status publisher & timer
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  // Managed worker threads
  std::atomic<bool> shutting_down_{false};
  std::mutex workers_mutex_;
  struct WorkerSlot {
    std::thread thread;
    std::shared_ptr<std::atomic<bool>> done;
  };
  std::vector<WorkerSlot> workers_;
};

}  // namespace openarmx_controller_mux
