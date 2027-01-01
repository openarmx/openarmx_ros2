#include "openarmx_controller_mux/controller_mux_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace openarmx_controller_mux {

namespace {

struct ScopeExit {
  std::function<void()> fn;
  ~ScopeExit() {
    if (fn) {
      try {
        fn();
      } catch (...) {
      }
    }
  }
};

std::string uuid_to_string(const rclcpp_action::GoalUUID &uuid) {
  std::ostringstream oss;
  oss << std::hex << std::setfill('0');
  for (auto byte : uuid) {
    oss << std::setw(2) << static_cast<unsigned int>(byte);
  }
  return oss.str();
}

}  // namespace

double ControllerMuxNode::steady_now_s() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

ControlMode ControllerMuxNode::parse_control_mode(const std::string &mode_str) {
  if (mode_str == "mit" || mode_str == "mit_pos" || mode_str == "mit_full") {
    return ControlMode::MIT;
  }
  if (mode_str == "csp") {
    return ControlMode::CSP;
  }
  if (mode_str == "speed" || mode_str == "vel") {
    return ControlMode::SPEED;
  }
  throw std::runtime_error("Unsupported control_mode: " + mode_str);
}

std::string ControllerMuxNode::json_escape(const std::string &in) {
  std::string out;
  out.reserve(in.size() + 8);
  for (char c : in) {
    if (c == '\\') {
      out += "\\\\";
    } else if (c == '"') {
      out += "\\\"";
    } else if (c == '\n') {
      out += "\\n";
    } else if (c == '\r') {
      out += "\\r";
    } else {
      out.push_back(c);
    }
  }
  return out;
}

ControllerMuxNode::ControllerMuxNode(const rclcpp::NodeOptions &options)
    : Node("openarmx_controller_mux", options) {
  arm_ = declare_parameter<std::string>("arm", "left");
  if (arm_ != "left" && arm_ != "right") {
    throw std::runtime_error("arm parameter must be 'left' or 'right'");
  }
  const std::string mode_str = declare_parameter<std::string>("control_mode", "mit");
  control_mode_ = parse_control_mode(mode_str);
  cm_name_ = declare_parameter<std::string>("controller_manager", "controller_manager");
  base_frame_ = declare_parameter<std::string>("base_frame", "openarmx_body_link0");
  tip_frame_ = declare_parameter<std::string>("tip_frame", "openarmx_" + arm_ + "_link7_pico");

  forward_ctrl_ = declare_parameter<std::string>(
      "forward_controller", arm_ + "_forward_position_controller");
  cartesian_ctrl_ = declare_parameter<std::string>(
      "cartesian_controller", arm_ + "_cartesian_controller");
  jtc_backend_ctrl_ = declare_parameter<std::string>(
      "joint_trajectory_backend_controller",
      control_mode_ == ControlMode::CSP
          ? (arm_ + "_jtc_backend")
          : (control_mode_ == ControlMode::MIT
                 ? (arm_ + "_mit_joint_trajectory_controller")
                 : ""));
  ctc_backend_ctrl_ = declare_parameter<std::string>(
      "cartesian_trajectory_backend_controller",
      control_mode_ == ControlMode::CSP
          ? (arm_ + "_cartesian_trajectory_controller")
          : (control_mode_ == ControlMode::MIT
                 ? (arm_ + "_mit_cartesian_trajectory_controller")
                 : ""));

  const std::string initial_active = declare_parameter<std::string>(
      "initial_active_controller", forward_ctrl_);

  joint_traj_public_action_ = declare_parameter<std::string>(
      "joint_trajectory_public_action",
      control_mode_ == ControlMode::SPEED
          ? ""
          : (arm_ + "_joint_trajectory_controller/follow_joint_trajectory"));
  joint_traj_backend_action_ = declare_parameter<std::string>(
      "joint_trajectory_backend_action",
      control_mode_ == ControlMode::CSP
          ? (jtc_backend_ctrl_ + "/follow_joint_trajectory")
          : (control_mode_ == ControlMode::MIT
                 ? (arm_ + "_mit_trajectory_backend/follow_joint_trajectory")
                 : ""));

  cart_traj_public_action_ = declare_parameter<std::string>(
      "cartesian_trajectory_public_action",
      control_mode_ == ControlMode::SPEED
          ? ""
          : (arm_ + "_joint_trajectory_controller/follow_cartesian_trajectory"));
  cart_traj_backend_action_ = declare_parameter<std::string>(
      "cartesian_trajectory_backend_action",
      control_mode_ == ControlMode::CSP
          ? (arm_ + "_ctc_action_backend/follow_cartesian_trajectory")
          : (control_mode_ == ControlMode::MIT
                 ? (arm_ + "_mit_ctc_backend/follow_cartesian_trajectory")
                 : ""));

  idle_release_s_ = declare_parameter<double>("idle_release_s", 0.30);
  switch_timeout_s_ = declare_parameter<double>("switch_timeout_s", 1.0);
  pending_goal_timeout_s_ = declare_parameter<double>("pending_goal_timeout_s", 2.0);
  readiness_wait_ms_ = declare_parameter<int>("readiness_wait_ms", 40);
  enable_raw_ctc_topic_trigger_ = declare_parameter<bool>(
      "enable_raw_ctc_topic_trigger", control_mode_ == ControlMode::CSP);
  require_hardware_safety_gate_ = declare_parameter<bool>(
      "require_hardware_safety_gate", true);
  safety_alert_topic_ = declare_parameter<std::string>(
      "safety_alert_topic", "openarmx_" + arm_ + "_hardware_params/safety_alert");
  safety_alert_timeout_s_ = declare_parameter<double>("safety_alert_timeout_s", 0.8);

  if (!std::isfinite(idle_release_s_) || idle_release_s_ < 0.02 || idle_release_s_ > 10.0) {
    throw std::runtime_error("idle_release_s must be in [0.02, 10.0]");
  }
  if (!std::isfinite(switch_timeout_s_) || switch_timeout_s_ < 0.05 || switch_timeout_s_ > 10.0) {
    throw std::runtime_error("switch_timeout_s must be in [0.05, 10.0]");
  }
  if (!std::isfinite(pending_goal_timeout_s_) || pending_goal_timeout_s_ < 0.2 ||
      pending_goal_timeout_s_ > 30.0) {
    throw std::runtime_error("pending_goal_timeout_s must be in [0.2, 30.0]");
  }
  if (!std::isfinite(safety_alert_timeout_s_)) {
    safety_alert_timeout_s_ = 0.8;
  }
  safety_alert_timeout_s_ = std::clamp(safety_alert_timeout_s_, 0.2, 5.0);
  readiness_wait_ms_ = std::clamp(readiness_wait_ms_, 4, 500);

  MuxConfig cfg;
  cfg.control_mode = control_mode_;
  cfg.initial_active_controller = initial_active;
  cfg.forward_controller = forward_ctrl_;
  cfg.cartesian_controller = cartesian_ctrl_;
  cfg.joint_trajectory_controller = jtc_backend_ctrl_;
  cfg.cartesian_trajectory_controller = ctc_backend_ctrl_;
  cfg.idle_release_s = idle_release_s_;
  cfg.require_hardware_safety_gate = require_hardware_safety_gate_;
  sm_ = std::make_unique<MuxStateMachine>(cfg);

  // Separate callback groups so service responses and readiness ticks never deadlock
  service_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  monitor_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  observer_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  action_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  // Controller manager service clients
  std::string cm_prefix = cm_name_;
  if (!cm_prefix.empty() && cm_prefix.back() == '/') {
    cm_prefix.pop_back();
  }
  switch_client_ = create_client<controller_manager_msgs::srv::SwitchController>(
      cm_prefix + "/switch_controller", rmw_qos_profile_services_default, service_cb_group_);
  list_client_ = create_client<controller_manager_msgs::srv::ListControllers>(
      cm_prefix + "/list_controllers", rmw_qos_profile_services_default, service_cb_group_);

  // Readiness monitor subscriptions
  rclcpp::SubscriptionOptions monitor_opts;
  monitor_opts.callback_group = monitor_cb_group_;

  fwd_state_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      forward_ctrl_ + "/state", rclcpp::QoS(1).best_effort(),
      [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
        if (msg && !msg->data.empty() && msg->data[0] > 0.5) {
          bump_ready_seq(forward_ctrl_);
        }
      },
      monitor_opts);

  cart_diag_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      cartesian_ctrl_ + "/diagnostics", rclcpp::QoS(1).best_effort(),
      [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
        if (msg && !msg->data.empty() && msg->data[0] > 0.5) {
          bump_ready_seq(cartesian_ctrl_);
        }
      },
      monitor_opts);

  if (control_mode_ == ControlMode::MIT) {
    if (!jtc_backend_ctrl_.empty() && jtc_backend_ctrl_ != forward_ctrl_) {
      mit_jtc_state_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
          jtc_backend_ctrl_ + "/state", rclcpp::QoS(1).best_effort(),
          [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
            if (msg && !msg->data.empty() && msg->data[0] > 0.5) {
              bump_ready_seq(jtc_backend_ctrl_);
            }
          },
          monitor_opts);
    }
    if (!ctc_backend_ctrl_.empty() && ctc_backend_ctrl_ != forward_ctrl_ &&
        ctc_backend_ctrl_ != jtc_backend_ctrl_) {
      mit_ctc_state_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
          ctc_backend_ctrl_ + "/state", rclcpp::QoS(1).best_effort(),
          [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
            if (msg && !msg->data.empty() && msg->data[0] > 0.5) {
              bump_ready_seq(ctc_backend_ctrl_);
            }
          },
          monitor_opts);
    }
  } else if (control_mode_ == ControlMode::CSP) {
    if (!jtc_backend_ctrl_.empty()) {
      jtc_state_sub_ = create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
          jtc_backend_ctrl_ + "/state", rclcpp::QoS(5).best_effort(),
          [this](control_msgs::msg::JointTrajectoryControllerState::ConstSharedPtr) {
            bump_ready_seq(jtc_backend_ctrl_);
          },
          monitor_opts);
      jtc_ctrl_state_sub_ = create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
          jtc_backend_ctrl_ + "/controller_state", rclcpp::QoS(5).best_effort(),
          [this](control_msgs::msg::JointTrajectoryControllerState::ConstSharedPtr) {
            bump_ready_seq(jtc_backend_ctrl_);
          },
          monitor_opts);
    }
    if (!ctc_backend_ctrl_.empty()) {
      ctc_ctrl_state_sub_ = create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
          ctc_backend_ctrl_ + "/controller_state", rclcpp::QoS(5).best_effort(),
          [this](control_msgs::msg::JointTrajectoryControllerState::ConstSharedPtr) {
            bump_ready_seq(ctc_backend_ctrl_);
          },
          monitor_opts);
    }
  }

  // RT observer subscriptions (ignore_local_publications = true prevents replay echo;
  // BEST_EFFORT subscribers receive from BOTH BEST_EFFORT (VR, RViz Jog) and RELIABLE publishers,
  // while RELIABLE replay publishers deliver to BOTH RELIABLE (Forward) and BEST_EFFORT (Cartesian) controllers).
  rclcpp::SubscriptionOptions obs_opts;
  obs_opts.callback_group = observer_cb_group_;
  obs_opts.ignore_local_publications = true;

  const auto rt_sub_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
  const auto rt_pub_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();

  fwd_cmd_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      forward_ctrl_ + "/commands", rt_pub_qos);
  fwd_cmd_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      forward_ctrl_ + "/commands", rt_sub_qos,
      [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
        if (!msg) return;
        handle_rt_trigger(
            Channel::FORWARD_RT,
            [this, msg]() { latest_fwd_cmd_ = msg; },
            [this]() {
              if (latest_fwd_cmd_) fwd_cmd_pub_->publish(*latest_fwd_cmd_);
            },
            1);
      },
      obs_opts);

  fwd_ref_pub_ = create_publisher<openarmx_interfaces::msg::JointReference7>(
      forward_ctrl_ + "/joint_reference", rt_pub_qos);
  fwd_ref_sub_ = create_subscription<openarmx_interfaces::msg::JointReference7>(
      forward_ctrl_ + "/joint_reference", rt_sub_qos,
      [this](openarmx_interfaces::msg::JointReference7::ConstSharedPtr msg) {
        if (!msg) return;
        // In MIT mode, mit_trajectory_adapter publishes to joint_reference while
        // a trajectory action is executing; do not treat it as a competing RT trigger.
        {
          std::lock_guard<std::mutex> lock(sm_mutex_);
          if (control_mode_ == ControlMode::MIT && sm_->is_action_busy() &&
              jtc_backend_ctrl_ == forward_ctrl_) {
            return;
          }
        }
        handle_rt_trigger(
            Channel::FORWARD_RT,
            [this, msg]() { latest_fwd_ref_ = msg; },
            [this]() {
              if (latest_fwd_ref_) fwd_ref_pub_->publish(*latest_fwd_ref_);
            },
            1);
      },
      obs_opts);

  fwd_mit_full_pub_ = create_publisher<openarmx_interfaces::msg::MitFullCommand7>(
      forward_ctrl_ + "/mit_full_commands", rt_pub_qos);
  fwd_mit_full_sub_ = create_subscription<openarmx_interfaces::msg::MitFullCommand7>(
      forward_ctrl_ + "/mit_full_commands", rt_sub_qos,
      [this](openarmx_interfaces::msg::MitFullCommand7::ConstSharedPtr msg) {
        if (!msg) return;
        handle_rt_trigger(
            Channel::FORWARD_RT,
            [this, msg]() { latest_fwd_mit_full_ = msg; },
            [this]() {
              if (latest_fwd_mit_full_) fwd_mit_full_pub_->publish(*latest_fwd_mit_full_);
            },
            1);
      },
      obs_opts);

  cart_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      cartesian_ctrl_ + "/target_pose", rt_pub_qos);
  cart_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      cartesian_ctrl_ + "/target_pose", rt_sub_qos,
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
        if (!msg) return;
        handle_rt_trigger(
            Channel::CARTESIAN_RT,
            [this, msg]() { latest_cart_pose_ = msg; },
            [this]() {
              if (latest_cart_pose_) cart_pose_pub_->publish(*latest_cart_pose_);
            },
            1);
      },
      obs_opts);

  cart_twist_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
      cartesian_ctrl_ + "/target_twist", rt_pub_qos);
  cart_twist_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      cartesian_ctrl_ + "/target_twist", rt_sub_qos,
      [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr msg) {
        if (!msg) return;
        handle_rt_trigger(
            Channel::CARTESIAN_RT,
            [this, msg]() { latest_cart_twist_ = msg; },
            [this]() {
              if (latest_cart_twist_) cart_twist_pub_->publish(*latest_cart_twist_);
            },
            1);
      },
      obs_opts);

  cart_wrench_pub_ = create_publisher<geometry_msgs::msg::WrenchStamped>(
      cartesian_ctrl_ + "/target_wrench", rt_pub_qos);
  cart_wrench_sub_ = create_subscription<geometry_msgs::msg::WrenchStamped>(
      cartesian_ctrl_ + "/target_wrench", rt_sub_qos,
      [this](geometry_msgs::msg::WrenchStamped::ConstSharedPtr msg) {
        if (!msg) return;
        handle_rt_trigger(
            Channel::CARTESIAN_RT,
            [this, msg]() { latest_cart_wrench_ = msg; },
            [this]() {
              if (latest_cart_wrench_) cart_wrench_pub_->publish(*latest_cart_wrench_);
            },
            1);
      },
      obs_opts);

  if (enable_raw_ctc_topic_trigger_ && !ctc_backend_ctrl_.empty()) {
    raw_ctc_pub_ = create_publisher<trajectory_msgs::msg::MultiDOFJointTrajectory>(
        ctc_backend_ctrl_ + "/cartesian_reference", rt_pub_qos);
    raw_ctc_sub_ = create_subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>(
        ctc_backend_ctrl_ + "/cartesian_reference", rt_sub_qos,
        [this](trajectory_msgs::msg::MultiDOFJointTrajectory::ConstSharedPtr msg) {
          if (!msg) return;
          // Ignore cartesian_trajectory_action_node's own publications during an Action Goal.
          {
            std::lock_guard<std::mutex> lock(sm_mutex_);
            if (sm_->is_action_busy()) {
              return;
            }
          }
          handle_rt_trigger(
              Channel::CARTESIAN_TRAJ,
              [this, msg]() { latest_raw_ctc_ = msg; },
              [this]() {
                if (latest_raw_ctc_) raw_ctc_pub_->publish(*latest_raw_ctc_);
              },
              2);
        },
        obs_opts);
  }

  // Joint Trajectory Action Relay
  if (!joint_traj_public_action_.empty() && !joint_traj_backend_action_.empty()) {
    joint_action_client_ = rclcpp_action::create_client<JointAction>(
        this, joint_traj_backend_action_, action_cb_group_);
    joint_action_server_ = rclcpp_action::create_server<JointAction>(
        this, joint_traj_public_action_,
        [this](const rclcpp_action::GoalUUID &uuid,
               std::shared_ptr<const JointAction::Goal>) -> rclcpp_action::GoalResponse {
          RequestDecision decision;
          {
            std::lock_guard<std::mutex> lock(sm_mutex_);
            decision = sm_->request(Channel::JOINT_TRAJ, steady_now_s(), /*is_action=*/true);
          }
          if (decision.outcome == RequestOutcome::READY_DIRECT ||
              decision.outcome == RequestOutcome::NEED_SWITCH) {
            {
              std::lock_guard<std::mutex> plock(pending_goal_mutex_);
              pending_joint_goals_[uuid_to_string(uuid)] = PendingGoal{decision, steady_now_s()};
            }
            publish_status();
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
          }
          RCLCPP_WARN(get_logger(),
                      "[%s] Joint trajectory goal rejected: %s",
                      arm_.c_str(), decision.reason.c_str());
          publish_status();
          return rclcpp_action::GoalResponse::REJECT;
        },
        [](const std::shared_ptr<JointServerGoalHandle>) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<JointServerGoalHandle> &goal_handle) {
          RequestDecision decision;
          bool found = false;
          const std::string key = uuid_to_string(goal_handle->get_goal_id());
          {
            std::lock_guard<std::mutex> plock(pending_goal_mutex_);
            auto it = pending_joint_goals_.find(key);
            if (it != pending_joint_goals_.end()) {
              decision = it->second.decision;
              pending_joint_goals_.erase(it);
              found = true;
            }
          }
          if (!found) {
            RCLCPP_WARN(get_logger(),
                        "[%s] Ignoring stale joint trajectory goal %s (reservation already expired)",
                        arm_.c_str(), key.c_str());
            if (goal_handle->is_active()) {
              auto res = std::make_shared<JointAction::Result>();
              res->error_code = JointAction::Result::INVALID_GOAL;
              res->error_string = "Goal reservation expired before execution";
              goal_handle->abort(res);
            }
            return;
          }
          launch_worker([this, goal_handle, decision]() {
            execute_joint_trajectory_goal(goal_handle, decision);
          });
        },
        rcl_action_server_get_default_options(),
        action_cb_group_);
  }

  // CSP Cartesian Trajectory Action Relay (original CTC + cartesian_trajectory_action_node)
  if (!cart_traj_public_action_.empty() && !cart_traj_backend_action_.empty()) {
    cart_action_client_ = rclcpp_action::create_client<CartAction>(
        this, cart_traj_backend_action_, action_cb_group_);
    cart_action_server_ = rclcpp_action::create_server<CartAction>(
        this, cart_traj_public_action_,
        [this](const rclcpp_action::GoalUUID &uuid,
               std::shared_ptr<const CartAction::Goal>) -> rclcpp_action::GoalResponse {
          RequestDecision decision;
          {
            std::lock_guard<std::mutex> lock(sm_mutex_);
            decision = sm_->request(Channel::CARTESIAN_TRAJ, steady_now_s(), /*is_action=*/true);
          }
          if (decision.outcome == RequestOutcome::READY_DIRECT ||
              decision.outcome == RequestOutcome::NEED_SWITCH) {
            {
              std::lock_guard<std::mutex> plock(pending_goal_mutex_);
              pending_cart_goals_[uuid_to_string(uuid)] = PendingGoal{decision, steady_now_s()};
            }
            publish_status();
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
          }
          RCLCPP_WARN(get_logger(),
                      "[%s] Cartesian trajectory goal rejected: %s",
                      arm_.c_str(), decision.reason.c_str());
          publish_status();
          return rclcpp_action::GoalResponse::REJECT;
        },
        [](const std::shared_ptr<CartServerGoalHandle>) {
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](const std::shared_ptr<CartServerGoalHandle> &goal_handle) {
          RequestDecision decision;
          bool found = false;
          const std::string key = uuid_to_string(goal_handle->get_goal_id());
          {
            std::lock_guard<std::mutex> plock(pending_goal_mutex_);
            auto it = pending_cart_goals_.find(key);
            if (it != pending_cart_goals_.end()) {
              decision = it->second.decision;
              pending_cart_goals_.erase(it);
              found = true;
            }
          }
          if (!found) {
            RCLCPP_WARN(get_logger(),
                        "[%s] Ignoring stale cartesian trajectory goal %s (reservation already expired)",
                        arm_.c_str(), key.c_str());
            if (goal_handle->is_active()) {
              auto res = std::make_shared<CartAction::Result>();
              res->error_code = 1;
              res->message = "Goal reservation expired before execution";
              goal_handle->abort(res);
            }
            return;
          }
          launch_worker([this, goal_handle, decision]() {
            execute_cartesian_trajectory_goal(goal_handle, decision);
          });
        },
        rcl_action_server_get_default_options(),
        action_cb_group_);
  }

  // Hardware safety_alert gate subscription (RELIABLE + TRANSIENT_LOCAL)
  if (!safety_alert_topic_.empty()) {
    safety_alert_sub_ = create_subscription<std_msgs::msg::String>(
        safety_alert_topic_, rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::String::ConstSharedPtr msg) { handle_safety_alert(msg); },
        monitor_opts);
  }

  // Standby TF2 current_pose feed while cartesian_controller is INACTIVE or hardware paused
  if (!cartesian_ctrl_.empty() && !base_frame_.empty() && !tip_frame_.empty()) {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);
    standby_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
        cartesian_ctrl_ + "/current_pose", 10);
    standby_pose_timer_ = create_wall_timer(
        std::chrono::milliseconds(20),
        [this]() { publish_standby_pose(); },
        monitor_cb_group_);
  }

  // Status diagnostics publisher (10 Hz + on every state transition)
  status_pub_ = create_publisher<std_msgs::msg::String>(
      arm_ + "_controller_mux/status", rclcpp::QoS(1).reliable().transient_local());
  status_timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      [this]() {
        check_safety_alert_freshness();
        reap_stale_pending_goals();
        reap_finished_workers();
        publish_status();
      },
      monitor_cb_group_);

  publish_status();
  RCLCPP_INFO(
      get_logger(),
      "OpenArmX C++ ControllerMux ready [arm=%s, mode=%s, active=%s, jtc_backend=%s, "
      "ctc_backend=%s, idle=%.2fs, hw_gate=%s, safety_topic=%s]",
      arm_.c_str(), control_mode_name(control_mode_), initial_active.c_str(),
      jtc_backend_ctrl_.c_str(), ctc_backend_ctrl_.c_str(), idle_release_s_,
      require_hardware_safety_gate_ ? "required" : "optional",
      safety_alert_topic_.c_str());
}

ControllerMuxNode::~ControllerMuxNode() {
  shutting_down_.store(true, std::memory_order_release);
  ready_cv_.notify_all();
  std::vector<WorkerSlot> to_join;
  {
    std::lock_guard<std::mutex> lock(workers_mutex_);
    to_join = std::move(workers_);
  }
  for (auto &slot : to_join) {
    if (slot.thread.joinable()) {
      slot.thread.join();
    }
  }
}

uint64_t ControllerMuxNode::current_ready_seq(const std::string &ctrl_name) const {
  std::lock_guard<std::mutex> lock(ready_mutex_);
  auto it = ready_seq_.find(ctrl_name);
  return it == ready_seq_.end() ? 0 : it->second;
}

void ControllerMuxNode::bump_ready_seq(const std::string &ctrl_name) {
  {
    std::lock_guard<std::mutex> lock(ready_mutex_);
    ++ready_seq_[ctrl_name];
  }
  ready_cv_.notify_all();
}

bool ControllerMuxNode::wait_controller_ready(const std::string &ctrl_name,
                                              uint64_t before_seq,
                                              int required_ticks) {
  if (required_ticks <= 0) {
    return true;
  }
  const uint64_t target_seq = before_seq + static_cast<uint64_t>(required_ticks);
  std::unique_lock<std::mutex> lock(ready_mutex_);
  return ready_cv_.wait_for(
      lock, std::chrono::milliseconds(readiness_wait_ms_),
      [this, &ctrl_name, target_seq]() {
        if (shutting_down_.load(std::memory_order_acquire)) {
          return true;
        }
        auto it = ready_seq_.find(ctrl_name);
        return it != ready_seq_.end() && it->second >= target_seq;
      });
}

bool ControllerMuxNode::query_managed_active_controllers(
    const std::string &target_ctrl,
    std::vector<std::string> &active_others_out,
    bool &target_already_active_out) {
  active_others_out.clear();
  target_already_active_out = false;
  if (!list_client_ || !list_client_->wait_for_service(std::chrono::milliseconds(200))) {
    return false;
  }
  auto req = std::make_shared<controller_manager_msgs::srv::ListControllers::Request>();
  auto future = list_client_->async_send_request(req);
  if (future.wait_for(std::chrono::milliseconds(1000)) != std::future_status::ready) {
    return false;
  }
  const auto resp = future.get();
  if (!resp) {
    return false;
  }
  auto is_managed = [this](const std::string &name) {
    return !name.empty() &&
           (name == forward_ctrl_ || name == cartesian_ctrl_ ||
            name == jtc_backend_ctrl_ || name == ctc_backend_ctrl_);
  };
  for (const auto &ctrl : resp->controller) {
    if (ctrl.state != "active" || !is_managed(ctrl.name)) {
      continue;
    }
    if (ctrl.name == target_ctrl) {
      target_already_active_out = true;
    } else {
      active_others_out.push_back(ctrl.name);
    }
  }
  return true;
}

bool ControllerMuxNode::is_gate_open_at_epoch(uint64_t expected_gate_epoch) const {
  std::lock_guard<std::mutex> lock(sm_mutex_);
  return sm_->is_hardware_open() && sm_->gate_epoch() == expected_gate_epoch;
}

void ControllerMuxNode::clear_pending_rt_buffers() {
  std::lock_guard<std::mutex> lock(pending_msg_mutex_);
  latest_fwd_cmd_.reset();
  latest_fwd_ref_.reset();
  latest_fwd_mit_full_.reset();
  latest_cart_pose_.reset();
  latest_cart_twist_.reset();
  latest_cart_wrench_.reset();
  latest_raw_ctc_.reset();
}

void ControllerMuxNode::cancel_active_backend_actions() {
  JointClientGoalHandle::SharedPtr j_goal;
  CartClientGoalHandle::SharedPtr c_goal;
  {
    std::lock_guard<std::mutex> lock(active_action_mutex_);
    j_goal = active_joint_backend_goal_;
    c_goal = active_cart_backend_goal_;
  }
  if (j_goal && joint_action_client_) {
    try {
      (void)joint_action_client_->async_cancel_goal(j_goal);
    } catch (...) {
    }
  }
  if (c_goal && cart_action_client_) {
    try {
      (void)cart_action_client_->async_cancel_goal(c_goal);
    } catch (...) {
    }
  }
  {
    std::lock_guard<std::mutex> plock(pending_goal_mutex_);
    pending_joint_goals_.clear();
    pending_cart_goals_.clear();
  }
}

void ControllerMuxNode::handle_hardware_blocked(HardwareGateState state,
                                                const std::string &reason) {
  bool changed = false;
  {
    std::lock_guard<std::mutex> lock(sm_mutex_);
    changed = sm_->on_hardware_blocked(state, reason);
  }
  clear_pending_rt_buffers();
  cancel_active_backend_actions();
  ready_cv_.notify_all();
  if (changed) {
    RCLCPP_WARN(get_logger(),
                "[%s] ControllerMux gate -> %s (%s); cleared cached active controller and pending inputs",
                arm_.c_str(), hardware_gate_name(state), reason.c_str());
    publish_status();
  }
}

void ControllerMuxNode::handle_safety_alert(const std_msgs::msg::String::ConstSharedPtr &msg) {
  if (!msg) {
    return;
  }
  const double now_s = steady_now_s();
  last_safety_msg_steady_s_.store(now_s, std::memory_order_release);
  safety_msg_received_.store(true, std::memory_order_release);

  const std::string &data = msg->data;
  const bool is_rearming = (data.find("rearm=IN_PROGRESS") != std::string::npos);

  if (data.rfind("MOTION_PAUSED", 0) == 0 || data.rfind("FAULT_LATCHED", 0) == 0 ||
      data.rfind("MOTOR_HEALTH_FAULT", 0) == 0) {
    handle_hardware_blocked(
        is_rearming ? HardwareGateState::REARMING : HardwareGateState::PAUSED, data);
    return;
  }

  if (data.rfind("OK", 0) == 0) {
    if (is_rearming) {
      handle_hardware_blocked(HardwareGateState::REARMING, "hardware rearm in progress");
      return;
    }
    bool need_resync = false;
    uint64_t epoch = 0;
    {
      std::lock_guard<std::mutex> lock(sm_mutex_);
      need_resync = sm_->on_hardware_ok();
      epoch = sm_->gate_epoch();
    }
    if (need_resync) {
      clear_pending_rt_buffers();
      publish_status();
      trigger_post_unlock_resync(epoch);
    }
    return;
  }

  // Unrecognized alert state on a gated system -> fail closed.
  if (require_hardware_safety_gate_) {
    handle_hardware_blocked(HardwareGateState::UNKNOWN, "unrecognized safety_alert: " + data);
  }
}

void ControllerMuxNode::check_safety_alert_freshness() {
  if (require_hardware_safety_gate_) {
    const double now_s = steady_now_s();
    const bool got_any = safety_msg_received_.load(std::memory_order_acquire);
    const double last_s = last_safety_msg_steady_s_.load(std::memory_order_acquire);
    if (!got_any || (now_s - last_s) > safety_alert_timeout_s_) {
      handle_hardware_blocked(
          HardwareGateState::UNKNOWN,
          got_any ? "hardware safety_alert stream stale" : "waiting for hardware safety_alert");
      return;
    }
  }

  // Retry post-unlock resync (or desync recovery) whenever we are awaiting controller verification.
  bool should_retry_resync = false;
  uint64_t epoch = 0;
  {
    std::lock_guard<std::mutex> lock(sm_mutex_);
    if (sm_->hw_gate() == HardwareGateState::NEEDS_RESYNC) {
      should_retry_resync = true;
      epoch = sm_->gate_epoch();
    }
  }
  if (should_retry_resync) {
    trigger_post_unlock_resync(epoch);
  }
}

void ControllerMuxNode::trigger_post_unlock_resync(uint64_t expected_gate_epoch) {
  bool expected = false;
  if (!resync_in_flight_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
    return;
  }
  launch_worker([this, expected_gate_epoch]() {
    ScopeExit clear_flag{[this]() {
      resync_in_flight_.store(false, std::memory_order_release);
    }};

    std::vector<std::string> active_managed;
    bool dummy = false;
    if (!query_managed_active_controllers("", active_managed, dummy)) {
      return;
    }

    if (active_managed.size() > 1) {
      std::string list;
      for (const auto &n : active_managed) {
        if (!list.empty()) list += ", ";
        list += n;
      }
      RCLCPP_ERROR(get_logger(),
                   "[%s] Post-unlock resync detected conflicting active controllers [%s]; gate remains blocked",
                   arm_.c_str(), list.c_str());
      return;
    }

    const std::string verified = active_managed.empty() ? std::string{} : active_managed[0];
    bool opened = false;
    {
      std::lock_guard<std::mutex> lock(sm_mutex_);
      opened = sm_->complete_resync_open(verified, expected_gate_epoch);
    }
    if (opened) {
      clear_pending_rt_buffers();
      RCLCPP_INFO(get_logger(),
                  "[%s] ControllerMux gate -> OPEN after post-unlock resync (verified active='%s'); "
                  "awaiting fresh operator input",
                  arm_.c_str(), verified.empty() ? "none" : verified.c_str());
      publish_status();
    }
  });
}

bool ControllerMuxNode::execute_switch(const std::string &deactivate_ctrl,
                                       const std::string &activate_ctrl,
                                       int required_ready_ticks,
                                       uint64_t expected_gate_epoch,
                                       double &elapsed_ms_out,
                                       std::string &error_out) {
  const auto t0 = std::chrono::steady_clock::now();
  if (!is_gate_open_at_epoch(expected_gate_epoch)) {
    error_out = "hardware gate blocked before switch";
    return false;
  }
  if (!switch_client_->wait_for_service(std::chrono::milliseconds(200))) {
    error_out = "controller_manager/switch_controller service unavailable";
    return false;
  }

  const uint64_t before_seq = current_ready_seq(activate_ctrl);

  auto send_switch = [this](const std::vector<std::string> &deact,
                            const std::vector<std::string> &act,
                            bool &timed_out) -> bool {
    timed_out = false;
    auto req = std::make_shared<controller_manager_msgs::srv::SwitchController::Request>();
    req->deactivate_controllers = deact;
    req->activate_controllers = act;
    req->strictness = controller_manager_msgs::srv::SwitchController::Request::STRICT;
    req->activate_asap = true;
    const int32_t sec = static_cast<int32_t>(switch_timeout_s_);
    const uint32_t nsec = static_cast<uint32_t>((switch_timeout_s_ - sec) * 1e9);
    req->timeout.sec = sec;
    req->timeout.nanosec = nsec;

    auto future = switch_client_->async_send_request(req);
    const auto wait_status = future.wait_for(
        std::chrono::milliseconds(static_cast<int>(switch_timeout_s_ * 1000.0)));
    if (wait_status != std::future_status::ready) {
      timed_out = true;
      return false;
    }
    const auto resp = future.get();
    return resp && resp->ok;
  };

  std::vector<std::string> initial_deact;
  if (!deactivate_ctrl.empty() && deactivate_ctrl != activate_ctrl) {
    initial_deact.push_back(deactivate_ctrl);
  }
  bool timed_out = false;
  bool switched = send_switch(initial_deact, {activate_ctrl}, timed_out);
  if (timed_out) {
    error_out = "switch_controllers timed out";
    return false;
  }
  if (!is_gate_open_at_epoch(expected_gate_epoch)) {
    error_out = "hardware gate blocked during switch";
    return false;
  }

  // Safe desync handling: ONLY resync if hardware gate is still OPEN and a real
  // managed controller is currently active (e.g. external manual CLI mode change).
  // NEVER activate a controller when all managed controllers were externally
  // deactivated ([none]), as that indicates hardware fault-pause deactivation!
  if (!switched) {
    std::vector<std::string> actual_others;
    bool target_already_active = false;
    if (query_managed_active_controllers(activate_ctrl, actual_others, target_already_active)) {
      if (!is_gate_open_at_epoch(expected_gate_epoch)) {
        error_out = "hardware gate blocked during desync inspection";
        return false;
      }
      if (target_already_active && actual_others.empty()) {
        RCLCPP_WARN(
            get_logger(),
            "[%s] ControllerMux resynced with controller_manager: '%s' is already active "
            "(cached '%s' was already inactive)",
            arm_.c_str(), activate_ctrl.c_str(), deactivate_ctrl.c_str());
        switched = true;
      } else if (!actual_others.empty()) {
        std::vector<std::string> retry_act;
        if (!target_already_active) {
          retry_act.push_back(activate_ctrl);
        }
        bool retry_timed_out = false;
        switched = send_switch(actual_others, retry_act, retry_timed_out);
        if (retry_timed_out) {
          error_out = "switch_controllers resync retry timed out";
          return false;
        }
        if (switched) {
          std::string others_str;
          for (const auto &n : actual_others) {
            if (!others_str.empty()) others_str += ", ";
            others_str += n;
          }
          RCLCPP_WARN(
              get_logger(),
              "[%s] ControllerMux resynced after external mode drift (cached '%s', actual active=[%s]) -> '%s'",
              arm_.c_str(), deactivate_ctrl.c_str(), others_str.c_str(), activate_ctrl.c_str());
        }
      } else {
        // actual_others.empty() && !target_already_active -> all arm controllers are inactive!
        // Refuse blind reactivation: require explicit hardware-state resync first.
        {
          std::lock_guard<std::mutex> lock(sm_mutex_);
          sm_->mark_needs_resync("unexpectedly zero active arm controllers during switch");
        }
        RCLCPP_ERROR(
            get_logger(),
            "[%s] Refusing switch to '%s': all managed controllers are inactive (cached '%s'); "
            "suspected hardware pause or external deactivation",
            arm_.c_str(), activate_ctrl.c_str(), deactivate_ctrl.c_str());
        error_out = "all managed controllers inactive; refused blind activation";
        return false;
      }
    }
  }

  if (!switched) {
    error_out = "switch_controllers returned ok=false (" + deactivate_ctrl +
                " -> " + activate_ctrl + ")";
    return false;
  }

  if (!is_gate_open_at_epoch(expected_gate_epoch)) {
    error_out = "hardware gate closed immediately after switch";
    return false;
  }

  // Wait for 1-2 fresh RT ticks so state/diagnostics/last_commanded_state_ are populated.
  if (!wait_controller_ready(activate_ctrl, before_seq, required_ready_ticks)) {
    if (!is_gate_open_at_epoch(expected_gate_epoch)) {
      error_out = "hardware gate closed while waiting for controller readiness";
      return false;
    }
    // Verify the controller is genuinely active and exclusive instead of blindly continuing.
    std::vector<std::string> actual_others;
    bool target_active = false;
    if (!query_managed_active_controllers(activate_ctrl, actual_others, target_active) ||
        !target_active || !actual_others.empty()) {
      error_out = "controller readiness check failed and target is not exclusively active";
      return false;
    }
  }

  if (!is_gate_open_at_epoch(expected_gate_epoch)) {
    error_out = "hardware gate closed before switch completion";
    return false;
  }

  const auto t1 = std::chrono::steady_clock::now();
  elapsed_ms_out = std::chrono::duration<double, std::milli>(t1 - t0).count();
  return true;
}

void ControllerMuxNode::launch_worker(std::function<void()> task) {
  if (shutting_down_.load(std::memory_order_acquire)) {
    return;
  }
  reap_finished_workers();
  auto done = std::make_shared<std::atomic<bool>>(false);
  std::thread t([fn = std::move(task), done]() {
    try {
      fn();
    } catch (...) {
    }
    done->store(true, std::memory_order_release);
  });
  std::lock_guard<std::mutex> lock(workers_mutex_);
  workers_.push_back({std::move(t), std::move(done)});
}

void ControllerMuxNode::reap_finished_workers() {
  std::vector<WorkerSlot> finished;
  {
    std::lock_guard<std::mutex> lock(workers_mutex_);
    auto it = workers_.begin();
    while (it != workers_.end()) {
      if (it->done->load(std::memory_order_acquire)) {
        finished.push_back(std::move(*it));
        it = workers_.erase(it);
      } else {
        ++it;
      }
    }
  }
  for (auto &slot : finished) {
    if (slot.thread.joinable()) {
      slot.thread.join();
    }
  }
}

void ControllerMuxNode::reap_stale_pending_goals() {
  const double now_s = steady_now_s();
  struct StalePending {
    Channel ch;
    std::string goal_id;
    double age_s;
  };
  std::vector<StalePending> expired;
  {
    std::lock_guard<std::mutex> plock(pending_goal_mutex_);
    for (auto it = pending_joint_goals_.begin(); it != pending_joint_goals_.end(); ) {
      const double age_s = now_s - it->second.created_steady_s;
      if (age_s >= pending_goal_timeout_s_) {
        expired.push_back({Channel::JOINT_TRAJ, it->first, age_s});
        it = pending_joint_goals_.erase(it);
      } else {
        ++it;
      }
    }
    for (auto it = pending_cart_goals_.begin(); it != pending_cart_goals_.end(); ) {
      const double age_s = now_s - it->second.created_steady_s;
      if (age_s >= pending_goal_timeout_s_) {
        expired.push_back({Channel::CARTESIAN_TRAJ, it->first, age_s});
        it = pending_cart_goals_.erase(it);
      } else {
        ++it;
      }
    }
  }
  if (expired.empty()) {
    return;
  }
  bool any_released = false;
  for (const auto &item : expired) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "pending " << channel_name(item.ch)
        << " goal never entered execution (timed out after "
        << pending_goal_timeout_s_ << "s)";
    const std::string reason = oss.str();
    bool released = false;
    {
      std::lock_guard<std::mutex> lock(sm_mutex_);
      released = sm_->abort_pending_action(item.ch, reason);
    }
    if (released) {
      any_released = true;
    }
    RCLCPP_WARN(
        get_logger(),
        "[%s] Reaped stale pending %s goal %s (age=%.2fs, timeout=%.2fs, released=%s)",
        arm_.c_str(), channel_name(item.ch), item.goal_id.c_str(),
        item.age_s, pending_goal_timeout_s_, released ? "true" : "false");
  }
  if (any_released) {
    publish_status();
  }
}

void ControllerMuxNode::handle_rt_trigger(Channel ch,
                                          std::function<void()> store_latest,
                                          std::function<void()> replay_latest,
                                          int required_ready_ticks) {
  RequestDecision decision;
  {
    std::lock_guard<std::mutex> lock(sm_mutex_);
    decision = sm_->request(ch, steady_now_s(), /*is_action=*/false);
  }

  if (decision.outcome == RequestOutcome::READY_DIRECT) {
    // Steady-state fast path: message went directly to the active original plugin (0 us proxy)
    return;
  }

  if (decision.outcome == RequestOutcome::ALREADY_SWITCHING_SAME) {
    // Freshen pending replay buffer so the post-switch replay delivers the latest command
    std::lock_guard<std::mutex> mlock(pending_msg_mutex_);
    store_latest();
    return;
  }

  if (decision.outcome == RequestOutcome::NEED_SWITCH) {
    {
      std::lock_guard<std::mutex> mlock(pending_msg_mutex_);
      store_latest();
    }
    publish_status();
    launch_worker([this, ch, decision, replay_latest = std::move(replay_latest),
                   required_ready_ticks]() {
      double elapsed_ms = 0.0;
      std::string err;
      const bool ok = execute_switch(
          decision.deactivate_controller, decision.activate_controller,
          required_ready_ticks, decision.gate_epoch, elapsed_ms, err);
      if (ok) {
        bool accepted = false;
        {
          std::lock_guard<std::mutex> lock(sm_mutex_);
          accepted = sm_->complete_switch_success(
              decision.activate_controller, steady_now_s(), elapsed_ms, decision.gate_epoch);
        }
        if (accepted) {
          RCLCPP_INFO(get_logger(),
                      "[%s] Switched %s -> %s (channel=%s, %.2f ms)",
                      arm_.c_str(), decision.deactivate_controller.c_str(),
                      decision.activate_controller.c_str(), channel_name(ch), elapsed_ms);
          // Replay cached trigger message once only while gate remains open at same epoch.
          if (is_gate_open_at_epoch(decision.gate_epoch)) {
            std::lock_guard<std::mutex> mlock(pending_msg_mutex_);
            replay_latest();
          }
        } else {
          clear_pending_rt_buffers();
          RCLCPP_WARN(get_logger(),
                      "[%s] Discarded late switch completion -> %s after hardware gate change",
                      arm_.c_str(), decision.activate_controller.c_str());
        }
      } else {
        {
          std::lock_guard<std::mutex> lock(sm_mutex_);
          sm_->complete_switch_failure(err, decision.gate_epoch);
        }
        clear_pending_rt_buffers();
        RCLCPP_ERROR(get_logger(), "[%s] Auto-switch failed: %s", arm_.c_str(), err.c_str());
      }
      publish_status();
    });
    return;
  }

  if (decision.outcome == RequestOutcome::REJECT_HARDWARE_BLOCKED) {
    clear_pending_rt_buffers();
  }

  // REJECT_BUSY, REJECT_UNSUPPORTED, or REJECT_HARDWARE_BLOCKED
  RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "[%s] Ignored %s trigger: %s",
      arm_.c_str(), channel_name(ch), decision.reason.c_str());
  publish_status();
}

void ControllerMuxNode::execute_joint_trajectory_goal(
    const std::shared_ptr<JointServerGoalHandle> &server_goal,
    RequestDecision initial_decision) {
  ScopeExit release_guard{[this]() {
    {
      std::lock_guard<std::mutex> lock(sm_mutex_);
      sm_->release_action(Channel::JOINT_TRAJ);
    }
    publish_status();
  }};

  auto abort_with = [&](int32_t code, const std::string &msg) {
    if (!server_goal->is_active()) {
      return;
    }
    auto res = std::make_shared<JointAction::Result>();
    res->error_code = code;
    res->error_string = msg;
    if (server_goal->is_canceling()) {
      server_goal->canceled(res);
    } else {
      server_goal->abort(res);
    }
  };

  if (!is_gate_open_at_epoch(initial_decision.gate_epoch)) {
    abort_with(JointAction::Result::INVALID_GOAL, "Hardware safety gate blocked before trajectory dispatch");
    return;
  }

  if (initial_decision.outcome == RequestOutcome::NEED_SWITCH) {
    double elapsed_ms = 0.0;
    std::string err;
    // Wait 2 ticks for MIT ForwardController so mit_trajectory_adapter's executor_fresh() is guaranteed
    const int req_ticks = (control_mode_ == ControlMode::MIT) ? 2 : 1;
    const bool ok = execute_switch(
        initial_decision.deactivate_controller, initial_decision.activate_controller,
        req_ticks, initial_decision.gate_epoch, elapsed_ms, err);
    if (!ok) {
      {
        std::lock_guard<std::mutex> lock(sm_mutex_);
        sm_->complete_switch_failure(err, initial_decision.gate_epoch);
      }
      RCLCPP_ERROR(get_logger(), "[%s] Switch before joint trajectory failed: %s",
                   arm_.c_str(), err.c_str());
      abort_with(JointAction::Result::INVALID_GOAL, "Controller switch failed: " + err);
      return;
    }
    bool accepted = false;
    {
      std::lock_guard<std::mutex> lock(sm_mutex_);
      accepted = sm_->complete_switch_success(
          initial_decision.activate_controller, steady_now_s(), elapsed_ms,
          initial_decision.gate_epoch);
    }
    if (!accepted) {
      abort_with(JointAction::Result::INVALID_GOAL, "Hardware gate blocked during switch");
      return;
    }
    RCLCPP_INFO(get_logger(),
                "[%s] Switched %s -> %s for joint_trajectory (%.2f ms)",
                arm_.c_str(), initial_decision.deactivate_controller.c_str(),
                initial_decision.activate_controller.c_str(), elapsed_ms);
    publish_status();
  }

  if (server_goal->is_canceling() || !is_gate_open_at_epoch(initial_decision.gate_epoch)) {
    abort_with(JointAction::Result::INVALID_GOAL, "Canceled or hardware paused before dispatch");
    return;
  }

  if (!joint_action_client_->wait_for_action_server(std::chrono::milliseconds(1000))) {
    abort_with(JointAction::Result::INVALID_GOAL,
               "Backend joint trajectory action server unavailable: " + joint_traj_backend_action_);
    return;
  }

  rclcpp_action::Client<JointAction>::SendGoalOptions send_opts;
  send_opts.feedback_callback =
      [server_goal](JointClientGoalHandle::SharedPtr,
                    const std::shared_ptr<const JointAction::Feedback> feedback) {
        if (feedback && server_goal->is_active()) {
          auto fb = std::make_shared<JointAction::Feedback>(*feedback);
          server_goal->publish_feedback(fb);
        }
      };

  auto goal_future = joint_action_client_->async_send_goal(*server_goal->get_goal(), send_opts);
  if (goal_future.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {
    abort_with(JointAction::Result::INVALID_GOAL, "Backend joint trajectory goal response timeout");
    return;
  }

  auto backend_goal = goal_future.get();
  if (!backend_goal) {
    abort_with(JointAction::Result::INVALID_GOAL, "Backend joint trajectory server rejected goal");
    return;
  }

  {
    std::lock_guard<std::mutex> lock(active_action_mutex_);
    active_joint_backend_goal_ = backend_goal;
  }
  ScopeExit clear_backend_goal{[this, backend_goal]() {
    std::lock_guard<std::mutex> lock(active_action_mutex_);
    if (active_joint_backend_goal_ == backend_goal) {
      active_joint_backend_goal_.reset();
    }
  }};

  auto result_future = joint_action_client_->async_get_result(backend_goal);
  bool cancel_sent = false;
  while (rclcpp::ok() && !shutting_down_.load(std::memory_order_acquire)) {
    if (result_future.wait_for(std::chrono::milliseconds(10)) == std::future_status::ready) {
      break;
    }
    const bool gate_broken = !is_gate_open_at_epoch(initial_decision.gate_epoch);
    if ((server_goal->is_canceling() || gate_broken) && !cancel_sent) {
      cancel_sent = true;
      (void)joint_action_client_->async_cancel_goal(backend_goal);
    }
  }

  if (result_future.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready) {
    abort_with(JointAction::Result::INVALID_GOAL, "Mux shutdown while waiting for joint trajectory");
    return;
  }

  const auto wrapped = result_future.get();
  auto res = wrapped.result ? wrapped.result : std::make_shared<JointAction::Result>();
  if (server_goal->is_active()) {
    if (server_goal->is_canceling()) {
      server_goal->canceled(res);
    } else if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) {
      server_goal->succeed(res);
    } else {
      server_goal->abort(res);
    }
  }
}

void ControllerMuxNode::execute_cartesian_trajectory_goal(
    const std::shared_ptr<CartServerGoalHandle> &server_goal,
    RequestDecision initial_decision) {
  ScopeExit release_guard{[this]() {
    {
      std::lock_guard<std::mutex> lock(sm_mutex_);
      sm_->release_action(Channel::CARTESIAN_TRAJ);
    }
    publish_status();
  }};

  auto abort_with = [&](int32_t code, const std::string &msg) {
    if (!server_goal->is_active()) {
      return;
    }
    auto res = std::make_shared<CartAction::Result>();
    res->error_code = code;
    res->message = msg;
    if (server_goal->is_canceling()) {
      server_goal->canceled(res);
    } else {
      server_goal->abort(res);
    }
  };

  if (!is_gate_open_at_epoch(initial_decision.gate_epoch)) {
    abort_with(1, "Hardware safety gate blocked before cartesian trajectory dispatch");
    return;
  }

  if (initial_decision.outcome == RequestOutcome::NEED_SWITCH) {
    double elapsed_ms = 0.0;
    std::string err;
    // Wait 2 controller_state ticks so CartesianTrajectoryController's last_commanded_state_ is finite
    const bool ok = execute_switch(
        initial_decision.deactivate_controller, initial_decision.activate_controller,
        2, initial_decision.gate_epoch, elapsed_ms, err);
    if (!ok) {
      {
        std::lock_guard<std::mutex> lock(sm_mutex_);
        sm_->complete_switch_failure(err, initial_decision.gate_epoch);
      }
      RCLCPP_ERROR(get_logger(), "[%s] Switch before cartesian trajectory failed: %s",
                   arm_.c_str(), err.c_str());
      abort_with(1, "Controller switch failed: " + err);
      return;
    }
    bool accepted = false;
    {
      std::lock_guard<std::mutex> lock(sm_mutex_);
      accepted = sm_->complete_switch_success(
          initial_decision.activate_controller, steady_now_s(), elapsed_ms,
          initial_decision.gate_epoch);
    }
    if (!accepted) {
      abort_with(1, "Hardware gate blocked during switch");
      return;
    }
    RCLCPP_INFO(get_logger(),
                "[%s] Switched %s -> %s for cartesian_trajectory (%.2f ms)",
                arm_.c_str(), initial_decision.deactivate_controller.c_str(),
                initial_decision.activate_controller.c_str(), elapsed_ms);
    publish_status();
  }

  if (server_goal->is_canceling() || !is_gate_open_at_epoch(initial_decision.gate_epoch)) {
    abort_with(1, "Canceled or hardware paused before dispatch");
    return;
  }

  if (!cart_action_client_->wait_for_action_server(std::chrono::milliseconds(1000))) {
    abort_with(2, "Backend cartesian trajectory action server unavailable: " +
                      cart_traj_backend_action_);
    return;
  }

  rclcpp_action::Client<CartAction>::SendGoalOptions send_opts;
  send_opts.feedback_callback =
      [server_goal](CartClientGoalHandle::SharedPtr,
                    const std::shared_ptr<const CartAction::Feedback> feedback) {
        if (feedback && server_goal->is_active()) {
          auto fb = std::make_shared<CartAction::Feedback>(*feedback);
          server_goal->publish_feedback(fb);
        }
      };

  auto goal_future = cart_action_client_->async_send_goal(*server_goal->get_goal(), send_opts);
  if (goal_future.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {
    abort_with(2, "Backend cartesian trajectory goal response timeout");
    return;
  }

  auto backend_goal = goal_future.get();
  if (!backend_goal) {
    abort_with(2, "Backend cartesian trajectory server rejected goal");
    return;
  }

  {
    std::lock_guard<std::mutex> lock(active_action_mutex_);
    active_cart_backend_goal_ = backend_goal;
  }
  ScopeExit clear_backend_goal{[this, backend_goal]() {
    std::lock_guard<std::mutex> lock(active_action_mutex_);
    if (active_cart_backend_goal_ == backend_goal) {
      active_cart_backend_goal_.reset();
    }
  }};

  auto result_future = cart_action_client_->async_get_result(backend_goal);
  bool cancel_sent = false;
  while (rclcpp::ok() && !shutting_down_.load(std::memory_order_acquire)) {
    if (result_future.wait_for(std::chrono::milliseconds(10)) == std::future_status::ready) {
      break;
    }
    const bool gate_broken = !is_gate_open_at_epoch(initial_decision.gate_epoch);
    if ((server_goal->is_canceling() || gate_broken) && !cancel_sent) {
      cancel_sent = true;
      (void)cart_action_client_->async_cancel_goal(backend_goal);
    }
  }

  if (result_future.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready) {
    abort_with(2, "Mux shutdown while waiting for cartesian trajectory");
    return;
  }

  const auto wrapped = result_future.get();
  auto res = wrapped.result ? wrapped.result : std::make_shared<CartAction::Result>();
  if (server_goal->is_active()) {
    if (server_goal->is_canceling()) {
      server_goal->canceled(res);
    } else if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) {
      server_goal->succeed(res);
    } else {
      server_goal->abort(res);
    }
  }
}

void ControllerMuxNode::publish_standby_pose() {
  if (!standby_pose_pub_ || !tf_buffer_ || shutting_down_.load(std::memory_order_acquire)) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(sm_mutex_);
    // Only suppress standby TF2 pose when hardware is OPEN and cartesian_controller
    // is verified active (or switching). During pause/rearm/resync, keep publishing
    // measured current_pose so VR/RViz never stall waiting for current_pose.
    if (sm_->is_hardware_open() &&
        (sm_->active_controller() == cartesian_ctrl_ || sm_->is_switching())) {
      return;
    }
  }
  try {
    const auto tf = tf_buffer_->lookupTransform(base_frame_, tip_frame_, tf2::TimePointZero);
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = now();
    pose.header.frame_id = base_frame_;
    pose.pose.position.x = tf.transform.translation.x;
    pose.pose.position.y = tf.transform.translation.y;
    pose.pose.position.z = tf.transform.translation.z;
    pose.pose.orientation = tf.transform.rotation;
    standby_pose_pub_->publish(pose);
  } catch (const tf2::TransformException &) {
    // TF not yet available during early boot; retry on next 20 ms tick
  }
}

void ControllerMuxNode::publish_status() {
  if (!status_pub_) {
    return;
  }
  MuxSnapshot snap;
  {
    std::lock_guard<std::mutex> lock(sm_mutex_);
    snap = sm_->snapshot(steady_now_s());
  }
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2)
      << "{\"arm\":\"" << json_escape(arm_) << "\""
      << ",\"control_mode\":\"" << control_mode_name(snap.control_mode) << "\""
      << ",\"hw_gate\":\"" << hardware_gate_name(snap.hw_gate) << "\""
      << ",\"gate_epoch\":" << snap.gate_epoch
      << ",\"hw_block_reason\":\"" << json_escape(snap.hw_block_reason) << "\""
      << ",\"active_controller\":\"" << json_escape(snap.active_controller) << "\""
      << ",\"owner_channel\":\"" << channel_name(snap.owner_channel) << "\""
      << ",\"busy\":" << (snap.busy ? "true" : "false")
      << ",\"action_busy\":" << (snap.action_busy ? "true" : "false")
      << ",\"switching\":" << (snap.switching ? "true" : "false")
      << ",\"switch_count\":" << snap.switch_count
      << ",\"last_switch_ms\":" << snap.last_switch_ms
      << ",\"max_switch_ms\":" << snap.max_switch_ms
      << ",\"rejected_count\":" << snap.rejected_count
      << ",\"last_reject_reason\":\"" << json_escape(snap.last_reject_reason) << "\""
      << "}";
  std_msgs::msg::String msg;
  msg.data = oss.str();
  status_pub_->publish(msg);
}

}  // namespace openarmx_controller_mux
