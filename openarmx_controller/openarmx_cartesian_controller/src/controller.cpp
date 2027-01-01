#include "openarmx_cartesian_controller/controller.hpp"

#include <algorithm>
#include <chrono>
#include <limits>
#include <pluginlib/class_list_macros.hpp>
#include <set>
#include <stdexcept>

namespace openarmx_cartesian_controller {

using CB = controller_interface::CallbackReturn;

namespace {

inline double steady_now_s() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

}  // namespace

SolverType OpenArmXCartesianController::parse_solver_type(const std::string &name) {
  if (name == "dls") return SolverType::DLS;
  if (name == "qp") return SolverType::QP;
  if (name == "fd") return SolverType::FD;
  throw std::runtime_error("solver_type must be 'dls', 'qp', or 'fd' (got: " + name + ")");
}

ResponseMode OpenArmXCartesianController::parse_response_mode(const std::string &name) {
  if (name == "precision") return ResponseMode::PRECISION;
  if (name == "fast") return ResponseMode::FAST;
  throw std::runtime_error("response_mode must be 'precision' or 'fast' (got: " + name + ")");
}

NonconvergedPolicy OpenArmXCartesianController::parse_nonconverged_policy(
    const std::string &name) {
  if (name == "best_effort") return NonconvergedPolicy::BEST_EFFORT;
  if (name == "hold_last") return NonconvergedPolicy::HOLD_LAST;
  if (name == "strict") return NonconvergedPolicy::STRICT;
  throw std::runtime_error(
      "nonconverged_policy must be 'best_effort', 'hold_last', or 'strict' (got: " + name + ")");
}

CB OpenArmXCartesianController::on_init() {
  try {
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<std::string>("control_mode", "mit");
    auto_declare<std::string>("robot_description", "");
    auto_declare<std::string>("base_frame", "openarmx_body_link0");
    auto_declare<std::string>("tip_frame", "openarmx_left_link7_pico");
    auto_declare<std::string>("solver_type", "qp");
    auto_declare<std::string>("response_mode", "precision");
    auto_declare<std::string>("nonconverged_policy", "best_effort");
    auto_declare<int>("max_fallback_cycles", 8);
    auto_declare<bool>("torque_guard_enable", false);

    // MIT / RNEA / Closed-loop tracking compensation / Speed
    auto_declare<bool>("rnea_enable", true);
    auto_declare<bool>("rnea_acceleration_enable", true);
    auto_declare<double>("feedforward_scale", 0.8);
    auto_declare<bool>("feedforward_effort_limit_enable", true);
    auto_declare<bool>("feedforward_slew_rate_enable", true);
    auto_declare<std::vector<double>>("feedforward_effort_limit", {20, 20, 7, 7, 2, 2, 2});
    auto_declare<std::vector<double>>("feedforward_slew_rate", {8, 8, 4, 4, 2, 2, 2});
    auto_declare<std::vector<double>>("gravity", {0.0, 0.0, -9.81});
    auto_declare<bool>("mit_tracking_comp_enable", true);
    auto_declare<std::vector<double>>("tracking_kp", {280, 280, 180, 160, 70, 70, 70});
    auto_declare<std::vector<double>>("tracking_ki", {400, 400, 260, 240, 90, 90, 90});
    auto_declare<std::vector<double>>("tracking_i_limit", {6.0, 6.0, 3.5, 3.5, 1.2, 1.2, 1.2});
    auto_declare<double>("tracking_i_leak_s", 4.0);
    auto_declare<std::vector<double>>("tracking_kv", {14.0, 14.0, 6.0, 0.0, 0.0, 0.0, 0.0});
    auto_declare<double>("tracking_kv_cutoff_hz", 10.0);
    auto_declare<std::vector<double>>("friction_coulomb", {0.45, 0.30, 0.22, 0.35, 0.08, 0.10, 0.08});
    auto_declare<double>("friction_vel_eps", 0.015);
    auto_declare<bool>("cogging_comp_enable", true);
    auto_declare<std::vector<double>>("cogging_cycles_per_rev", {189, 189, 189, 189, 140, 140, 140});
    auto_declare<std::vector<double>>("cogging_adapt_gain", {120, 100, 60, 60, 25, 25, 35});
    auto_declare<std::vector<double>>("cogging_torque_limit", {1.8, 1.5, 0.8, 0.8, 0.25, 0.25, 0.40});
    auto_declare<double>("cogging_leak_s", 15.0);
    auto_declare<double>("speed_kout", 10.0);

    for (size_t i = 0; i < 7; ++i) {
      auto_declare<double>("kp_joint" + std::to_string(i + 1), settings_.kp[static_cast<int>(i)]);
      auto_declare<double>("kd_joint" + std::to_string(i + 1), settings_.kd[static_cast<int>(i)]);
    }

    // Joint limits & 2nd-order critically damped output shaper (1:1 match to legacy openarmx_ik precision defaults)
    auto_declare<bool>("velocity_limit_enable", true);
    auto_declare<bool>("acceleration_limit_enable", true);
    auto_declare<bool>("jerk_limit_enable", false);
    auto_declare<std::vector<double>>("max_velocity", {2.5, 2.5, 3.0, 3.0, 3.5, 3.5, 3.5});
    auto_declare<std::vector<double>>("max_acceleration", {10.0, 10.0, 12.0, 12.0, 14.0, 14.0, 14.0});
    auto_declare<std::vector<double>>("max_jerk", {50.0, 50.0, 50.0, 50.0, 50.0, 50.0, 50.0});
    auto_declare<std::vector<double>>("max_effort", {120, 120, 60, 60, 14, 14, 14});
    auto_declare<double>("position_margin", 0.02);

    auto_declare<bool>("output_shaping_enable", true);
    auto_declare<double>("shaping_frequency", 8.0);
    auto_declare<double>("shaping_damping", 1.0);

    // Physical feedback tracking leash & step jump guard (1:1 match to legacy openarmx_ik)
    auto_declare<bool>("tracking_leash_enable", true);
    auto_declare<std::vector<double>>("tracking_leash_rad", {0.22, 0.22, 0.25, 0.25, 0.32, 0.32, 0.32});
    auto_declare<double>("max_single_tick_step_rad", 0.15);

    // Cartesian safety, feedforward velocity & tracking
    auto_declare<std::string>("safety_alert_topic", "");
    auto_declare<double>("command_timeout_s", 0.20);
    auto_declare<double>("wrench_timeout_s", 0.15);
    auto_declare<bool>("pose_jump_guard_enable", true);
    auto_declare<double>("max_pose_jump_pos_m", 0.35);
    auto_declare<double>("max_pose_jump_rot_rad", 1.50);
    auto_declare<double>("max_cartesian_linear_speed", 0.50);
    auto_declare<double>("max_cartesian_angular_speed", 1.50);
    auto_declare<double>("twist_decay_rate", 12.0);
    auto_declare<bool>("pose_feedforward_enable", true);
    auto_declare<double>("input_velocity_cutoff_hz", 6.0);
    auto_declare<double>("max_pos_fb_err_m", 0.08);
    auto_declare<double>("max_rot_fb_err_rad", 0.35);
    auto_declare<bool>("elbow_singularity_reg_enable", true);
    auto_declare<double>("pose_kp_linear", 8.0);
    auto_declare<double>("pose_kp_angular", 6.0);

    // Authentic Solver tuning (1:1 match to openarmx_teleop_ik / openarmx_qp_ik / openarmx_fd_ik)
    auto_declare<double>("dls_damping", 0.02);
    auto_declare<int>("dls_iterations", 6);
    auto_declare<double>("dls_step", 0.5);
    auto_declare<double>("dls_tolerance", 1e-4);
    auto_declare<double>("dls_max_iter_joint_step", 0.15);
    auto_declare<double>("qp_position_weight", 1.0);
    auto_declare<double>("qp_rotation_weight", 0.35);
    auto_declare<double>("qp_smooth_weight", 0.08);
    auto_declare<double>("qp_damping", 0.001);
    auto_declare<double>("qp_step", 0.8);
    auto_declare<double>("qp_tolerance", 1e-4);
    auto_declare<int>("qp_max_iterations", 40);
    auto_declare<bool>("qp_nullspace_posture_enable", true);
    auto_declare<double>("qp_nullspace_weight", 0.12);
    auto_declare<double>("qp_nullspace_kp", 2.5);
    auto_declare<std::vector<double>>("qp_posture_nominal", {0.0, 0.08, 0.0, 1.40, 0.0, 0.0, 0.0});
    auto_declare<std::vector<double>>("qp_posture_weights", {0.4, 3.0, 0.0, 0.8, 0.4, 1.0, 0.4});
    auto_declare<double>("fd_stiffness_linear", 160.0);
    auto_declare<double>("fd_stiffness_angular", 120.0);
    auto_declare<double>("fd_damping_250hz", 0.96);
    auto_declare<double>("fd_virtual_inertia", 0.10);
    auto_declare<double>("fd_max_pos_err_m", 0.08);
    auto_declare<double>("fd_max_rot_err_rad", 0.35);
    auto_declare<double>("fd_velocity_tracking_gain", 12.0);
    auto_declare<double>("fd_velocity_reg", 0.02);
    auto_declare<double>("fd_nullspace_damping_gain", 18.0);

    // Wrench / Admittance (default-open interface; safe admittance ON, MIT torque FF OFF by default)
    auto_declare<bool>("wrench_admittance_enable", true);
    auto_declare<bool>("wrench_effort_feedforward_enable", false);
    auto_declare<double>("admittance_linear_gain", 0.004);
    auto_declare<double>("admittance_angular_gain", 0.02);
    auto_declare<double>("max_wrench_force", 30.0);
    auto_declare<double>("max_wrench_torque", 8.0);
    auto_declare<double>("wrench_ff_scale", 1.0);
    auto_declare<double>("command_state_publish_rate", 100.0);

    return CB::SUCCESS;
  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_node()->get_logger(), "on_init failed: %s", e.what());
    return CB::ERROR;
  }
}

CB OpenArmXCartesianController::on_configure(const rclcpp_lifecycle::State &) {
  try {
    auto n = get_node();
    joints_ = n->get_parameter("joints").as_string_array();
    if (joints_.size() != 7 ||
        std::set<std::string>(joints_.begin(), joints_.end()).size() != 7) {
      throw std::runtime_error("exactly 7 distinct arm joints required");
    }

    control_mode_ = n->get_parameter("control_mode").as_string();
    if (control_mode_ == "mit_pos" || control_mode_ == "mit_full") control_mode_ = "mit";
    if (control_mode_ == "vel") control_mode_ = "speed";
    if (control_mode_ != "mit" && control_mode_ != "csp" && control_mode_ != "speed") {
      throw std::runtime_error("control_mode must be mit, csp, or speed");
    }

    command_interfaces_list_ =
        control_mode_ == "mit"
            ? std::vector<std::string>{"position", "velocity", "effort", "kp", "kd"}
            : std::vector<std::string>{control_mode_ == "csp" ? "position" : "velocity"};

    base_frame_ = n->get_parameter("base_frame").as_string();
    tip_frame_ = n->get_parameter("tip_frame").as_string();
    guard_enabled_ = n->get_parameter("torque_guard_enable").as_bool();

    auto load_vec7 = [&](const char *name, Vec7 &dst, bool positive_only) {
      const auto arr = n->get_parameter(name).as_double_array();
      if (arr.size() != 7) {
        throw std::runtime_error(std::string(name) + " requires 7 values");
      }
      for (int i = 0; i < 7; ++i) {
        const double val = arr[static_cast<size_t>(i)];
        if (!std::isfinite(val) || (positive_only && val <= 0.0)) {
          throw std::runtime_error(std::string(name) + " requires finite positive values");
        }
        dst[i] = val;
      }
    };

    settings_.solver_type = parse_solver_type(n->get_parameter("solver_type").as_string());
    settings_.response_mode = parse_response_mode(n->get_parameter("response_mode").as_string());
    settings_.nonconverged_policy =
        parse_nonconverged_policy(n->get_parameter("nonconverged_policy").as_string());
    settings_.max_fallback_cycles =
        std::max(1, static_cast<int>(n->get_parameter("max_fallback_cycles").as_int()));
    settings_.rnea_enable = n->get_parameter("rnea_enable").as_bool();
    settings_.rnea_acceleration_enable = n->get_parameter("rnea_acceleration_enable").as_bool();
    settings_.feedforward_scale = n->get_parameter("feedforward_scale").as_double();
    settings_.ff_limit_enable = n->get_parameter("feedforward_effort_limit_enable").as_bool();
    settings_.ff_slew_enable = n->get_parameter("feedforward_slew_rate_enable").as_bool();
    load_vec7("feedforward_effort_limit", settings_.ff_max, true);
    load_vec7("feedforward_slew_rate", settings_.ff_rate, true);
    settings_.mit_tracking_comp_enable = n->get_parameter("mit_tracking_comp_enable").as_bool();
    load_vec7("tracking_kp", settings_.tracking_kp, false);
    load_vec7("tracking_ki", settings_.tracking_ki, false);
    load_vec7("tracking_i_limit", settings_.tracking_i_limit, false);
    settings_.tracking_i_leak_s = std::max(0.0, n->get_parameter("tracking_i_leak_s").as_double());
    load_vec7("tracking_kv", settings_.tracking_kv, false);
    settings_.tracking_kv_cutoff_hz =
        std::max(0.0, n->get_parameter("tracking_kv_cutoff_hz").as_double());
    load_vec7("friction_coulomb", settings_.friction_coulomb, false);
    settings_.friction_vel_eps =
        std::max(1e-4, n->get_parameter("friction_vel_eps").as_double());
    settings_.cogging_comp_enable = n->get_parameter("cogging_comp_enable").as_bool();
    load_vec7("cogging_cycles_per_rev", settings_.cogging_cycles_per_rev, false);
    load_vec7("cogging_adapt_gain", settings_.cogging_adapt_gain, false);
    load_vec7("cogging_torque_limit", settings_.cogging_torque_limit, false);
    settings_.cogging_leak_s = std::max(0.0, n->get_parameter("cogging_leak_s").as_double());
    for (int i = 0; i < 7; ++i) {
      settings_.tracking_kp[i] = std::max(0.0, settings_.tracking_kp[i]);
      settings_.tracking_ki[i] = std::max(0.0, settings_.tracking_ki[i]);
      settings_.tracking_i_limit[i] = std::max(0.0, settings_.tracking_i_limit[i]);
      settings_.tracking_kv[i] = std::max(0.0, settings_.tracking_kv[i]);
      settings_.friction_coulomb[i] = std::max(0.0, settings_.friction_coulomb[i]);
      settings_.cogging_cycles_per_rev[i] = std::max(0.0, settings_.cogging_cycles_per_rev[i]);
      settings_.cogging_adapt_gain[i] = std::max(0.0, settings_.cogging_adapt_gain[i]);
      settings_.cogging_torque_limit[i] = std::max(0.0, settings_.cogging_torque_limit[i]);
    }
    load_vec7("max_velocity", settings_.vmax, true);
    load_vec7("max_acceleration", settings_.amax, true);
    load_vec7("max_jerk", settings_.jmax, true);
    load_vec7("max_effort", tmax_, true);
    load_vec7("tracking_leash_rad", settings_.tracking_leash_rad, true);
    settings_.speed_kout = n->get_parameter("speed_kout").as_double();
    settings_.velocity_limit_enable = n->get_parameter("velocity_limit_enable").as_bool();
    settings_.acceleration_limit_enable = n->get_parameter("acceleration_limit_enable").as_bool();
    settings_.jerk_limit_enable = n->get_parameter("jerk_limit_enable").as_bool();
    settings_.position_margin = n->get_parameter("position_margin").as_double();

    settings_.output_shaping_enable = n->get_parameter("output_shaping_enable").as_bool();
    settings_.shaping_frequency = std::max(0.5, n->get_parameter("shaping_frequency").as_double());
    settings_.shaping_damping = std::max(0.2, n->get_parameter("shaping_damping").as_double());
    settings_.tracking_leash_enable = n->get_parameter("tracking_leash_enable").as_bool();
    settings_.max_single_tick_step_rad =
        std::max(0.01, n->get_parameter("max_single_tick_step_rad").as_double());

    const auto grav = n->get_parameter("gravity").as_double_array();
    if (grav.size() != 3 || !std::isfinite(grav[0]) || !std::isfinite(grav[1]) ||
        !std::isfinite(grav[2])) {
      throw std::runtime_error("gravity requires 3 finite values");
    }
    settings_.gravity = Vec3(grav[0], grav[1], grav[2]);

    for (int i = 0; i < 7; ++i) {
      settings_.kp[i] = n->get_parameter("kp_joint" + std::to_string(i + 1)).as_double();
      settings_.kd[i] = n->get_parameter("kd_joint" + std::to_string(i + 1)).as_double();
      if (!std::isfinite(settings_.kp[i]) || settings_.kp[i] < 0.0 ||
          !std::isfinite(settings_.kd[i]) || settings_.kd[i] < 0.0) {
        throw std::runtime_error("kp/kd must be finite and non-negative");
      }
    }
    nominal_kp_ = settings_.kp;
    nominal_kd_ = settings_.kd;
    comp_gain_scale_.setOnes();

    settings_.command_timeout_s = n->get_parameter("command_timeout_s").as_double();
    settings_.wrench_timeout_s = n->get_parameter("wrench_timeout_s").as_double();
    settings_.pose_jump_guard_enable = n->get_parameter("pose_jump_guard_enable").as_bool();
    settings_.max_pose_jump_pos_m = n->get_parameter("max_pose_jump_pos_m").as_double();
    settings_.max_pose_jump_rot_rad = n->get_parameter("max_pose_jump_rot_rad").as_double();
    settings_.max_cartesian_linear_speed =
        n->get_parameter("max_cartesian_linear_speed").as_double();
    settings_.max_cartesian_angular_speed =
        n->get_parameter("max_cartesian_angular_speed").as_double();
    settings_.twist_decay_rate = n->get_parameter("twist_decay_rate").as_double();
    settings_.pose_feedforward_enable = n->get_parameter("pose_feedforward_enable").as_bool();
    settings_.input_velocity_cutoff_hz = n->get_parameter("input_velocity_cutoff_hz").as_double();
    settings_.max_pos_fb_err_m = n->get_parameter("max_pos_fb_err_m").as_double();
    settings_.max_rot_fb_err_rad = n->get_parameter("max_rot_fb_err_rad").as_double();
    settings_.elbow_singularity_reg_enable =
        n->get_parameter("elbow_singularity_reg_enable").as_bool();
    settings_.pose_kp_linear = n->get_parameter("pose_kp_linear").as_double();
    settings_.pose_kp_angular = n->get_parameter("pose_kp_angular").as_double();

    settings_.dls_damping = n->get_parameter("dls_damping").as_double();
    settings_.dls_iterations =
        std::max(1, static_cast<int>(n->get_parameter("dls_iterations").as_int()));
    settings_.dls_step = std::clamp(n->get_parameter("dls_step").as_double(), 0.05, 1.0);
    settings_.dls_tolerance = std::max(1e-7, n->get_parameter("dls_tolerance").as_double());
    settings_.dls_max_iter_joint_step =
        std::max(0.01, n->get_parameter("dls_max_iter_joint_step").as_double());
    settings_.qp_position_weight = n->get_parameter("qp_position_weight").as_double();
    settings_.qp_rotation_weight = n->get_parameter("qp_rotation_weight").as_double();
    settings_.qp_smooth_weight = n->get_parameter("qp_smooth_weight").as_double();
    settings_.qp_damping = n->get_parameter("qp_damping").as_double();
    settings_.qp_step = n->get_parameter("qp_step").as_double();
    settings_.qp_tolerance = n->get_parameter("qp_tolerance").as_double();
    settings_.qp_max_iterations =
        static_cast<int>(n->get_parameter("qp_max_iterations").as_int());
    settings_.qp_nullspace_posture_enable =
        n->get_parameter("qp_nullspace_posture_enable").as_bool();
    settings_.qp_nullspace_weight =
        std::max(0.0, n->get_parameter("qp_nullspace_weight").as_double());
    settings_.qp_nullspace_kp =
        std::max(0.0, n->get_parameter("qp_nullspace_kp").as_double());
    load_vec7("qp_posture_nominal", settings_.qp_posture_nominal, false);
    load_vec7("qp_posture_weights", settings_.qp_posture_weights, false);
    for (int i = 0; i < 7; ++i) {
      settings_.qp_posture_weights[i] = std::max(0.0, settings_.qp_posture_weights[i]);
    }
    settings_.fd_stiffness_linear = n->get_parameter("fd_stiffness_linear").as_double();
    settings_.fd_stiffness_angular = n->get_parameter("fd_stiffness_angular").as_double();
    settings_.fd_damping_250hz = n->get_parameter("fd_damping_250hz").as_double();
    settings_.fd_virtual_inertia = n->get_parameter("fd_virtual_inertia").as_double();
    settings_.fd_max_pos_err_m = n->get_parameter("fd_max_pos_err_m").as_double();
    settings_.fd_max_rot_err_rad = n->get_parameter("fd_max_rot_err_rad").as_double();
    settings_.fd_velocity_tracking_gain =
        n->get_parameter("fd_velocity_tracking_gain").as_double();
    settings_.fd_velocity_reg = std::max(1e-4, n->get_parameter("fd_velocity_reg").as_double());
    settings_.fd_nullspace_damping_gain =
        n->get_parameter("fd_nullspace_damping_gain").as_double();

    settings_.wrench_admittance_enable = n->get_parameter("wrench_admittance_enable").as_bool();
    settings_.wrench_effort_feedforward_enable =
        n->get_parameter("wrench_effort_feedforward_enable").as_bool();
    settings_.admittance_linear_gain = n->get_parameter("admittance_linear_gain").as_double();
    settings_.admittance_angular_gain = n->get_parameter("admittance_angular_gain").as_double();
    settings_.max_wrench_force = n->get_parameter("max_wrench_force").as_double();
    settings_.max_wrench_torque = n->get_parameter("max_wrench_torque").as_double();
    settings_.wrench_ff_scale = n->get_parameter("wrench_ff_scale").as_double();
    settings_.command_state_publish_rate =
        n->get_parameter("command_state_publish_rate").as_double();
    if (!std::isfinite(settings_.command_state_publish_rate) ||
        settings_.command_state_publish_rate < 0.0 ||
        settings_.command_state_publish_rate > 1000.0) {
      throw std::runtime_error("command_state_publish_rate must be finite in [0, 1000]");
    }

    const std::string urdf_xml = n->get_parameter("robot_description").as_string();
    kin_dyn_.configure(urdf_xml, joints_, base_frame_, tip_frame_, settings_.gravity,
                       settings_.fd_virtual_inertia);

    settings_buf_.writeFromNonRT(settings_);
    pose_buf_.writeFromNonRT(PoseCommand{});
    twist_buf_.writeFromNonRT(TwistCommand{});
    wrench_buf_.writeFromNonRT(WrenchCommand{});
    last_solver_type_ = settings_.solver_type;

    const auto cmd_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();

    // Hardware safety_alert pause gate (RELIABLE + TRANSIENT_LOCAL)
    std::string safety_topic = n->get_parameter("safety_alert_topic").as_string();
    if (safety_topic.empty()) {
      const std::string side =
          (joints_[0].find("right") != std::string::npos) ? "right" : "left";
      safety_topic = "openarmx_" + side + "_hardware_params/safety_alert";
    }
    safety_sub_ = n->create_subscription<std_msgs::msg::String>(
        safety_topic, rclcpp::QoS(1).reliable().transient_local(),
        [this](const std_msgs::msg::String::ConstSharedPtr m) {
          if (!m) return;
          const std::string &d = m->data;
          const bool paused =
              d.rfind("MOTION_PAUSED", 0) == 0 ||
              d.rfind("FAULT_LATCHED", 0) == 0 ||
              d.rfind("MOTOR_HEALTH_FAULT", 0) == 0 ||
              d.find("rearm=IN_PROGRESS") != std::string::npos;
          if (paused) {
            hw_paused_.store(true, std::memory_order_release);
          } else if (d.rfind("OK", 0) == 0) {
            hw_paused_.store(false, std::memory_order_release);
          }
        });

    // 1. Default-open primary interface: ~/target_pose (PoseStamped in base_frame)
    pose_sub_ = n->create_subscription<geometry_msgs::msg::PoseStamped>(
        "~/target_pose", cmd_qos,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
          if (!active_.load(std::memory_order_acquire) ||
              hw_paused_.load(std::memory_order_acquire)) {
            return;
          }
          if (!msg->header.frame_id.empty() && msg->header.frame_id != base_frame_) {
            rejected_msgs_.fetch_add(1, std::memory_order_relaxed);
            return;
          }
          const auto &p = msg->pose.position;
          const auto &o = msg->pose.orientation;
          if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
              !std::isfinite(o.x) || !std::isfinite(o.y) || !std::isfinite(o.z) ||
              !std::isfinite(o.w)) {
            rejected_msgs_.fetch_add(1, std::memory_order_relaxed);
            return;
          }
          Eigen::Quaterniond q(o.w, o.x, o.y, o.z);
          if (q.squaredNorm() < 1e-12) {
            rejected_msgs_.fetch_add(1, std::memory_order_relaxed);
            return;
          }
          q.normalize();
          PoseCommand cmd;
          cmd.valid = true;
          cmd.target = Iso::Identity();
          cmd.target.translation() = Vec3(p.x, p.y, p.z);
          cmd.target.linear() = q.toRotationMatrix();
          cmd.arrival_steady_s = steady_now_s();
          cmd.sequence = pose_seq_.fetch_add(1, std::memory_order_relaxed) + 1;
          pose_buf_.writeFromNonRT(cmd);
        });

    // 2. Default-open visual-servoing / velocity interface: ~/target_twist (base_frame or tip_frame)
    twist_sub_ = n->create_subscription<geometry_msgs::msg::TwistStamped>(
        "~/target_twist", cmd_qos,
        [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
          if (!active_.load(std::memory_order_acquire) ||
              hw_paused_.load(std::memory_order_acquire)) {
            return;
          }
          ReferenceFrame frame = ReferenceFrame::BASE;
          if (!msg->header.frame_id.empty()) {
            if (msg->header.frame_id == base_frame_) {
              frame = ReferenceFrame::BASE;
            } else if (msg->header.frame_id == tip_frame_) {
              frame = ReferenceFrame::TIP;
            } else {
              rejected_msgs_.fetch_add(1, std::memory_order_relaxed);
              return;
            }
          }
          Vec6 tw;
          tw << msg->twist.linear.x, msg->twist.linear.y, msg->twist.linear.z,
              msg->twist.angular.x, msg->twist.angular.y, msg->twist.angular.z;
          if (!tw.allFinite()) {
            rejected_msgs_.fetch_add(1, std::memory_order_relaxed);
            return;
          }
          TwistCommand cmd;
          cmd.valid = true;
          cmd.twist = tw;
          cmd.frame = frame;
          cmd.arrival_steady_s = steady_now_s();
          cmd.sequence = twist_seq_.fetch_add(1, std::memory_order_relaxed) + 1;
          twist_buf_.writeFromNonRT(cmd);
        });

    // 3. Default-open admittance / force interface: ~/target_wrench (base_frame or tip_frame)
    wrench_sub_ = n->create_subscription<geometry_msgs::msg::WrenchStamped>(
        "~/target_wrench", cmd_qos,
        [this](const geometry_msgs::msg::WrenchStamped::SharedPtr msg) {
          if (!active_.load(std::memory_order_acquire) ||
              hw_paused_.load(std::memory_order_acquire)) {
            return;
          }
          ReferenceFrame frame = ReferenceFrame::BASE;
          if (!msg->header.frame_id.empty()) {
            if (msg->header.frame_id == base_frame_) {
              frame = ReferenceFrame::BASE;
            } else if (msg->header.frame_id == tip_frame_) {
              frame = ReferenceFrame::TIP;
            } else {
              rejected_msgs_.fetch_add(1, std::memory_order_relaxed);
              return;
            }
          }
          Vec6 wr;
          wr << msg->wrench.force.x, msg->wrench.force.y, msg->wrench.force.z,
              msg->wrench.torque.x, msg->wrench.torque.y, msg->wrench.torque.z;
          if (!wr.allFinite()) {
            rejected_msgs_.fetch_add(1, std::memory_order_relaxed);
            return;
          }
          WrenchCommand cmd;
          cmd.valid = true;
          cmd.wrench = wr;
          cmd.frame = frame;
          cmd.arrival_steady_s = steady_now_s();
          cmd.sequence = wrench_seq_.fetch_add(1, std::memory_order_relaxed) + 1;
          wrench_buf_.writeFromNonRT(cmd);
        });

    // RT publishers for live TCP pose & diagnostics
    current_pose_pub_ =
        std::make_unique<realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>>(
            n->create_publisher<geometry_msgs::msg::PoseStamped>("~/current_pose", 1));
    diagnostics_pub_ =
        std::make_unique<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>(
            n->create_publisher<std_msgs::msg::Float64MultiArray>("~/diagnostics", 1));
    // [0..19]: core solver/arbiter diagnostics; [20]: control_mode (0=mit,1=csp,2=speed);
    // [21..27]: live RT kp_joint1..7; [28..34]: live RT kd_joint1..7
    diagnostics_pub_->msg_.data.assign(35, 0.0);

    command_joint_state_pub_ =
        std::make_unique<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(
            n->create_publisher<sensor_msgs::msg::JointState>("~/command_joint_states", 1));
    command_joint_state_pub_->msg_.name = joints_;
    command_joint_state_pub_->msg_.position.assign(7, 0.0);
    command_joint_state_pub_->msg_.velocity.assign(7, 0.0);
    command_joint_state_pub_->msg_.effort.assign(7, 0.0);

    // Online dynamic parameter reconfiguration (RT-safe via settings_buf_)
    param_cb_ = n->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &params) {
          std::lock_guard<std::mutex> lock(param_mutex_);
          rcl_interfaces::msg::SetParametersResult res;
          res.successful = false;
          CartesianSettings next = settings_;
          try {
            // Apply response_mode preset FIRST so explicit field overrides in the same
            // parameter call take precedence over the preset defaults.
            for (const auto &p : params) {
              if (p.get_name() == "response_mode") {
                apply_response_mode_preset(parse_response_mode(p.as_string()), next);
              }
            }
            auto apply_vec7 = [](const rclcpp::Parameter &p, Vec7 &dst) {
              const auto arr = p.as_double_array();
              if (arr.size() != 7) {
                throw std::runtime_error(p.get_name() + " requires 7 values");
              }
              for (int i = 0; i < 7; ++i) {
                const double val = arr[static_cast<size_t>(i)];
                if (!std::isfinite(val) || val <= 0.0) {
                  throw std::runtime_error(p.get_name() + " requires finite positive values");
                }
                dst[i] = val;
              }
            };

            auto apply_vec7_nonneg = [](const rclcpp::Parameter &p, Vec7 &dst) {
              const auto arr = p.as_double_array();
              if (arr.size() != 7) {
                throw std::runtime_error(p.get_name() + " requires 7 values");
              }
              for (int i = 0; i < 7; ++i) {
                const double val = arr[static_cast<size_t>(i)];
                if (!std::isfinite(val) || val < 0.0) {
                  throw std::runtime_error(p.get_name() + " requires finite non-negative values");
                }
                dst[i] = val;
              }
            };

            for (const auto &p : params) {
              const auto &name = p.get_name();
              if (name == "response_mode") continue;

              auto finite_double = [&](const rclcpp::Parameter &param) -> double {
                const double v = param.as_double();
                if (!std::isfinite(v)) {
                  throw std::runtime_error("parameter must be finite: " + param.get_name());
                }
                return v;
              };

              bool matched = false;
              for (int i = 0; i < 7; ++i) {
                if (name == "kp_joint" + std::to_string(i + 1)) {
                  const double v = finite_double(p);
                  if (v < 0.0 || v > 2000.0) {
                    throw std::runtime_error("kp out of [0, 2000]: " + name);
                  }
                  next.kp[i] = v;
                  matched = true;
                } else if (name == "kd_joint" + std::to_string(i + 1)) {
                  const double v = finite_double(p);
                  if (v < 0.0 || v > 80.0) {
                    throw std::runtime_error("kd out of [0, 80]: " + name);
                  }
                  next.kd[i] = v;
                  matched = true;
                }
              }
              if (matched) continue;

              if (name == "solver_type") {
                next.solver_type = parse_solver_type(p.as_string());
              } else if (name == "nonconverged_policy") {
                next.nonconverged_policy = parse_nonconverged_policy(p.as_string());
              } else if (name == "max_fallback_cycles") {
                next.max_fallback_cycles = std::max(1, static_cast<int>(p.as_int()));
              } else if (name == "rnea_enable") {
                next.rnea_enable = p.as_bool();
              } else if (name == "rnea_acceleration_enable") {
                next.rnea_acceleration_enable = p.as_bool();
              } else if (name == "feedforward_scale") {
                next.feedforward_scale = std::clamp(finite_double(p), 0.0, 2.0);
              } else if (name == "feedforward_effort_limit") {
                apply_vec7(p, next.ff_max);
              } else if (name == "feedforward_slew_rate") {
                apply_vec7(p, next.ff_rate);
              } else if (name == "mit_tracking_comp_enable") {
                next.mit_tracking_comp_enable = p.as_bool();
              } else if (name == "tracking_kp") {
                apply_vec7_nonneg(p, next.tracking_kp);
              } else if (name == "tracking_ki") {
                apply_vec7_nonneg(p, next.tracking_ki);
              } else if (name == "tracking_i_limit") {
                apply_vec7_nonneg(p, next.tracking_i_limit);
              } else if (name == "tracking_i_leak_s") {
                next.tracking_i_leak_s = std::max(0.0, finite_double(p));
              } else if (name == "tracking_kv") {
                apply_vec7_nonneg(p, next.tracking_kv);
              } else if (name == "tracking_kv_cutoff_hz") {
                next.tracking_kv_cutoff_hz = std::max(0.0, finite_double(p));
              } else if (name == "friction_coulomb") {
                apply_vec7_nonneg(p, next.friction_coulomb);
              } else if (name == "friction_vel_eps") {
                next.friction_vel_eps = std::max(1e-4, finite_double(p));
              } else if (name == "cogging_comp_enable") {
                next.cogging_comp_enable = p.as_bool();
              } else if (name == "cogging_cycles_per_rev") {
                apply_vec7_nonneg(p, next.cogging_cycles_per_rev);
              } else if (name == "cogging_adapt_gain") {
                apply_vec7_nonneg(p, next.cogging_adapt_gain);
              } else if (name == "cogging_torque_limit") {
                apply_vec7_nonneg(p, next.cogging_torque_limit);
              } else if (name == "cogging_leak_s") {
                next.cogging_leak_s = std::max(0.0, finite_double(p));
              } else if (name == "velocity_limit_enable") {
                next.velocity_limit_enable = p.as_bool();
              } else if (name == "acceleration_limit_enable") {
                next.acceleration_limit_enable = p.as_bool();
              } else if (name == "jerk_limit_enable") {
                next.jerk_limit_enable = p.as_bool();
              } else if (name == "max_velocity") {
                apply_vec7(p, next.vmax);
              } else if (name == "max_acceleration") {
                apply_vec7(p, next.amax);
              } else if (name == "max_jerk") {
                apply_vec7(p, next.jmax);
              } else if (name == "output_shaping_enable") {
                next.output_shaping_enable = p.as_bool();
              } else if (name == "shaping_frequency") {
                next.shaping_frequency = std::max(0.5, finite_double(p));
              } else if (name == "shaping_damping") {
                next.shaping_damping = std::max(0.2, finite_double(p));
              } else if (name == "tracking_leash_enable") {
                next.tracking_leash_enable = p.as_bool();
              } else if (name == "tracking_leash_rad") {
                apply_vec7(p, next.tracking_leash_rad);
              } else if (name == "max_single_tick_step_rad") {
                next.max_single_tick_step_rad = std::max(0.01, finite_double(p));
              } else if (name == "pose_feedforward_enable") {
                next.pose_feedforward_enable = p.as_bool();
              } else if (name == "input_velocity_cutoff_hz") {
                next.input_velocity_cutoff_hz = std::max(0.0, finite_double(p));
              } else if (name == "max_pos_fb_err_m") {
                next.max_pos_fb_err_m = std::max(0.005, finite_double(p));
              } else if (name == "max_rot_fb_err_rad") {
                next.max_rot_fb_err_rad = std::max(0.02, finite_double(p));
              } else if (name == "elbow_singularity_reg_enable") {
                next.elbow_singularity_reg_enable = p.as_bool();
              } else if (name == "max_cartesian_linear_speed") {
                next.max_cartesian_linear_speed = std::max(0.01, finite_double(p));
              } else if (name == "max_cartesian_angular_speed") {
                next.max_cartesian_angular_speed = std::max(0.05, finite_double(p));
              } else if (name == "pose_kp_linear") {
                next.pose_kp_linear = std::max(0.1, finite_double(p));
              } else if (name == "pose_kp_angular") {
                next.pose_kp_angular = std::max(0.1, finite_double(p));
              } else if (name == "dls_damping") {
                next.dls_damping = std::max(1e-4, finite_double(p));
              } else if (name == "dls_iterations") {
                next.dls_iterations = std::max(1, static_cast<int>(p.as_int()));
              } else if (name == "dls_step") {
                next.dls_step = std::clamp(finite_double(p), 0.05, 1.0);
              } else if (name == "dls_tolerance") {
                next.dls_tolerance = std::max(1e-7, finite_double(p));
              } else if (name == "dls_max_iter_joint_step") {
                next.dls_max_iter_joint_step = std::max(0.01, finite_double(p));
              } else if (name == "qp_position_weight") {
                next.qp_position_weight = std::max(0.0, finite_double(p));
              } else if (name == "qp_rotation_weight") {
                next.qp_rotation_weight = std::max(0.0, finite_double(p));
              } else if (name == "qp_smooth_weight") {
                next.qp_smooth_weight = std::max(0.0, finite_double(p));
              } else if (name == "qp_damping") {
                next.qp_damping = std::max(1e-6, finite_double(p));
              } else if (name == "qp_nullspace_posture_enable") {
                next.qp_nullspace_posture_enable = p.as_bool();
              } else if (name == "qp_nullspace_weight") {
                next.qp_nullspace_weight = std::max(0.0, finite_double(p));
              } else if (name == "qp_nullspace_kp") {
                next.qp_nullspace_kp = std::max(0.0, finite_double(p));
              } else if (name == "qp_posture_nominal") {
                const auto arr = p.as_double_array();
                if (arr.size() != 7) {
                  throw std::runtime_error("qp_posture_nominal requires 7 values");
                }
                for (int i = 0; i < 7; ++i) {
                  const double val = arr[static_cast<size_t>(i)];
                  if (!std::isfinite(val)) {
                    throw std::runtime_error("qp_posture_nominal requires finite values");
                  }
                  next.qp_posture_nominal[i] = val;
                }
              } else if (name == "qp_posture_weights") {
                apply_vec7_nonneg(p, next.qp_posture_weights);
              } else if (name == "fd_stiffness_linear") {
                next.fd_stiffness_linear = std::max(0.0, finite_double(p));
              } else if (name == "fd_stiffness_angular") {
                next.fd_stiffness_angular = std::max(0.0, finite_double(p));
              } else if (name == "fd_damping_250hz") {
                next.fd_damping_250hz = std::clamp(finite_double(p), 0.01, 1.0);
              } else if (name == "fd_velocity_tracking_gain") {
                next.fd_velocity_tracking_gain = std::max(0.0, finite_double(p));
              } else if (name == "fd_velocity_reg") {
                next.fd_velocity_reg = std::max(1e-4, finite_double(p));
              } else if (name == "fd_nullspace_damping_gain") {
                next.fd_nullspace_damping_gain = std::max(0.0, finite_double(p));
              } else if (name == "wrench_admittance_enable") {
                next.wrench_admittance_enable = p.as_bool();
              } else if (name == "wrench_effort_feedforward_enable") {
                next.wrench_effort_feedforward_enable = p.as_bool();
              } else if (name == "admittance_linear_gain") {
                next.admittance_linear_gain = std::max(0.0, finite_double(p));
              } else if (name == "admittance_angular_gain") {
                next.admittance_angular_gain = std::max(0.0, finite_double(p));
              } else if (name == "max_wrench_force") {
                next.max_wrench_force = std::max(0.0, finite_double(p));
              } else if (name == "max_wrench_torque") {
                next.max_wrench_torque = std::max(0.0, finite_double(p));
              } else if (name == "command_timeout_s") {
                next.command_timeout_s = std::clamp(finite_double(p), 0.02, 2.0);
              } else if (name == "wrench_timeout_s") {
                next.wrench_timeout_s = std::clamp(finite_double(p), 0.02, 2.0);
              } else if (name == "pose_jump_guard_enable") {
                next.pose_jump_guard_enable = p.as_bool();
              } else if (name == "max_pose_jump_pos_m") {
                next.max_pose_jump_pos_m = std::max(0.01, finite_double(p));
              } else if (name == "max_pose_jump_rot_rad") {
                next.max_pose_jump_rot_rad = std::max(0.05, finite_double(p));
              } else if (name == "command_state_publish_rate") {
                const double r = finite_double(p);
                if (r < 0.0 || r > 1000.0) {
                  throw std::runtime_error("command_state_publish_rate must be in [0, 1000]");
                }
                next.command_state_publish_rate = r;
              } else {
                throw std::runtime_error("parameter requires reconfigure: " + name);
              }
            }
            settings_ = next;
            settings_buf_.writeFromNonRT(settings_);
            res.successful = true;
          } catch (const std::exception &e) {
            res.reason = e.what();
          }
          return res;
        });

    RCLCPP_INFO(
        n->get_logger(),
        "OpenArmXCartesianController configured: mode=%s solver=%s response=%s policy=%s "
        "shaper=%s(wn=%.1f,zeta=%.2f) base=%s tip=%s (default-open: ~/target_pose, ~/target_twist, ~/target_wrench)",
        control_mode_.c_str(), n->get_parameter("solver_type").as_string().c_str(),
        n->get_parameter("response_mode").as_string().c_str(),
        n->get_parameter("nonconverged_policy").as_string().c_str(),
        settings_.output_shaping_enable ? "on" : "off", settings_.shaping_frequency,
        settings_.shaping_damping, base_frame_.c_str(), tip_frame_.c_str());
    return CB::SUCCESS;
  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_node()->get_logger(), "on_configure failed: %s", e.what());
    return CB::ERROR;
  }
}

controller_interface::InterfaceConfiguration
OpenArmXCartesianController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto &j : joints_) {
    for (const auto &iface : command_interfaces_list_) {
      cfg.names.push_back(j + "/" + iface);
    }
  }
  return cfg;
}

controller_interface::InterfaceConfiguration
OpenArmXCartesianController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto &j : joints_) {
    cfg.names.push_back(j + "/position");
    cfg.names.push_back(j + "/velocity");
  }
  if (guard_enabled_) {
    cfg.names.push_back(joints_[0] + "/torque_guard_state");
    cfg.names.push_back(joints_[0] + "/torque_guard_event");
  }
  return cfg;
}

void OpenArmXCartesianController::write_cmd(size_t joint_idx, size_t iface_idx, double value) {
  command_interfaces_[cmd_idx_[joint_idx][iface_idx]].set_value(value);
}

CB OpenArmXCartesianController::on_activate(const rclcpp_lifecycle::State &) {
  try {
    has_vel_state_ = true;
    for (size_t i = 0; i < 7; ++i) {
      bool found_state = false;
      bool found_vel = false;
      for (size_t s = 0; s < state_interfaces_.size(); ++s) {
        if (state_interfaces_[s].get_prefix_name() == joints_[i] &&
            state_interfaces_[s].get_interface_name() == "position") {
          state_pos_idx_[i] = s;
          found_state = true;
        } else if (state_interfaces_[s].get_prefix_name() == joints_[i] &&
                   state_interfaces_[s].get_interface_name() == "velocity") {
          state_vel_idx_[i] = s;
          found_vel = true;
        }
      }
      if (!found_state) {
        throw std::runtime_error("missing position state interface for " + joints_[i]);
      }
      if (!found_vel) {
        has_vel_state_ = false;
      }

      for (size_t k = 0; k < command_interfaces_list_.size(); ++k) {
        bool found_cmd = false;
        for (size_t c = 0; c < command_interfaces_.size(); ++c) {
          if (command_interfaces_[c].get_prefix_name() == joints_[i] &&
              command_interfaces_[c].get_interface_name() == command_interfaces_list_[k]) {
            cmd_idx_[i][k] = c;
            found_cmd = true;
            break;
          }
        }
        if (!found_cmd) {
          throw std::runtime_error("missing command interface " + joints_[i] + "/" +
                                   command_interfaces_list_[k]);
        }
      }
    }

    if (guard_enabled_) {
      const std::array<std::string, 2> gnames = {
          joints_[0] + "/torque_guard_state",
          joints_[0] + "/torque_guard_event",
      };
      for (size_t k = 0; k < 2; ++k) {
        bool found = false;
        for (size_t s = 0; s < state_interfaces_.size(); ++s) {
          if (state_interfaces_[s].get_name() == gnames[k]) {
            guard_idx_[k] = s;
            found = true;
            break;
          }
        }
        if (!found) {
          throw std::runtime_error("missing TorqueGuard state interface: " + gnames[k]);
        }
      }
    }

    const CartesianSettings s = *settings_buf_.readFromRT();
    const Vec7 &q_lo = kin_dyn_.lower();
    const Vec7 &q_hi = kin_dyn_.upper();
    constexpr double kMaxBumplessPosDeltaRad = 0.15;
    const bool paused_at_activate = hw_paused_.load(std::memory_order_acquire);
    hw_was_paused_ = paused_at_activate;
    pose_buf_.writeFromNonRT(PoseCommand{});
    twist_buf_.writeFromNonRT(TwistCommand{});
    wrench_buf_.writeFromNonRT(WrenchCommand{});

    // Seed reference & solver cleanly from previous controller's held position command
    // (preserving gravity-sag holding error Delta_q) when valid, otherwise fall back to q_meas.
    // Skip bumpless handoff when reactivating out of hardware fault pause: always hold q_meas.
    for (size_t i = 0; i < 7; ++i) {
      const int idx = static_cast<int>(i);
      const double q_meas = state_interfaces_[state_pos_idx_[i]].get_value();
      if (!std::isfinite(q_meas)) {
        throw std::runtime_error("non-finite initial joint state on " + joints_[i]);
      }
      double q_seed = q_meas;
      if (control_mode_ != "speed" && !paused_at_activate) {
        const double prev_cmd_q = command_interfaces_[cmd_idx_[i][0]].get_value();
        if (std::isfinite(prev_cmd_q) &&
            std::abs(prev_cmd_q - q_meas) <= kMaxBumplessPosDeltaRad &&
            prev_cmd_q >= q_lo[idx] - 1e-3 && prev_cmd_q <= q_hi[idx] + 1e-3) {
          q_seed = std::clamp(prev_cmd_q, q_lo[idx], q_hi[idx]);
        }
      }
      q_ref_[idx] = q_seed;
      q_solver_[idx] = q_seed;
      shaper_[i].reset(q_seed);
    }
    prev_dq_.setZero();
    prev_out_dq_.setZero();
    tracking_i_.setZero();
    pos_err_filt_.setZero();
    vel_err_filt_.setZero();
    cog_ws1_.setZero();
    cog_wc1_.setZero();
    cog_ws2_.setZero();
    cog_wc2_.setZero();
    solver_.reset();
    ff_limiter_.reset();
    guard_was_blocked_ = false;
    step_jump_guards_ = 0;
    fallback_cycles_ = 0;
    cmd_state_pub_accum_s_ = 0.0;

    Iso init_pose = Iso::Identity();
    kin_dyn_.compute_fk(q_ref_, init_pose);
    arbiter_.reset(init_pose, steady_now_s());

    Vec7 tau_rnea_init = Vec7::Zero();
    if (control_mode_ == "mit" && s.rnea_enable) {
      kin_dyn_.set_gravity(s.gravity);
      kin_dyn_.compute_rnea(q_ref_, Vec7::Zero(), Vec7::Zero(), tau_rnea_init);
      tau_rnea_init *= s.feedforward_scale;
    }

    for (size_t i = 0; i < 7; ++i) {
      const int idx = static_cast<int>(i);
      if (control_mode_ == "speed") {
        write_cmd(i, 0, 0.0);
      } else {
        write_cmd(i, 0, q_ref_[idx]);
      }
      if (control_mode_ == "mit") {
        comp_gain_scale_[idx] = compute_mit_comp_gain_scale_target(
            s.kp[idx], s.kd[idx], nominal_kp_[idx], nominal_kd_[idx]);
        const double prev_cmd_tau = command_interfaces_[cmd_idx_[i][2]].get_value();
        const double ff_cap = s.ff_limit_enable ? std::min(s.ff_max[idx], tmax_[idx]) : tmax_[idx];
        const double rnea_clamped = std::clamp(tau_rnea_init[idx], -ff_cap, ff_cap);
        double seed_ff = 0.0;
        double seed_i = 0.0;
        if (std::isfinite(prev_cmd_tau)) {
          const double prev_clamped = std::clamp(prev_cmd_tau, -tmax_[idx], tmax_[idx]);
          if (s.rnea_enable && std::abs(prev_clamped) > 1e-6 &&
              (prev_clamped * rnea_clamped) > 0.0 &&
              std::abs(prev_clamped) >= std::abs(rnea_clamped)) {
            seed_ff = rnea_clamped;
            const double eff_i_lim = s.tracking_i_limit[idx] * comp_gain_scale_[idx];
            if (s.mit_tracking_comp_enable && eff_i_lim > 0.0) {
              seed_i = std::clamp(prev_clamped - seed_ff, -eff_i_lim, eff_i_lim);
            }
          } else {
            seed_ff = std::clamp(prev_clamped, -ff_cap, ff_cap);
          }
        }
        ff_limiter_.seed(idx, seed_ff);
        tracking_i_[idx] = seed_i;
        write_cmd(i, 1, 0.0);
        write_cmd(i, 2, std::clamp(seed_ff + seed_i, -tmax_[idx], tmax_[idx]));
        write_cmd(i, 3, s.kp[idx]);
        write_cmd(i, 4, s.kd[idx]);
      }
    }

    active_.store(true, std::memory_order_release);
    return CB::SUCCESS;
  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_node()->get_logger(), "on_activate failed: %s", e.what());
    return CB::ERROR;
  }
}

CB OpenArmXCartesianController::on_deactivate(const rclcpp_lifecycle::State &) {
  active_.store(false, std::memory_order_release);
  pose_buf_.writeFromNonRT(PoseCommand{});
  twist_buf_.writeFromNonRT(TwistCommand{});
  wrench_buf_.writeFromNonRT(WrenchCommand{});
  solver_.reset();
  ff_limiter_.reset();
  for (size_t i = 0; i < 7; ++i) {
    shaper_[i].reset(q_ref_[static_cast<int>(i)]);
    if (control_mode_ == "speed") {
      write_cmd(i, 0, 0.0);
    } else if (control_mode_ == "mit") {
      // Zero velocity only; preserve held position, effort (gravity feedforward + tracking
      // compensation), and kp/kd in command_interfaces_ for bumpless handoff.
      write_cmd(i, 1, 0.0);
    }
  }
  prev_dq_.setZero();
  prev_out_dq_.setZero();
  tracking_i_.setZero();
  pos_err_filt_.setZero();
  vel_err_filt_.setZero();
  cog_ws1_.setZero();
  cog_wc1_.setZero();
  cog_ws2_.setZero();
  cog_wc2_.setZero();
  fallback_cycles_ = 0;
  return CB::SUCCESS;
}

controller_interface::return_type OpenArmXCartesianController::update(
    const rclcpp::Time &time, const rclcpp::Duration &period) {
  const auto t_start = std::chrono::steady_clock::now();

  const CartesianSettings s = *settings_buf_.readFromRT();
  const PoseCommand pose_cmd = *pose_buf_.readFromRT();
  const TwistCommand twist_cmd = *twist_buf_.readFromRT();
  const WrenchCommand wrench_cmd = *wrench_buf_.readFromRT();

  const double now_s = steady_now_s();
  double dt = period.seconds();
  if (!std::isfinite(dt) || dt <= 0.0 || dt > 0.1) {
    dt = 0.004;
  }

  // 1. Read live joint positions & velocities directly from ros2_control state_interfaces_ (zero copy)
  Vec7 measured_q = Vec7::Zero();
  Vec7 measured_dq = Vec7::Zero();
  for (int i = 0; i < 7; ++i) {
    measured_q[i] = state_interfaces_[state_pos_idx_[static_cast<size_t>(i)]].get_value();
    if (!std::isfinite(measured_q[i])) {
      return controller_interface::return_type::ERROR;
    }
    if (has_vel_state_) {
      const double v = state_interfaces_[state_vel_idx_[static_cast<size_t>(i)]].get_value();
      measured_dq[i] = std::isfinite(v) ? v : 0.0;
    }
  }

  if (s.solver_type != last_solver_type_) {
    solver_.reset();
    q_solver_ = q_ref_;
    prev_dq_.setZero();
    fallback_cycles_ = 0;
    for (size_t i = 0; i < 7; ++i) {
      shaper_[i].reset(q_ref_[static_cast<int>(i)]);
    }
    last_solver_type_ = s.solver_type;
  }

  const Vec7 &q_lo = kin_dyn_.lower();
  const Vec7 &q_hi = kin_dyn_.upper();

  // 2. Single-model Pinocchio FK, Jacobian & elbow geometry at solver configuration
  Iso solver_pose = Iso::Identity();
  Mat67 jac_base = Mat67::Zero();
  ElbowGeometry elbow_geom;
  kin_dyn_.compute_fk_and_jacobian(q_solver_, solver_pose, jac_base, &elbow_geom);

  // 3. Hardware fault pause & TorqueGuard safety pause check
  const bool hw_paused = hw_paused_.load(std::memory_order_acquire);
  bool guard_blocked = false;
  if (guard_enabled_) {
    const double gstate = state_interfaces_[guard_idx_[0]].get_value();
    guard_blocked = !std::isfinite(gstate) || (gstate >= 3.0 && gstate != 6.0);
  }
  const bool safety_blocked = guard_blocked || hw_paused;
  if (safety_blocked || guard_was_blocked_ || hw_was_paused_) {
    q_solver_ = measured_q;
    q_ref_ = measured_q;
    prev_dq_.setZero();
    prev_out_dq_.setZero();
    tracking_i_.setZero();
    pos_err_filt_.setZero();
    vel_err_filt_.setZero();
    cog_ws1_.setZero();
    cog_wc1_.setZero();
    cog_ws2_.setZero();
    cog_wc2_.setZero();
    fallback_cycles_ = 0;
    for (size_t i = 0; i < 7; ++i) {
      shaper_[i].reset(measured_q[static_cast<int>(i)]);
    }
    solver_.reset();
    ff_limiter_.reset();
    kin_dyn_.compute_fk_and_jacobian(q_solver_, solver_pose, jac_base, &elbow_geom);
    arbiter_.reset(solver_pose, now_s);
  }
  guard_was_blocked_ = guard_blocked;
  hw_was_paused_ = hw_paused;

  // 4. Arbitrate Pose / Twist / Wrench channels
  ArbitratedCommand arb;
  if (!safety_blocked) {
    arb = arbiter_.evaluate(s, pose_cmd, twist_cmd, wrench_cmd, solver_pose, now_s, dt);
  }

  // 5. Run selected RT Cartesian solver (authentic 1:1 DLS / QP / FD) on internal state q_solver_
  SolverOutput sol;
  sol.q_next = q_solver_;
  bool step_blocked = false;
  bool strict_hold = false;
  bool hold_last_active = false;

  const bool should_solve =
      !safety_blocked &&
      (arb.active_source != MotionSource::NONE || (arb.wrench_fresh && s.wrench_admittance_enable));

  if (should_solve) {
    SolverInput in;
    in.mode = arb.active_source;
    in.current_pose = solver_pose;
    in.target_pose = arb.smoothed_target_pose;
    in.pose_feedforward_twist = arb.pose_feedforward_twist;
    in.target_twist_base = arb.target_twist_base;
    in.ext_wrench_base = arb.ext_wrench_base;
    in.jacobian_base = jac_base;
    in.elbow_geom = elbow_geom;
    in.q_ref = q_solver_;
    in.measured_q = measured_q;
    in.has_measured_q = true;
    in.prev_dq = prev_dq_;
    in.q_lower = q_lo;
    in.q_upper = q_hi;
    in.dt = dt;

    sol = solver_.step(s, in, &kin_dyn_);

    // Reuse original best_effort / hold_last / strict non-converged policy & instantaneous
    // Jacobian realizability gate (1:1 match to openarmx_qp_ik / openarmx_teleop_ik / openarmx_fd_ik).
    if (s.nonconverged_policy != NonconvergedPolicy::BEST_EFFORT) {
      Iso gate_pose = solver_pose;
      Mat67 gate_jac = jac_base;
      ElbowGeometry gate_elbow = elbow_geom;
      if ((q_ref_ - q_solver_).norm() > 1e-6) {
        kin_dyn_.compute_fk_and_jacobian(q_ref_, gate_pose, gate_jac, &gate_elbow);
      }
      Vec6 raw_err = Vec6::Zero();
      if (arb.active_source == MotionSource::POSE) {
        raw_err = compute_pose_error_base(gate_pose, arb.smoothed_target_pose);
      } else if (arb.active_source == MotionSource::TWIST) {
        raw_err = arb.target_twist_base * dt;
      }
      if (raw_err.norm() > 1e-7) {
        if (s.elbow_singularity_reg_enable && gate_elbow.valid) {
          regularize_elbow_singularity_jacobian(gate_jac, gate_elbow, raw_err.head<3>(), q_ref_[3],
                                                q_hi[3], 3);
        }
        double along_ratio = 1.0;
        double ortho_ratio = 0.0;
        if (!strict_step_realizable(gate_jac, raw_err, q_ref_, q_lo, q_hi, s.position_margin,
                                    along_ratio, ortho_ratio)) {
          step_blocked = true;
        }
      }
    }

    const bool nonconverged = !sol.valid || !sol.q_next.allFinite() || !sol.dq_next.allFinite() ||
                              !sol.converged || step_blocked;

    if (s.nonconverged_policy != NonconvergedPolicy::BEST_EFFORT && nonconverged) {
      ++fallback_cycles_;
      const bool exceeded =
          fallback_cycles_ > static_cast<uint32_t>(std::max(1, s.max_fallback_cycles));
      if (s.nonconverged_policy == NonconvergedPolicy::STRICT || exceeded) {
        strict_hold = true;
        q_solver_ = q_ref_;
        prev_dq_.setZero();
        solver_.reset();
        for (size_t i = 0; i < 7; ++i) {
          shaper_[i].reset(q_ref_[static_cast<int>(i)]);
        }
      } else {
        // HOLD_LAST within max_fallback_cycles: reject new iterate and hold last accepted target.
        hold_last_active = true;
        prev_dq_.setZero();
        if (s.solver_type == SolverType::FD) {
          solver_.reset();
        }
      }
    } else if (sol.valid && sol.q_next.allFinite() && sol.dq_next.allFinite()) {
      fallback_cycles_ = 0;
      q_solver_ = sol.q_next;
      prev_dq_ = sol.dq_next;
    } else {
      prev_dq_.setZero();
    }

    // Physical feedback tracking leash for DLS & QP (FD already applies its own leash + wall
    // velocity zeroing internally, matching openarmx_fd_ik). Note: do NOT zero prev_dq_ here
    // for QP (exact match to openarmx_qp_ik_node.cpp L1062-1085).
    if (!strict_hold && s.solver_type != SolverType::FD) {
      bool leash_clamped = false;
      for (int i = 0; i < 7; ++i) {
        const double before_q = q_solver_[i];
        double clamped_q = before_q;
        if (s.tracking_leash_enable) {
          const double leash_lo = measured_q[i] - s.tracking_leash_rad[i];
          const double leash_hi = measured_q[i] + s.tracking_leash_rad[i];
          clamped_q = std::clamp(clamped_q, leash_lo, leash_hi);
        }
        q_solver_[i] = std::clamp(clamped_q, q_lo[i], q_hi[i]);
        if (std::abs(q_solver_[i] - before_q) > 1e-6) {
          leash_clamped = true;
        }
      }
      if (leash_clamped) {
        solver_.sync_qp_anchor(q_solver_);
      }
    }
  } else {
    solver_.reset();
    prev_dq_.setZero();
    fallback_cycles_ = 0;
    if (!guard_blocked && s.tracking_leash_enable) {
      for (int i = 0; i < 7; ++i) {
        q_solver_[i] = std::clamp(
            q_solver_[i],
            std::max(q_lo[i], measured_q[i] - s.tracking_leash_rad[i]),
            std::min(q_hi[i], measured_q[i] + s.tracking_leash_rad[i]));
      }
    }
  }

  // 6. Joint-level 2nd-order critically damped output shaper + single-tick step jump guard
  //    (DLS & QP use AxisReference shaper matching legacy openarmx_teleop_ik / openarmx_qp_ik;
  //     FD is natively 2nd-order dynamics and outputs directly matching openarmx_fd_ik.)
  Vec7 dq_cmd = Vec7::Zero();
  Vec7 ddq_cmd = Vec7::Zero();
  if (!guard_blocked && !strict_hold) {
    Vec7 next_q = q_ref_;
    Vec7 next_dq = Vec7::Zero();
    Vec7 next_ddq = Vec7::Zero();

    if (s.solver_type == SolverType::FD) {
      if (should_solve && sol.valid && !hold_last_active) {
        next_q = q_solver_;
        next_dq = sol.dq_next;
        next_ddq = sol.ddq_next;
      } else {
        next_q = q_ref_;
        next_dq.setZero();
        next_ddq.setZero();
        q_solver_ = q_ref_;
      }
      for (int i = 0; i < 7; ++i) {
        shaper_[static_cast<size_t>(i)].reset(next_q[i]);
      }
    } else if (s.output_shaping_enable) {
      for (int i = 0; i < 7; ++i) {
        ShapeLimits lim;
        lim.velocity = s.velocity_limit_enable;
        lim.acceleration = s.acceleration_limit_enable;
        lim.jerk = s.jerk_limit_enable;
        lim.vmax = s.vmax[i];
        lim.amax = s.amax[i];
        lim.jmax = s.jmax[i];
        lim.wn = s.shaping_frequency;
        lim.zeta = s.shaping_damping;
        shaper_[static_cast<size_t>(i)].step(q_solver_[i], dt, lim, q_lo[i], q_hi[i]);
        next_q[i] = shaper_[static_cast<size_t>(i)].q;
        next_dq[i] = shaper_[static_cast<size_t>(i)].dq;
        next_ddq[i] = shaper_[static_cast<size_t>(i)].ddq;
      }
    } else {
      next_q = q_solver_;
      next_dq = should_solve ? prev_dq_ : Vec7::Zero();
      next_ddq.setZero();
      for (int i = 0; i < 7; ++i) {
        shaper_[static_cast<size_t>(i)].reset(next_q[i]);
      }
    }

    if ((next_q - q_ref_).cwiseAbs().maxCoeff() > s.max_single_tick_step_rad ||
        !next_q.allFinite() || !next_dq.allFinite() || !next_ddq.allFinite()) {
      ++step_jump_guards_;
      q_solver_ = q_ref_;
      prev_dq_.setZero();
      solver_.reset();
      for (size_t i = 0; i < 7; ++i) {
        shaper_[i].reset(q_ref_[static_cast<int>(i)]);
      }
      dq_cmd.setZero();
      ddq_cmd.setZero();
    } else {
      q_ref_ = next_q;
      dq_cmd = next_dq;
      ddq_cmd = next_ddq;
      if (!should_solve && (q_ref_ - q_solver_).cwiseAbs().maxCoeff() < 1e-4 &&
          dq_cmd.cwiseAbs().maxCoeff() < 1e-3) {
        q_solver_ = q_ref_;
      }
    }
  }

  // 7. Write commands directly to hardware command_interfaces_ (MIT / CSP / Speed)
  Vec7 cmd_vel_written = dq_cmd;
  Vec7 cmd_effort_written = Vec7::Zero();
  if (control_mode_ == "mit") {
    Vec7 tau_ff = Vec7::Zero();
    if (s.rnea_enable) {
      // Only feed bounded acceleration into RNEA so discrete input steps or
      // fast-mode high-frequency shaping never inject violent inertial torque spikes.
      Vec7 ddq_rnea = Vec7::Zero();
      if (s.rnea_acceleration_enable &&
          (s.output_shaping_enable || s.solver_type == SolverType::FD)) {
        for (int i = 0; i < 7; ++i) {
          ddq_rnea[i] = std::clamp(ddq_cmd[i], -s.amax[i], s.amax[i]);
        }
      }
      kin_dyn_.set_gravity(s.gravity);
      kin_dyn_.compute_rnea(q_ref_, dq_cmd, ddq_rnea, tau_ff);
      tau_ff *= s.feedforward_scale;
    }
    // Optional opt-in direct MIT torque feedforward from ~/target_wrench (OFF by default)
    if (!guard_blocked && arb.wrench_fresh && s.wrench_effort_feedforward_enable) {
      const Vec7 tau_wrench = jac_base.transpose() * (arb.ext_wrench_base * s.wrench_ff_scale);
      if (tau_wrench.allFinite()) {
        tau_ff += tau_wrench;
      }
    }
    // Closed-loop band-limited MIT joint tracking compensation + SPR Lyapunov cogging canceller:
    // Keeps motor-side 20 kHz Kp/Kd at quiet factory defaults (zero audible coil whine),
    // while canceling 0-12 Hz cogging ripple, stiction staircases, and gravity residual
    // via low-pass filtered (<= 10 Hz) host-side P + I + V + smooth Coulomb friction FF +
    // online 2-harmonic spatial cogging observer evaluated on noiseless q_ref_ (0-16 Hz only).
    // Bidirectional smooth gain scheduling tracks runtime Kp/Kd changes (both attenuation and boost).
    constexpr double kCompScaleTauS = 0.15;
    for (int i = 0; i < 7; ++i) {
      const double target_scale = compute_mit_comp_gain_scale_target(
          s.kp[i], s.kd[i], nominal_kp_[i], nominal_kd_[i]);
      comp_gain_scale_[i] =
          smooth_mit_comp_gain_scale(comp_gain_scale_[i], target_scale, dt, kCompScaleTauS);
    }

    Vec7 tau_comp = Vec7::Zero();
    if (s.mit_tracking_comp_enable && !guard_blocked && !strict_hold) {
      const double leak =
          (s.tracking_i_leak_s > 0.05) ? std::exp(-dt / s.tracking_i_leak_s) : 1.0;
      const double cog_leak =
          (s.cogging_leak_s > 0.1) ? std::exp(-dt / s.cogging_leak_s) : 1.0;
      const double alpha_f = (s.tracking_kv_cutoff_hz > 0.0)
                                 ? std::clamp(1.0 - std::exp(-2.0 * M_PI * s.tracking_kv_cutoff_hz * dt),
                                              0.0, 1.0)
                                 : 1.0;
      for (int i = 0; i < 7; ++i) {
        const double g_scale = comp_gain_scale_[i];
        const double cog_scale = std::min(1.0, g_scale);
        const double eff_tracking_kp = s.tracking_kp[i] * g_scale;
        const double eff_tracking_ki = s.tracking_ki[i] * g_scale;
        const double eff_tracking_i_limit = s.tracking_i_limit[i] * g_scale;
        const double eff_tracking_kv = s.tracking_kv[i] * g_scale;
        const double eff_friction_coulomb = s.friction_coulomb[i] * cog_scale;
        const double eff_cog_limit = s.cogging_torque_limit[i] * cog_scale;
        const double eff_cog_gain = s.cogging_adapt_gain[i] * cog_scale;

        const double q_err = std::clamp(q_ref_[i] - measured_q[i], -0.10, 0.10);
        const double term_lim =
            (s.tracking_i_limit[i] > 0.0) ? eff_tracking_i_limit : (0.5 * s.ff_max[i] * g_scale);
        double tau_kp = 0.0;
        if (eff_tracking_kp > 0.0 && term_lim > 0.0) {
          pos_err_filt_[i] += alpha_f * (q_err - pos_err_filt_[i]);
          tau_kp = std::clamp(eff_tracking_kp * pos_err_filt_[i], -term_lim, term_lim);
        } else {
          pos_err_filt_[i] = 0.0;
        }
        if (eff_tracking_ki > 0.0 && eff_tracking_i_limit > 0.0) {
          const double next_i = tracking_i_[i] * leak + eff_tracking_ki * q_err * dt;
          tracking_i_[i] = std::clamp(next_i, -eff_tracking_i_limit, eff_tracking_i_limit);
        } else {
          tracking_i_[i] = 0.0;
        }
        if (has_vel_state_) {
          const double v_err = dq_cmd[i] - measured_dq[i];
          vel_err_filt_[i] += alpha_f * (v_err - vel_err_filt_[i]);
        } else {
          vel_err_filt_[i] = 0.0;
        }
        double tau_kv = 0.0;
        if (has_vel_state_ && eff_tracking_kv > 0.0 && term_lim > 0.0) {
          tau_kv = std::clamp(eff_tracking_kv * vel_err_filt_[i], -term_lim, term_lim);
        }
        const double tau_fric =
            (eff_friction_coulomb > 0.0 && s.friction_vel_eps > 1e-4)
                ? eff_friction_coulomb * std::tanh(dq_cmd[i] / s.friction_vel_eps)
                : 0.0;

        // SPR Lyapunov 2-harmonic spatial cogging canceller (evaluated on noiseless q_ref_)
        double tau_cog = 0.0;
        if (s.cogging_comp_enable && s.cogging_cycles_per_rev[i] > 0.0 && eff_cog_limit > 0.0) {
          const double n_cpr = s.cogging_cycles_per_rev[i];
          const double theta1 = n_cpr * q_ref_[i];
          const double s1 = std::sin(theta1);
          const double c1 = std::cos(theta1);
          const double s2 = 2.0 * s1 * c1;
          const double c2 = c1 * c1 - s1 * s1;
          const double f1_hz = std::abs(n_cpr * dq_cmd[i]) / (2.0 * M_PI);
          const double lim1 = eff_cog_limit;
          const double lim2 = 0.5 * lim1;
          if (has_vel_state_ && eff_cog_gain > 0.0) {
            if (f1_hz >= 0.25 && f1_hz <= 11.0) {
              cog_ws1_[i] = cog_ws1_[i] * cog_leak + eff_cog_gain * vel_err_filt_[i] * s1 * dt;
              cog_wc1_[i] = cog_wc1_[i] * cog_leak + eff_cog_gain * vel_err_filt_[i] * c1 * dt;
            }
            const double f2_hz = 2.0 * f1_hz;
            if (f2_hz >= 0.25 && f2_hz <= 11.0) {
              const double mu2 = 0.5 * eff_cog_gain;
              cog_ws2_[i] = cog_ws2_[i] * cog_leak + mu2 * vel_err_filt_[i] * s2 * dt;
              cog_wc2_[i] = cog_wc2_[i] * cog_leak + mu2 * vel_err_filt_[i] * c2 * dt;
            }
          }
          const double mag1 = std::hypot(cog_ws1_[i], cog_wc1_[i]);
          if (mag1 > lim1) {
            const double sc = lim1 / mag1;
            cog_ws1_[i] *= sc;
            cog_wc1_[i] *= sc;
          }
          const double mag2 = std::hypot(cog_ws2_[i], cog_wc2_[i]);
          if (mag2 > lim2) {
            const double sc = lim2 / mag2;
            cog_ws2_[i] *= sc;
            cog_wc2_[i] *= sc;
          }
          // Sub-audible output envelope: full cancellation 0-12 Hz, smooth fade to 0 by 16 Hz
          const double fade1 = std::clamp((16.0 - f1_hz) / 4.0, 0.0, 1.0);
          const double fade2 = std::clamp((16.0 - 2.0 * f1_hz) / 4.0, 0.0, 1.0);
          tau_cog = fade1 * (cog_ws1_[i] * s1 + cog_wc1_[i] * c1) +
                    fade2 * (cog_ws2_[i] * s2 + cog_wc2_[i] * c2);
        } else {
          cog_ws1_[i] = 0.0;
          cog_wc1_[i] = 0.0;
          cog_ws2_[i] = 0.0;
          cog_wc2_[i] = 0.0;
        }

        const double comp_cap =
            (s.tracking_i_limit[i] > 0.0)
                ? (1.5 * eff_tracking_i_limit + 1.5 * eff_cog_limit)
                : (0.5 * tmax_[i] * std::max(0.0, g_scale));
        tau_comp[i] =
            std::clamp(tau_kp + tracking_i_[i] + tau_kv + tau_fric + tau_cog, -comp_cap, comp_cap);
      }
    } else {
      tracking_i_.setZero();
      pos_err_filt_.setZero();
      vel_err_filt_.setZero();
      if (guard_blocked || !s.mit_tracking_comp_enable || !s.cogging_comp_enable) {
        cog_ws1_.setZero();
        cog_wc1_.setZero();
        cog_ws2_.setZero();
        cog_wc2_.setZero();
      }
    }
    if (!tau_ff.allFinite() || !tau_comp.allFinite()) {
      return controller_interface::return_type::ERROR;
    }
    for (int i = 0; i < 7; ++i) {
      const double tau_rnea_out = ff_limiter_.step(i, tau_ff[i], dt, s.ff_limit_enable, s.ff_max[i],
                                                   s.ff_slew_enable, s.ff_rate[i], tmax_[i]);
      const double tau_out = std::clamp(tau_rnea_out + tau_comp[i], -tmax_[i], tmax_[i]);
      cmd_effort_written[i] = tau_out;
      write_cmd(static_cast<size_t>(i), 0, q_ref_[i]);
      write_cmd(static_cast<size_t>(i), 1, dq_cmd[i]);
      write_cmd(static_cast<size_t>(i), 2, tau_out);
      write_cmd(static_cast<size_t>(i), 3, s.kp[i]);
      write_cmd(static_cast<size_t>(i), 4, s.kd[i]);
    }
  } else if (control_mode_ == "csp") {
    for (int i = 0; i < 7; ++i) {
      write_cmd(static_cast<size_t>(i), 0, q_ref_[i]);
    }
  } else {  // speed
    for (int i = 0; i < 7; ++i) {
      double v_out = 0.0;
      if (!guard_blocked) {
        v_out = dq_cmd[i] + s.speed_kout * (q_ref_[i] - measured_q[i]);
        if (s.velocity_limit_enable) {
          v_out = std::clamp(v_out, -s.vmax[i], s.vmax[i]);
        }
      }
      cmd_vel_written[i] = v_out;
      write_cmd(static_cast<size_t>(i), 0, v_out);
    }
  }

  prev_out_dq_ = dq_cmd;

  // 7b. Non-blocking read-only commanded JointState mirror (default 100 Hz, configurable)
  if (s.command_state_publish_rate > 0.0 && command_joint_state_pub_) {
    const double pub_period = 1.0 / s.command_state_publish_rate;
    cmd_state_pub_accum_s_ += dt;
    if (cmd_state_pub_accum_s_ + 1e-6 >= pub_period) {
      cmd_state_pub_accum_s_ = (cmd_state_pub_accum_s_ >= pub_period)
                                   ? std::fmod(cmd_state_pub_accum_s_, pub_period)
                                   : 0.0;
      if (command_joint_state_pub_->trylock()) {
        auto &js = command_joint_state_pub_->msg_;
        js.header.stamp = time;
        for (size_t i = 0; i < 7; ++i) {
          const int idx = static_cast<int>(i);
          js.position[i] = q_ref_[idx];
          js.velocity[i] = cmd_vel_written[idx];
          js.effort[i] = cmd_effort_written[idx];
        }
        command_joint_state_pub_->unlockAndPublish();
      }
    }
  }

  // 8. Non-blocking RT diagnostics & current TCP pose publishing at 50 Hz (every 5 ticks @ 250 Hz)
  if (++ticks_ % 5 == 0) {
    const double cycle_us =
        std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t_start)
            .count();

    if (current_pose_pub_ && current_pose_pub_->trylock()) {
      Iso out_pose = solver_pose;
      if ((q_ref_ - q_solver_).squaredNorm() > 1e-10) {
        kin_dyn_.compute_fk(q_ref_, out_pose);
      }
      auto &msg = current_pose_pub_->msg_;
      msg.header.stamp = time;
      msg.header.frame_id = base_frame_;
      msg.pose.position.x = out_pose.translation().x();
      msg.pose.position.y = out_pose.translation().y();
      msg.pose.position.z = out_pose.translation().z();
      const Eigen::Quaterniond q_cur(out_pose.linear());
      msg.pose.orientation.x = q_cur.x();
      msg.pose.orientation.y = q_cur.y();
      msg.pose.orientation.z = q_cur.z();
      msg.pose.orientation.w = q_cur.w();
      current_pose_pub_->unlockAndPublish();
    }

    if (diagnostics_pub_ && diagnostics_pub_->trylock()) {
      auto &d = diagnostics_pub_->msg_.data;
      d[0] = 1.0;  // protocol version
      d[1] = static_cast<double>(s.solver_type);
      d[2] = static_cast<double>(arb.active_source);
      d[3] = arb.pose_fresh ? 1.0 : 0.0;
      d[4] = arb.twist_fresh ? 1.0 : 0.0;
      d[5] = arb.wrench_fresh ? 1.0 : 0.0;
      d[6] = sol.pos_error_m;
      d[7] = sol.rot_error_rad;
      d[8] = static_cast<double>(sol.iterations);
      d[9] = cycle_us;
      d[10] = static_cast<double>(arbiter_.conflict_count());
      d[11] = static_cast<double>(arbiter_.jump_reject_count());
      d[12] = static_cast<double>(rejected_msgs_.load(std::memory_order_relaxed));
      d[13] = guard_blocked ? 1.0 : 0.0;
      d[14] = dt;
      d[15] = sol.converged ? 1.0 : 0.0;
      d[16] = static_cast<double>(s.response_mode);
      d[17] = static_cast<double>(step_jump_guards_);
      d[18] = static_cast<double>(s.nonconverged_policy);
      d[19] = (step_blocked || strict_hold) ? 1.0 : 0.0;
      d[20] = (control_mode_ == "mit") ? 0.0 : ((control_mode_ == "csp") ? 1.0 : 2.0);
      for (int i = 0; i < 7; ++i) {
        d[21 + i] =
            (control_mode_ == "mit")
                ? command_interfaces_[cmd_idx_[static_cast<size_t>(i)][3]].get_value()
                : 0.0;
        d[28 + i] =
            (control_mode_ == "mit")
                ? command_interfaces_[cmd_idx_[static_cast<size_t>(i)][4]].get_value()
                : 0.0;
      }
      diagnostics_pub_->unlockAndPublish();
    }
  }

  return controller_interface::return_type::OK;
}

}  // namespace openarmx_cartesian_controller

PLUGINLIB_EXPORT_CLASS(openarmx_cartesian_controller::OpenArmXCartesianController,
                       controller_interface::ControllerInterface)
