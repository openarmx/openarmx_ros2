#include "openarmx_forward_controller/controller.hpp"
#include <algorithm>
#include <chrono>
#include <limits>
#include <pluginlib/class_list_macros.hpp>
#include <set>
#include <stdexcept>
namespace openarmx_forward_controller {
using CB = controller_interface::CallbackReturn;
static double steady() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
static double seconds(const builtin_interfaces::msg::Time &t) {
  return t.sec + t.nanosec * 1e-9;
}
CB ForwardController::on_init() {
  try {
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<std::string>("control_mode", "mit");
    auto_declare<std::string>("robot_description", "");
    auto_declare<std::string>("velocity_law", "direct");
    auto_declare<std::string>("q_only_derivatives", "zero");
    auto_declare<bool>("rnea_enable", true);
    auto_declare<bool>("legacy_gripper_enable", false);
    auto_declare<bool>("torque_guard_enable", false);
    auto_declare<std::string>("safety_alert_topic", "");
    auto_declare<double>("feedforward_scale", .8);
    auto_declare<bool>("feedforward_effort_limit_enable", true);
    auto_declare<bool>("feedforward_slew_rate_enable", true);
    auto_declare<std::vector<double>>("feedforward_effort_limit",
                                      {20, 20, 7, 7, 2, 2, 2});
    auto_declare<std::vector<double>>("feedforward_slew_rate",
                                      {8, 8, 4, 4, 2, 2, 2});
    auto_declare<double>("command_timeout_s", .1);
    auto_declare<double>("command_state_publish_rate", 100.0);
    auto_declare<double>("speed_kout", 5.0);
    auto_declare<std::vector<double>>("gravity", {0, 0, -9.81});
    auto_declare<bool>("velocity_limit_enable", true);
    auto_declare<bool>("acceleration_limit_enable", false);
    auto_declare<std::vector<double>>("max_velocity",
                                      {4.5, 4.5, 6, 6, 9.9, 9.9, 9.9});
    auto_declare<std::vector<double>>("max_acceleration",
                                      {2, 2, 2, 2, 3, 3.5, 3.5});
    auto_declare<std::vector<double>>("max_effort",
                                      {120, 120, 60, 60, 14, 14, 14});
    for (size_t i = 0; i < 7; ++i) {
      auto_declare<double>("kp_joint" + std::to_string(i + 1), settings_.kp[i]);
      auto_declare<double>("kd_joint" + std::to_string(i + 1), settings_.kd[i]);
    }
    return CB::SUCCESS;
  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", e.what());
    return CB::ERROR;
  }
}
CB ForwardController::on_configure(const rclcpp_lifecycle::State &) {
  try {
    auto n = get_node();
    guard_enabled_=n->get_parameter("torque_guard_enable").as_bool();
    joints_ = n->get_parameter("joints").as_string_array();
    if (joints_.size() != 7 ||
        std::set<std::string>(joints_.begin(), joints_.end()).size() != 7)
      throw std::runtime_error("exactly seven distinct arm joints required");
    mode_ = n->get_parameter("control_mode").as_string();
    if (mode_ == "mit_pos" || mode_ == "mit_full")
      mode_ = "mit";
    if (mode_ == "vel")
      mode_ = "speed";
    if (mode_ != "mit" && mode_ != "csp" && mode_ != "speed")
      throw std::runtime_error("control_mode: mit/csp/speed");
    interfaces_ = mode_ == "mit"
                      ? std::vector<std::string>{"position", "velocity",
                                                 "effort", "kp", "kd"}
                      : std::vector<std::string>{mode_ == "csp" ? "position"
                                                                : "velocity"};
    velocity_law_ = n->get_parameter("velocity_law").as_string();
    if (velocity_law_ != "direct" &&
        velocity_law_ != "reference_plus_position_error")
      throw std::runtime_error("unknown velocity_law");
    q_only_derivatives_ = n->get_parameter("q_only_derivatives").as_string();
    if (q_only_derivatives_ != "zero" && q_only_derivatives_ != "difference")
      throw std::runtime_error("q_only_derivatives: zero/difference");
    settings_.velocity_limit = n->get_parameter("velocity_limit_enable").as_bool();
    settings_.acceleration_limit =
        n->get_parameter("acceleration_limit_enable").as_bool();
    auto limits = [&](const char *name, Values &dst) {
      auto a = n->get_parameter(name).as_double_array();
      if (a.size() != 7)
        throw std::runtime_error(std::string(name) + " requires seven values");
      for (size_t i = 0; i < 7; ++i) {
        if (!std::isfinite(a[i]) || a[i] <= 0)
          throw std::runtime_error("positive finite limit required");
        dst[i] = a[i];
      }
    };
    limits("max_velocity", settings_.vmax);
    limits("max_acceleration", settings_.amax);
    limits("max_effort", tmax_);
    limits("feedforward_effort_limit", settings_.ff_max);
    limits("feedforward_slew_rate", settings_.ff_rate);
    settings_.ff_limit = n->get_parameter("feedforward_effort_limit_enable").as_bool();
    settings_.ff_slew = n->get_parameter("feedforward_slew_rate_enable").as_bool();
    settings_.rnea = n->get_parameter("rnea_enable").as_bool();
    settings_.scale = n->get_parameter("feedforward_scale").as_double();
    settings_.kout = n->get_parameter("speed_kout").as_double();
    settings_.timeout = n->get_parameter("command_timeout_s").as_double();
    settings_.command_state_publish_rate =
        n->get_parameter("command_state_publish_rate").as_double();
    if (!std::isfinite(settings_.command_state_publish_rate) ||
        settings_.command_state_publish_rate < 0.0 ||
        settings_.command_state_publish_rate > 1000.0)
      throw std::runtime_error("command_state_publish_rate must be in [0, 1000]");
    auto g = n->get_parameter("gravity").as_double_array();
    if (g.size() != 3 || !std::all_of(g.begin(), g.end(), [](double x) {
          return std::isfinite(x);
        }))
      throw std::runtime_error("gravity requires three finite values");
    std::copy(g.begin(), g.end(), settings_.gravity.begin());
    if (!std::isfinite(settings_.scale) || settings_.scale < 0 ||
        settings_.scale > 2 || !std::isfinite(settings_.kout) ||
        settings_.kout < 0 || settings_.kout > 100 ||
        !std::isfinite(settings_.timeout) || settings_.timeout <= 0 ||
        settings_.timeout > 1)
      throw std::runtime_error("invalid scale/kout/timeout");
    for (size_t i = 0; i < 7; ++i) {
      settings_.kp[i] =
          n->get_parameter("kp_joint" + std::to_string(i + 1)).as_double();
      settings_.kd[i] =
          n->get_parameter("kd_joint" + std::to_string(i + 1)).as_double();
    }
    Command gains;
    gains.type = Input::Full;
    gains.kp = settings_.kp;
    gains.kd = settings_.kd;
    if (!valid(gains))
      throw std::runtime_error("gain range violated");
    dynamics_.configure(n->get_parameter("robot_description").as_string(),
                        joints_, settings_.gravity);
    settings_buffer_.writeFromNonRT(settings_);
    input_.writeFromNonRT(Command{});
    orders_ = {};
    params_ = n->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &ps) {
          std::lock_guard<std::mutex> lock(input_mutex_);
          rcl_interfaces::msg::SetParametersResult r;
          r.successful = false;
          Settings s = settings_;
          try {
            for (const auto &p : ps) {
              auto name = p.get_name();
              bool found = false;
              for (size_t i = 0; i < 7; ++i) {
                if (name == "kp_joint" + std::to_string(i + 1)) {
                  s.kp[i] = p.as_double();
                  found = true;
                }
                if (name == "kd_joint" + std::to_string(i + 1)) {
                  s.kd[i] = p.as_double();
                  found = true;
                }
              }
              if (found)
                continue;
              if (name == "feedforward_scale")
                s.scale = p.as_double();
              else if (name == "rnea_enable")
                s.rnea = p.as_bool();
              else if (name == "feedforward_effort_limit_enable")
                s.ff_limit = p.as_bool();
              else if (name == "feedforward_slew_rate_enable")
                s.ff_slew = p.as_bool();
              else if (name == "speed_kout")
                s.kout = p.as_double();
              else if (name == "command_timeout_s")
                s.timeout = p.as_double();
              else if (name == "command_state_publish_rate") {
                const double rate = p.as_double();
                if (!std::isfinite(rate) || rate < 0.0 || rate > 1000.0)
                  throw std::runtime_error("command_state_publish_rate out of [0, 1000]");
                s.command_state_publish_rate = rate;
              }
              else if (name == "velocity_limit_enable")
                s.velocity_limit = p.as_bool();
              else if (name == "acceleration_limit_enable")
                s.acceleration_limit = p.as_bool();
              else if (name == "max_velocity" || name == "max_acceleration" ||
                       name == "feedforward_effort_limit" || name == "feedforward_slew_rate") {
                const auto &a = p.as_double_array();
                if (a.size() != 7)
                  throw std::runtime_error(name + " requires seven values");
                auto &dst = name == "max_velocity" ? s.vmax :
                            name == "max_acceleration" ? s.amax :
                            name == "feedforward_effort_limit" ? s.ff_max : s.ff_rate;
                for (size_t i = 0; i < 7; ++i) {
                  if (!std::isfinite(a[i]) || a[i] <= 0)
                    throw std::runtime_error(
                        name + " requires positive finite values");
                  dst[i] = a[i];
                }
              } else if (name == "gravity") {
                if(guard_enabled_)throw std::runtime_error("gravity requires reconfigure while torque guard is enabled");
                auto a = p.as_double_array();
                if (a.size() != 3)
                  throw std::runtime_error("gravity length");
                for (size_t i = 0; i < 3; ++i) {
                  if (!std::isfinite(a[i]))
                    throw std::runtime_error("gravity finite");
                  s.gravity[i] = a[i];
                }
              } else
                throw std::runtime_error("parameter requires reconfigure: " +
                                         name);
            }
            Command c;
            c.type = Input::Full;
            c.kp = s.kp;
            c.kd = s.kd;
            if (!valid(c) || !std::isfinite(s.scale) || s.scale < 0 ||
                s.scale > 2 || !std::isfinite(s.kout) || s.kout < 0 ||
                s.kout > 100 || !std::isfinite(s.timeout) || s.timeout <= 0 ||
                s.timeout > 1)
              throw std::runtime_error("parameter out of range");
            settings_ = s;
            settings_buffer_.writeFromNonRT(s);
            r.successful = true;
          } catch (const std::exception &e) {
            r.reason = e.what();
          }
          return r;
        });
    auto qos = rclcpp::QoS(1);
    auto sub_qos = rclcpp::QoS(1).best_effort();
    legacy_gripper_enable_ = n->get_parameter("legacy_gripper_enable").as_bool();
    if (legacy_gripper_enable_ && mode_ == "speed")
      throw std::runtime_error("legacy eight-position packets require MIT/CSP");
    gripper_pub_ = n->create_publisher<std_msgs::msg::Float64MultiArray>(
        "~/legacy_gripper_command", qos);
    std::string safety_topic = n->get_parameter("safety_alert_topic").as_string();
    if (safety_topic.empty()) {
      const std::string side =
          (joints_[0].find("right") != std::string::npos) ? "right" : "left";
      safety_topic = "openarmx_" + side + "_hardware_params/safety_alert";
    }
    safety_sub_ = n->create_subscription<std_msgs::msg::String>(
        safety_topic, rclcpp::QoS(1).reliable().transient_local(),
        [this](std_msgs::msg::String::ConstSharedPtr m) {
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
    simple_sub_ = n->create_subscription<std_msgs::msg::Float64MultiArray>(
        "~/commands", sub_qos,
        [this](std_msgs::msg::Float64MultiArray::SharedPtr m) {
          std::lock_guard<std::mutex> lock(input_mutex_);
          const bool with_gripper = m->data.size() == 8 && legacy_gripper_enable_;
          if (!active_ || guard_blocked_ || hw_paused_.load(std::memory_order_acquire) ||
              (m->data.size() != 7 && !with_gripper)) {
            ++rejected_;
            return;
          }
          Command c;
          c.type = Input::Simple;
          c.active = true;
          c.sequence = ++simple_seq_;
          c.arrival = steady();
          c.timeout = settings_.timeout;
          std::copy_n(m->data.begin(), 7,
                    mode_ == "speed" ? c.dq.begin() : c.q.begin());
          if (!valid(c) || (with_gripper &&
              (!std::isfinite(m->data[7]) || m->data[7] < 0 || m->data[7] > .044))) {
            ++rejected_;
            return;
          }
          // A finite position outside one joint's range must not reject the
          // whole arm/gripper tuple. Saturate each axis using this robot's
          // model limits; update() also clamps the trajectory independently.
          if (with_gripper) {
            for (size_t i = 0; i < 7; ++i) {
              c.q[i] = std::clamp(c.q[i], dynamics_.lower()[i],
                                  dynamics_.upper()[i]);
            }
          }
          input_.writeFromNonRT(c);
          if (with_gripper) {
            std_msgs::msg::Float64MultiArray target;
            target.data = {m->data[7], c.arrival, c.timeout};
            gripper_pub_->publish(target); // subscription executor, never update()
          }
        });
    reference_sub_ =
        n->create_subscription<openarmx_interfaces::msg::JointReference7>(
            "~/joint_reference", sub_qos,
            [this](openarmx_interfaces::msg::JointReference7::SharedPtr m,
                   const rclcpp::MessageInfo &info) {
              std::lock_guard<std::mutex> lock(input_mutex_);
              Command c;
              c.type = Input::Reference;
              c.active = m->active;
              c.sequence = m->sequence;
              c.stamp = seconds(m->source_stamp);
              c.arrival = steady();
              c.timeout = m->validity_timeout_s;
              c.q = m->position;
              c.dq = m->velocity;
              c.ddq = m->acceleration;
              if (accept(c, m->joint_names, 1, info))
                input_.writeFromNonRT(c);
            });
    full_sub_ =
        n->create_subscription<openarmx_interfaces::msg::MitFullCommand7>(
            "~/mit_full_commands", sub_qos,
            [this](openarmx_interfaces::msg::MitFullCommand7::SharedPtr m,
                   const rclcpp::MessageInfo &info) {
              std::lock_guard<std::mutex> lock(input_mutex_);
              Command c;
              c.type = Input::Full;
              c.active = m->active;
              c.sequence = m->sequence;
              c.stamp = seconds(m->source_stamp);
              c.arrival = steady();
              c.timeout = m->validity_timeout_s;
              c.q = m->position;
              c.dq = m->velocity;
              c.kp = m->kp;
              c.kd = m->kd;
              c.effort = m->effort;
              if (mode_ != "mit") {
                ++rejected_;
                return;
              }
              if (accept(c, m->joint_names, 2, info))
                input_.writeFromNonRT(c);
            });
    auto pub = n->create_publisher<std_msgs::msg::Float64MultiArray>(
        "~/state", rclcpp::QoS(1));
    status_ = std::make_unique<
        realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>(
        pub);
    status_->msg_.data.resize(96, 0);
    auto cmd_js_pub = n->create_publisher<sensor_msgs::msg::JointState>(
        "~/command_joint_states", rclcpp::QoS(1));
    command_joint_state_pub_ = std::make_unique<
        realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(
        cmd_js_pub);
    command_joint_state_pub_->msg_.name = joints_;
    command_joint_state_pub_->msg_.position.assign(7, 0.0);
    command_joint_state_pub_->msg_.velocity.assign(7, 0.0);
    command_joint_state_pub_->msg_.effort.assign(7, 0.0);
    return CB::SUCCESS;
  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_node()->get_logger(), "configure: %s", e.what());
    return CB::ERROR;
  }
}
bool ForwardController::accept(Command &c,
                               const std::array<std::string, 7> &names,
                               size_t stream, const rclcpp::MessageInfo &info) {
  if (!active_ || guard_blocked_ || hw_paused_.load(std::memory_order_acquire) || !valid(c) ||
      !std::equal(names.begin(), names.end(), joints_.begin()) ||
      c.stamp <= 0) {
    ++rejected_;
    return false;
  }
  double now = get_node()->now().seconds();
  if (now - c.stamp > std::min(c.timeout, settings_.timeout) ||
      c.stamp - now > .01) {
    ++rejected_;
    return false;
  }
  if (!within_limits(c, settings_)) {
    ++rejected_;
    return false;
  }
  if (c.type != Input::Simple) {
    for (size_t i = 0; i < 7; ++i) {
      if ((mode_ != "speed" || velocity_law_ != "direct") &&
          (c.q[i] < dynamics_.lower()[i] || c.q[i] > dynamics_.upper()[i])) {
        ++rejected_;
        return false;
      }
    }
  }
  PublisherKey key{};
  key[0] = static_cast<uint8_t>(stream);
  const auto &gid = info.get_rmw_message_info().publisher_gid;
  std::copy(std::begin(gid.data), std::end(gid.data), key.begin() + 1);
  if (orders_.find(key) == orders_.end() && orders_.size() >= 64) {
    for (auto it = orders_.begin(); it != orders_.end();) {
      if (c.arrival - it->second.arrival > 1.0)
        it = orders_.erase(it);
      else
        ++it;
    }
    if (orders_.size() >= 64) {
      ++rejected_;
      return false;
    }
  }
  if (!orders_[key].accept(c)) {
    ++rejected_;
    return false;
  }
  return true;
}
bool ForwardController::within_limits(const Command &c, const Settings &s) const {
  if (c.type != Input::Reference && c.type != Input::Full)
    return true;
  for (size_t i = 0; i < 7; ++i) {
    if (s.velocity_limit && mode_ != "csp" && std::abs(c.dq[i]) > s.vmax[i])
      return false;
    if (s.acceleration_limit && mode_ == "mit" &&
        c.type == Input::Reference && std::abs(c.ddq[i]) > s.amax[i])
      return false;
  }
  return true;
}
controller_interface::InterfaceConfiguration
ForwardController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration c{
      controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const auto &j : joints_)
    for (const auto &i : interfaces_)
      c.names.push_back(j + "/" + i);
  return c;
}
controller_interface::InterfaceConfiguration
ForwardController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration c{
      controller_interface::interface_configuration_type::INDIVIDUAL, {}};
  for (const auto &j : joints_)
    c.names.push_back(j + "/position");
  if(guard_enabled_){c.names.push_back(joints_[0]+"/torque_guard_state");c.names.push_back(joints_[0]+"/torque_guard_event");}
  return c;
}
CB ForwardController::on_activate(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::mutex> lock(input_mutex_);
  feedforward_.reset();
  input_.writeFromNonRT(Command{});
  guard_was_blocked_=false;guard_blocked_=false;guard_source_boundary_=get_node()->now().seconds();
  const bool paused_at_activate = hw_paused_.load(std::memory_order_acquire);
  hw_was_paused_ = paused_at_activate;
  if(guard_enabled_){
    for(size_t i=0;i<2;++i){bool found=false;const auto name=joints_[0]+(i==0?"/torque_guard_state":"/torque_guard_event");
      for(size_t k=0;k<state_interfaces_.size();++k)if(state_interfaces_[k].get_name()==name){guard_indices_[i]=k;found=true;break;}
      if(!found)return CB::ERROR;
    }
  }
  const Settings s = *settings_buffer_.readFromRT();
  constexpr double kMaxBumplessPosDeltaRad = 0.15;
  for (size_t i = 0; i < 7; ++i) {
    for (size_t k = 0; k < interfaces_.size(); ++k) {
      bool found = false;
      for (size_t n = 0; n < command_interfaces_.size(); ++n)
        if (command_interfaces_[n].get_name() ==
            joints_[i] + "/" + interfaces_[k]) {
          cmd_idx_[i][k] = n;
          found = true;
          break;
        }
      if (!found)
        return CB::ERROR;
    }
    bool found = false;
    for (size_t n = 0; n < state_interfaces_.size(); ++n)
      if (state_interfaces_[n].get_name() == joints_[i] + "/position") {
        state_idx_[i] = n;
        found = true;
        break;
      }
    if (!found)
      return CB::ERROR;
    const double q_meas = state_interfaces_[state_idx_[i]].get_value();
    if (!std::isfinite(q_meas))
      return CB::ERROR;

    // Bumpless handoff: preserve previous controller's held position command (preserving
    // gravity-sag holding error Delta_q) if finite, within URDF bounds, and close to q_meas.
    // Skip bumpless handoff when reactivating out of hardware fault pause: always hold q_meas.
    double q_seed = q_meas;
    if (mode_ != "speed" && !paused_at_activate) {
      const double prev_cmd_q = command_interfaces_[cmd_idx_[i][0]].get_value();
      if (std::isfinite(prev_cmd_q) &&
          std::abs(prev_cmd_q - q_meas) <= kMaxBumplessPosDeltaRad &&
          prev_cmd_q >= dynamics_.lower()[i] - 1e-3 &&
          prev_cmd_q <= dynamics_.upper()[i] + 1e-3) {
        q_seed = std::clamp(prev_cmd_q, dynamics_.lower()[i], dynamics_.upper()[i]);
      }
    }
    q_[i] = q_seed;
    prev_q_[i] = q_[i];
    prev_dq_[i] = 0;
    write(i, 0, mode_ == "speed" ? 0 : q_[i]);
    if (mode_ == "mit") {
      const double prev_cmd_tau = command_interfaces_[cmd_idx_[i][2]].get_value();
      const double tau_cap = s.ff_limit ? std::min(s.ff_max[i], tmax_[i]) : tmax_[i];
      const double seed_tau =
          std::isfinite(prev_cmd_tau) ? std::clamp(prev_cmd_tau, -tau_cap, tau_cap) : 0.0;
      feedforward_.seed(i, seed_tau);
      write(i, 1, 0);
      write(i, 2, seed_tau);
      write(i, 3, s.kp[i]);
      write(i, 4, s.kd[i]);
    }
  }
  activation_ = steady();
  cmd_state_pub_accum_s_ = 0.0;
  active_ = true;
  return CB::SUCCESS;
}
void ForwardController::write(size_t i, size_t k, double v) {
  command_interfaces_[cmd_idx_[i][k]].set_value(v);
}
CB ForwardController::on_deactivate(const rclcpp_lifecycle::State &) {
  std::lock_guard<std::mutex> lock(input_mutex_);
  active_ = false;
  input_.writeFromNonRT(Command{});
  feedforward_.reset();
  for (size_t i = 0; i < 7; ++i) {
    if (mode_ == "speed")
      write(i, 0, 0);
    if (mode_ == "mit") {
      // Zero velocity only; preserve held position, effort (gravity feedforward), and
      // kp/kd in command_interfaces_ for bumpless handoff to the incoming controller.
      write(i, 1, 0);
    }
  }
  return CB::SUCCESS;
}
controller_interface::return_type
ForwardController::update(const rclcpp::Time &time,
                          const rclcpp::Duration &period) {
  const Settings s = *settings_buffer_.readFromRT();
  const Command c = *input_.readFromRT();
  double now = steady(), dt = period.seconds();
  if (!std::isfinite(dt) || dt <= 0 || dt > .1)
    dt = .004;
  bool ok =
      c.arrival >= activation_ && fresh(c, now, time.seconds(), s.timeout) &&
      within_limits(c, s);
  // Revalidate held references against this cycle's settings: tightening a
  // limit must also affect a command accepted before the parameter update.
  Values v{}, a{}, tau{}, measured_q{}, ff_capped{}, ff_shaped{};
  for (size_t i = 0; i < 7; ++i) {
    measured_q[i] = state_interfaces_[state_idx_[i]].get_value();
    if (!std::isfinite(measured_q[i]))
      return controller_interface::return_type::ERROR;
  }
  const bool hw_paused = hw_paused_.load(std::memory_order_acquire);
  if (hw_paused || hw_was_paused_) {
    q_ = measured_q;
    prev_q_ = measured_q;
    prev_dq_.fill(0);
    feedforward_.reset();
    activation_ = now;
    guard_source_boundary_ = time.seconds();
    ok = false;
    hw_was_paused_ = hw_paused;
  }
  if(guard_enabled_){
    const double state=state_interfaces_[guard_indices_[0]].get_value();
    const bool blocked=!std::isfinite(state)||(state>=3&&state!=6);
    guard_blocked_=blocked;
    if(blocked||guard_was_blocked_){
      q_=measured_q;prev_q_=measured_q;prev_dq_.fill(0);feedforward_.reset();activation_=now;
      guard_source_boundary_=time.seconds();ok=false;
    }
    if(c.type!=Input::Simple&&c.stamp<guard_source_boundary_)ok=false;
    guard_was_blocked_=blocked;
  }
  for (size_t i = 0; i < 7; ++i) {
    const double measured = measured_q[i];
    if (ok) {
      if (mode_ != "speed" || c.type != Input::Simple) {
        double requested =
            std::clamp(c.q[i], dynamics_.lower()[i], dynamics_.upper()[i]);
        if (c.type == Input::Simple && s.velocity_limit)
          requested = prev_q_[i] + std::clamp(requested - prev_q_[i],
                                              -s.vmax[i] * dt, s.vmax[i] * dt);
        if (c.type == Input::Simple && s.acceleration_limit &&
            q_only_derivatives_ == "difference") {
          double dv = (requested - prev_q_[i]) / dt - prev_dq_[i];
          requested = prev_q_[i] + (prev_dq_[i] + std::clamp(dv, -s.amax[i] * dt,
                                                             s.amax[i] * dt)) *
                                       dt;
        }
        q_[i] =
            std::clamp(requested, dynamics_.lower()[i], dynamics_.upper()[i]);
      }
      v[i] = c.dq[i];
      a[i] = c.ddq[i];
      if (c.type == Input::Simple && mode_ != "speed" &&
          q_only_derivatives_ == "difference") {
        v[i] = (q_[i] - prev_q_[i]) / dt;
        a[i] = (v[i] - prev_dq_[i]) / dt;
      }
      // Reference/full packets were validated atomically: preserve their
      // q/dq/ddq. Simple position derivatives follow the limited q trajectory.
      if (c.type == Input::Simple && mode_ == "speed" && s.velocity_limit)
        v[i] = std::clamp(v[i], -s.vmax[i], s.vmax[i]);
    }
    if (mode_ == "speed") {
      double cmd = ok ? v[i] : 0;
      if (ok && c.type == Input::Reference &&
          velocity_law_ == "reference_plus_position_error")
        cmd += s.kout * (q_[i] - measured);
      write(i, 0, s.velocity_limit ? std::clamp(cmd, -s.vmax[i], s.vmax[i]) : cmd);
    }
  }
  if (mode_ == "mit") {
    if (ok && c.type == Input::Full)
      tau = c.effort;
    else if (s.rnea) {
      dynamics_.gravity(s.gravity);
      tau = dynamics_.compute(q_, v, a);
      for (auto &t : tau)
        t *= s.scale;
    }
    if (!finite(tau))
      return controller_interface::return_type::ERROR;
    for (size_t i = 0; i < 7; ++i) {
      write(i, 0, q_[i]);
      write(i, 1, v[i]);
      write(i, 2, feedforward_.step(i, tau[i], dt, !(ok && c.type == Input::Full),
                                  s.ff_limit, s.ff_max[i], s.ff_slew, s.ff_rate[i],
                                  tmax_[i], ff_capped[i], ff_shaped[i]));
      write(i, 3, ok && c.type == Input::Full ? c.kp[i] : s.kp[i]);
      write(i, 4, ok && c.type == Input::Full ? c.kd[i] : s.kd[i]);
    }
  } else if (mode_ == "csp")
    for (size_t i = 0; i < 7; ++i)
      write(i, 0, q_[i]);
  prev_q_ = q_;
  prev_dq_ = v;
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
          js.position[i] = q_[i];
          js.velocity[i] = mode_ == "speed"
                               ? command_interfaces_[cmd_idx_[i][0]].get_value()
                               : v[i];
          js.effort[i] = mode_ == "mit"
                             ? command_interfaces_[cmd_idx_[i][2]].get_value()
                             : 0.0;
        }
        command_joint_state_pub_->unlockAndPublish();
      }
    }
  }
  if (++ticks_ % 5 == 0 && status_ && status_->trylock()) {
    auto &d = status_->msg_.data;
    d[0] = 1;
    d[1] = mode_ == "mit" ? 0 : (mode_ == "csp" ? 1 : 2);
    d[2] = ok;
    d[3] = static_cast<int>(c.type);
    d[4] = c.sequence;
    d[5] = c.arrival > 0 ? now - c.arrival : -1;
    d[6] = rejected_.load();
    d[7] = s.scale;
    for (size_t i = 0; i < 7; ++i) {
      d[8 + i] = q_[i];
      d[15 + i] = v[i];
      d[22 + i] = a[i];
      d[29 + i] = tau[i];
      d[80 + i] = ff_capped[i];
      d[87 + i] = ff_shaped[i];
      d[64 + i] =
          mode_ == "mit" ? command_interfaces_[cmd_idx_[i][2]].get_value() : 0;
      d[72 + i] = mode_ == "speed"
                      ? command_interfaces_[cmd_idx_[i][0]].get_value()
                      : (mode_ == "mit" ? v[i] : 0);
      d[36 + i] = measured_q[i];
      d[43 + i] =
          mode_ == "mit" ? command_interfaces_[cmd_idx_[i][3]].get_value() : 0;
      d[50 + i] =
          mode_ == "mit" ? command_interfaces_[cmd_idx_[i][4]].get_value() : 0;
    }
    d[57] =
        ok && c.type == Input::Full ? 1 : (mode_ == "mit" && s.rnea ? 2 : 0);
    d[58] = dt;
    d[59] = 0;
    d[60] = c.stamp;
    // Clock domains stay explicit: controller-manager ROS tick time and
    // same-host steady-clock update-entry/command-reception times. These
    // sample the controller's reference application, not CAN transmission.
    d[61] = time.seconds();
    d[62] = now;
    d[63] = c.arrival;
    d[94] = s.ff_limit;
    d[95] = s.ff_slew;
    for (size_t i = 0; i < 7; ++i)
      if (std::abs(tau[i]) > tmax_[i])
        d[59] += 1;
    status_->unlockAndPublish();
  }
  return controller_interface::return_type::OK;
}
} // namespace openarmx_forward_controller
PLUGINLIB_EXPORT_CLASS(openarmx_forward_controller::ForwardController,
                       controller_interface::ControllerInterface)
