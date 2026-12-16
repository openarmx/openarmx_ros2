#include "openarmx_hardware/torque_guard_runtime.hpp"
#include <limits>
#include <random>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <sstream>
namespace openarmx_hardware {
using namespace openarmx_control_core;
double TorqueGuardRuntime::steady() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
void TorqueGuardRuntime::configure(const hardware_interface::HardwareInfo &info,
                                   const rclcpp::Node::SharedPtr &node) {
  node_ = node;
  auto text = [&](const std::string &key, const std::string &fallback) {
    auto i = info.hardware_parameters.find(key);
    return i == info.hardware_parameters.end() ? fallback : i->second;
  };
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  auto number = [&](const std::string &name, double fallback) {
    const auto raw = text(name, std::to_string(fallback));
    size_t used = 0;
    double v = std::stod(raw, &used);
    if (used != raw.size() || !std::isfinite(v))
      throw std::invalid_argument(name);
    node_->declare_parameter(name, v, descriptor);
    return v;
  };
  auto array = [&](const std::string &name, Seven defaults) {
    auto raw = text(name, "");
    if (!raw.empty()) {
      for (auto &c : raw)
        if (c == ',' || c == '[' || c == ']')
          c = ' ';
      std::istringstream input(raw);
      for (auto &v : defaults)
        if (!(input >> v) || !std::isfinite(v) || v <= 0)
          throw std::invalid_argument(name);
      std::string extra;
      if (input >> extra)
        throw std::invalid_argument(name);
    }
    node_->declare_parameter(
        name, std::vector<double>(defaults.begin(), defaults.end()),
        descriptor);
    return defaults;
  };
  auto boolean = [&](const std::string &name, bool fallback) {
    const auto raw = text(name, fallback ? "true" : "false");
    if (raw != "true" && raw != "false")
      throw std::invalid_argument(name);
    const bool value = raw == "true";
    node_->declare_parameter(name, value, descriptor);
    return value;
  };
  auto &c = guard_.config;
  c.enabled = boolean("torque_guard_enable", false);
  c.limit = array("torque_guard_limit_nm", c.limit);
  c.trip = number("torque_guard_trip_ratio", c.trip);
  c.release = number("torque_guard_release_ratio", c.release);
  c.trip_s = number("torque_guard_trip_duration_s", c.trip_s);
  c.release_s = number("torque_guard_release_duration_s", c.release_s);
  c.feedback_s = number("torque_guard_feedback_timeout_s", c.feedback_s);
  c.stopped_velocity =
      number("torque_guard_stopped_velocity_rad_s", c.stopped_velocity);
  c.stop_s = number("torque_guard_stop_timeout_s", c.stop_s);
  brake_.amax = array("torque_guard_stop_acceleration", brake_.amax);
  brake_.vmax = array("torque_guard_stop_velocity", brake_.vmax);
  hold_kp_ = array("torque_guard_hold_kp", hold_kp_);
  hold_kd_ = array("torque_guard_hold_kd", hold_kd_);
  ff_max_ = array("torque_guard_feedforward_limit", ff_max_);
  output_max_ = array("torque_guard_output_limit_nm", output_max_);
  const Seven kp_max{5000, 5000, 5000, 5000, 500, 500, 500},
      kd_max{100, 100, 100, 100, 5, 5, 5},
      effort_max{120, 120, 60, 60, 14, 14, 14},
      velocity_max{15, 15, 20, 20, 33, 33, 33};
  for (size_t i = 0; i < 7; ++i)
    if (hold_kp_[i] > kp_max[i] || hold_kd_[i] > kd_max[i] ||
        ff_max_[i] > effort_max[i] || output_max_[i] > effort_max[i] ||
        brake_.vmax[i] > velocity_max[i])
      throw std::invalid_argument(
          "protection command exceeds motor protocol range");
  ff_scale_ = number("torque_guard_feedforward_scale", .8);
  if (ff_scale_ < 0 || ff_scale_ > 2)
    throw std::invalid_argument("invalid guard scale");
  rnea_ = boolean("torque_guard_rnea_enable", true);
  c.validate();
  arm_ = text("arm_prefix", "");
  mode_ = text("control_mode", "mit");
  if (c.enabled && mode_ != "csp" && mode_ != "mit")
    throw std::invalid_argument("torque guard supports MIT/CSP only");
  // Runtime motor-fault holding also needs this model setting when the
  // optional overload guard is disabled.
  std::array<double, 3> gravity{0, 0, -9.81};
  std::istringstream gravity_values(text("torque_guard_gravity", "0 0 -9.81"));
  for (auto &v : gravity)
    if (!(gravity_values >> v) || !std::isfinite(v))
      throw std::invalid_argument("torque_guard_gravity");
  std::string gravity_extra;
  if (gravity_values >> gravity_extra)
    throw std::invalid_argument("torque_guard_gravity");
  node_->declare_parameter(
      "torque_guard_gravity",
      std::vector<double>(gravity.begin(), gravity.end()), descriptor);
  if (c.enabled) {
    std::vector<std::string> joints;
    if (arm_ != "left_" && arm_ != "right_")
      throw std::invalid_argument(
          "guard requires explicit left_/right_ arm prefix");
    for (size_t i = 0; i < 7; ++i) {
      const auto expected =
          "openarmx_" + arm_ + "joint" + std::to_string(i + 1);
      if (info.joints.at(i).name != expected)
        throw std::invalid_argument(
            "guard joint ordering does not match motor IDs: " + expected);
      joints.push_back(expected);
    }
    dynamics_.configure(info.original_xml, joints, gravity);
    brake_.lower = dynamics_.lower();
    brake_.upper = dynamics_.upper();
  }
  instance_ = std::to_string(std::random_device{}()) + "-" +
              std::to_string(static_cast<uint64_t>(steady() * 1e9));
  guard_.reset(steady());
  snapshot(steady());
  publisher_ = node_->create_publisher<Status>(
      "~/torque_guard_status", rclcpp::QoS(1).reliable().transient_local());
  service_ = node_->create_service<Control>(
      "~/torque_guard_control",
      [this](const Control::Request::SharedPtr request,
             Control::Response::SharedPtr response) {
        if (request->instance_id != instance_) {
          response->message = "instance mismatch";
          return;
        }
        Status current;
        {
          std::lock_guard<std::mutex> lock(snapshot_mutex_);
          current = snapshot_;
        }
        if (request->operation == Control::Request::HEARTBEAT) {
          heartbeat_.store(steady());
          response->accepted = true;
          response->message = "heartbeat";
          return;
        }
        if (request->event_id != current.event_id) {
          response->message = "event mismatch";
          return;
        }
        if (request->operation == Control::Request::LINKED_STOP) {
          linked_ = true;
          response->accepted = true;
        } else if (request->operation == Control::Request::CLEANUP_CONFIRMED &&
                   current.state >= Status::STOPPING &&
                   current.state != Status::LOCKED &&
                   current.state != Status::READY) {
          cleanup_ = request->event_id;
          response->accepted = true;
        } else if (request->operation == Control::Request::RELEASE &&
                   current.state == Status::RECOVERY &&
                   current.physically_ready && current.cleanup_confirmed) {
          release_ = request->event_id;
          response->accepted = true;
        }
        response->message = response->accepted
                                ? "queued; wait for applied status"
                                : "conditions not satisfied";
      });
  snapshot_.instance_id = instance_;
  snapshot_.arm = arm_;
  snapshot_.control_mode = mode_;
  timer_ = node_->create_wall_timer(std::chrono::milliseconds(50), [this]() {
    Status message;
    std::array<TorqueGuard::StopObservation, 7> stop_observations;
    bool reference_done;
    {
      std::lock_guard<std::mutex> lock(snapshot_mutex_);
      message = snapshot_;
      stop_observations = stop_observations_;
      reference_done = stop_reference_done_;
    }
    message.stamp = node_->now();
    const auto age = steady() - message.sample_steady_s;
    if (age > guard_.config.feedback_s) {
      message.feedback_valid = false;
      message.physically_ready = false;
    }
    for (auto &v : message.feedback_age_s)
      v += std::max(0., age);
    if (message.state != last_logged_state_ ||
        message.event_id != last_logged_event_) {
      RCLCPP_WARN(
          node_->get_logger(),
          "Torque guard state=%u reason=%u event=%lu J%d torque=%.3f Nm",
          message.state, message.reason, message.event_id,
          message.trigger_joint, message.trigger_torque_nm);
      if (message.state == Status::LOCKED &&
          message.reason == static_cast<uint8_t>(GuardReason::StopTimeout)) {
        RCLCPP_ERROR(node_->get_logger(),
            "Torque guard STOP_TIMEOUT arm=%s event=%lu: stop not confirmed; "
            "original trigger J%d is not necessarily the moving joint; "
            "stop_reference_done=%s. Automatic recovery forbidden.",
            arm_.c_str(), message.event_id, message.trigger_joint,
            reference_done ? "true" : "false");
        for (size_t i = 0; i < stop_observations.size(); ++i) {
          const auto &d = stop_observations[i];
          if (!d.stopped) {
            RCLCPP_ERROR(node_->get_logger(),
                "Torque guard stop detail J%zu: history_ready=%s samples=%zu "
                "window=%.6f s median_abs_dq=%.6f rad/s "
                "position_range=%.6f rad; required median_abs_dq<%.6f rad/s "
                "and position_range<%.6f rad. Snapshot at lock transition.",
                i + 1, d.history_ready ? "true" : "false", d.samples,
                d.duration_s, d.median_abs_velocity, d.position_range,
                guard_.config.stopped_velocity,
                guard_.config.stopped_velocity * d.duration_s);
          }
        }
      }
      last_logged_state_ = message.state;
      last_logged_event_ = message.event_id;
    }
    publisher_->publish(message);
  });
}
bool TorqueGuardRuntime::activation_position_valid(
    const Seven &q, size_t &invalid_joint) const {
  if (!enabled()) return true;
  for (size_t i = 0; i < 7; ++i) {
    if (!std::isfinite(q[i]) ||
        q[i] < brake_.lower[i] - StopReference::kPositionTolerance ||
        q[i] > brake_.upper[i] + StopReference::kPositionTolerance) {
      invalid_joint = i;
      return false;
    }
  }
  return true;
}
void TorqueGuardRuntime::activate() {
  if (!ever_active_) {
    guard_.reset(steady());
    brake_event_ = 0;
  } else
    guard_.lock(steady(), GuardReason::Coordinator);
  ever_active_ = true;
  active_ = true;
  heartbeat_ = steady();
  cleanup_ = 0;
  release_ = 0;
  linked_ = false;
}
void TorqueGuardRuntime::observe(const GuardSample &s, double now,
                                 bool motor_fault_paused) {
  sample_ = s;
  if (!active_) {
    snapshot(now);
    return;
  }
  guard_.heartbeat(heartbeat_.load());
  if (motor_fault_paused && guard_.state != GuardState::Locked) {
    guard_.lock(now, GuardReason::MotorFault);
    // The first cause may belong to J8 or the other arm. Do not relabel a
    // previous overload joint as the failed motor; safety_alert carries the
    // exact arm, joint and fault mask from the shared first-cause latch.
    guard_.joint = -1;
    guard_.trip_torque = 0;
  }
  if (linked_.exchange(false))
    guard_.stop(now, GuardReason::LinkedArm);
  guard_.update(s, now, brake_event_ == guard_.event && brake_.done());
  if (guard_.blocked() && brake_event_ != guard_.event) {
    brake_.reset(s.q, s.dq);
    brake_event_ = guard_.event;
    if (!brake_.valid) {
      brake_.dq.fill(0);
      brake_.ddq.fill(0);
      guard_.lock(now, GuardReason::InvalidReference);
    }
  }
  if (cleanup_.load())
    guard_.acknowledge(cleanup_.load());
  if (release_.exchange(0) == guard_.event && guard_.event)
    guard_.release(guard_.event);
  state_interface = static_cast<double>(guard_.state);
  event_interface = static_cast<double>(guard_.event);
  snapshot(now);
}
bool TorqueGuardRuntime::output(double dt, Seven &q, Seven &v, Seven &tau,
                                Seven &kp, Seven &kd) {
  if (!active_ || !guard_.blocked())
    return false;
  if (brake_.valid)
    brake_.step(dt);
  if (!brake_.valid) {
    brake_.dq.fill(0);
    brake_.ddq.fill(0);
    guard_.lock(steady(), GuardReason::JointLimit);
  }
  q = brake_.q;
  v = brake_.dq;
  kp = hold_kp_;
  kd = hold_kd_;
  tau.fill(0);
  if (mode_ == "mit") {
    // Bound the ideal MIT sum, not only feedforward. Reserve independent
    // budgets for RNEA and damping, and project position error into the rest.
    // Kp is retained; damping is capped only when necessary. Model/encoder
    // error and firmware quantisation still require physical verification.
    for (size_t i = 0; i < 7; ++i) {
      const auto ff_budget = std::min(ff_max_[i], output_max_[i] / 3.);
      const auto damping_budget = output_max_[i] / 3.;
      const auto error = v[i] - sample_.dq[i];
      if (std::abs(error) > 1e-12)
        kd[i] = std::min(kd[i], damping_budget / std::abs(error));
      const auto position_budget =
          output_max_[i] - ff_budget - std::abs(kd[i] * error);
      const auto excursion = position_budget / kp[i];
      const auto lo = std::max(brake_.lower[i], sample_.q[i] - excursion),
                 hi = std::min(brake_.upper[i], sample_.q[i] + excursion);
      if (!std::isfinite(lo) || !std::isfinite(hi) || lo > hi)
        throw std::runtime_error(
            "cannot form bounded MIT hold inside joint limits");
      q[i] = std::clamp(q[i], lo, hi);
    }
  }
  if (mode_ == "mit" && rnea_)
    tau = dynamics_.compute(q, v, brake_.ddq);
  for (size_t i = 0; i < 7; ++i) {
    const auto bound =
        mode_ == "mit" ? std::min(ff_max_[i], output_max_[i] / 3.) : ff_max_[i];
    tau[i] = std::clamp(tau[i] * ff_scale_, -bound, bound);
    if (!std::isfinite(q[i]) || !std::isfinite(tau[i]))
      throw std::runtime_error("nonfinite protection reference");
  }
  return true;
}
void TorqueGuardRuntime::snapshot(double now) {
  std::unique_lock<std::mutex> lock(snapshot_mutex_, std::try_to_lock);
  if (!lock.owns_lock())
    return;
  auto &m = snapshot_;
  if (m.state != static_cast<uint8_t>(guard_.state) || m.event_id != guard_.event) {
    stop_observations_ = guard_.stop_observations();
    stop_reference_done_ = brake_.done();
  }
  m.enabled = guard_.config.enabled;
  m.state = static_cast<uint8_t>(guard_.state);
  m.reason = static_cast<uint8_t>(guard_.reason);
  m.event_id = guard_.event;
  m.trigger_joint = guard_.joint < 0 ? 0 : guard_.joint + 1;
  m.trigger_torque_nm = guard_.trip_torque;
  m.trigger_steady_s = guard_.triggered;
  m.recovery_elapsed_s = guard_.recovery_elapsed;
  m.physically_ready = guard_.physically_ready;
  m.cleanup_confirmed = guard_.cleanup;
  m.stopped = brake_.done() && guard_.measured_stopped;
  m.sample_steady_s = now;
  m.trip_ratio = guard_.config.trip;
  m.release_ratio = guard_.config.release;
  m.trip_duration_s = guard_.config.trip_s;
  m.release_duration_s = guard_.config.release_s;
  m.limit_nm = guard_.config.limit;
  m.torque_nm = sample_.tau;
  m.feedback_valid = true;
  for (size_t i = 0; i < 7; ++i) {
    m.feedback_age_s[i] =
        sample_.received[i] > 0 ? now - sample_.received[i] : 1e9;
    m.feedback_valid = m.feedback_valid && sample_.sequence[i] > 0 &&
                       m.feedback_age_s[i] >= 0 &&
                       m.feedback_age_s[i] <= guard_.config.feedback_s &&
                       sample_.running[i] && !sample_.fault[i];
  }
}
} // namespace openarmx_hardware
