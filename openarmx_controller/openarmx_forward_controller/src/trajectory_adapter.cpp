// MIT trajectory action adapter using the official JTC interpolation library.
#include "openarmx_forward_controller/dynamics.hpp"
#include "openarmx_forward_controller/spline_limits.hpp"
#include <algorithm>
#include <chrono>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <joint_trajectory_controller/trajectory.hpp>
#include <memory>
#include <openarmx_interfaces/msg/joint_reference7.hpp>
#include <openarmx_interfaces/msg/torque_guard_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <set>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
using Action = control_msgs::action::FollowJointTrajectory;
using Handle = rclcpp_action::ServerGoalHandle<Action>;
using Point = trajectory_msgs::msg::JointTrajectoryPoint;
using openarmx_forward_controller::Values;
class Adapter : public rclcpp::Node {
  std::string side_;
  bool guard_enabled_{false},guard_allowed_{false};double guard_arrival_{0};
  rclcpp::Subscription<openarmx_interfaces::msg::TorqueGuardStatus>::SharedPtr guard_sub_;
  bool fault_paused_{false};
  std::string fault_pause_reason_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr safety_sub_;
  std::vector<std::string> names_;
  std::unique_ptr<openarmx_forward_controller::Dynamics> model_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp::Publisher<openarmx_interfaces::msg::JointReference7>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr executor_;
  Values vmax_{}, amax_{};
  bool acceleration_limit_ = false, executor_ready_ = false;
  bool trajectory_retime_ = false;
  double executor_arrival_ = 0, executor_stamp_ = 0, first_send_ = 0;
  bool executor_reference_ = false;
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<Handle> goal_;
  std::unique_ptr<joint_trajectory_controller::Trajectory> trajectory_;
  Values measured_{}, velocity_{}, last_{}, path_{}, target_{}, goal_v_{};
  bool have_state_ = false;
  double received_ = 0, stamp_ = 0, start_ = 0, end_ = 0, allowance_ = .5,
         timeout_ = .05, rate_ = 250;
  double start_bound_tolerance_ = 0.003490658503988659; // 0.2 degrees
  static constexpr double kWaypointBoundRoundoff = 1e-6; // ~0.00006 deg floating-point roundoff tolerance
  static constexpr double kSplineOvershootClampMargin = 5e-3; // flatten numerical spline overshoot on boundary-grazing segments
  uint64_t sequence_ = 0;
  Point sample_;
  std::string model_xml_;
  static double steady() {
    return std::chrono::duration<double>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }
  bool fresh() const {
    return have_state_ && steady() - received_ <= timeout_ &&
           now().seconds() - stamp_ <= timeout_ &&
           stamp_ - now().seconds() <= .01;
  }
  bool executor_fresh() const {
    return executor_ready_ && steady() - executor_arrival_ < .15;
  }
  bool validate(const Action::Goal &g) {
    if (fault_paused_) return false;
    if(guard_enabled_&&(!guard_allowed_||steady()-guard_arrival_>.5))return false;
    if (g.trajectory.header.stamp.sec < 0 ||
        g.trajectory.header.stamp.nanosec >= 1000000000u ||
        !g.multi_dof_trajectory.joint_names.empty() ||
        !g.multi_dof_trajectory.points.empty() ||
        !g.component_path_tolerance.empty() ||
        !g.component_goal_tolerance.empty())
      return false;
    if (!model_ || !fresh() || !executor_fresh() ||
        g.trajectory.joint_names != names_ || g.trajectory.points.empty())
      return false;
    // Permit bounded encoder drift at the measured start only. Requested and
    // interpolated command positions still obey the exact URDF limits.
    for (size_t i = 0; i < 7; ++i) {
      if (measured_[i] < model_->lower()[i] - start_bound_tolerance_ ||
          measured_[i] > model_->upper()[i] + start_bound_tolerance_) {
        RCLCPP_WARN(get_logger(),
          "Trajectory rejected: measured %s=%.9f rad outside [%.9f, %.9f] plus start tolerance %.9f; verify initial pose/calibration",
          names_[i].c_str(), measured_[i], model_->lower()[i], model_->upper()[i], start_bound_tolerance_);
        return false;
      }
    }
    double header = rclcpp::Time(g.trajectory.header.stamp).seconds();
    if (header > 0 && header < now().seconds() - .02)
      return false;
    double previous = -1;
    int spec = -1;
    Values previous_excursion{};
    std::array<bool, 7> recovering{};
    std::array<int, 7> recovery_side{};
    for (size_t i=0;i<7;++i) {
      previous_excursion[i]=std::max({model_->lower()[i]-measured_[i], measured_[i]-model_->upper()[i], 0.});
      recovering[i]=previous_excursion[i]>0;
      recovery_side[i]=measured_[i]<model_->lower()[i] ? -1 :
                        (measured_[i]>model_->upper()[i] ? 1 : 0);
    }
    for (const auto &p : g.trajectory.points) {
      double t = rclcpp::Duration(p.time_from_start).seconds();
      int current =
          !p.accelerations.empty() ? 2 : (!p.velocities.empty() ? 1 : 0);
      if (p.positions.size() != 7 ||
          (!p.velocities.empty() && p.velocities.size() != 7) ||
          (!p.accelerations.empty() && p.accelerations.size() != 7) ||
          (!p.accelerations.empty() && p.velocities.empty()) ||
          !p.effort.empty() || t < 0 || t <= previous ||
          (spec >= 0 && current != spec))
        return false;
      for (size_t i = 0; i < 7; ++i) {
        // MoveIt can retain several slightly out-of-bounds initial samples.
        // Permit only a monotonic recovery prefix from the measured excursion.
        // A t=0 plan snapshot may differ from current feedback by bounded
        // encoder jitter; anchor the prefix to that snapshot, not a newer bin.
        // after first reaching the bound all waypoints, including the final
        // goal, must be inside. The prefix is projected before interpolation.
        const double raw_excursion=std::max({model_->lower()[i]-p.positions[i], p.positions[i]-model_->upper()[i], 0.});
        const double excursion = raw_excursion <= kWaypointBoundRoundoff ? 0. : raw_excursion;
        if (&p == &g.trajectory.points.front() && t == 0 && excursion > 0 &&
            excursion <= start_bound_tolerance_ &&
            std::abs(p.positions[i]-measured_[i]) <= start_bound_tolerance_) {
          previous_excursion[i]=excursion;
          recovering[i]=true;
          recovery_side[i]=p.positions[i]<model_->lower()[i] ? -1 : 1;
        }
        const bool same_side=(recovery_side[i]<0 && p.positions[i]<model_->lower()[i]) ||
                             (recovery_side[i]>0 && p.positions[i]>model_->upper()[i]);
        const bool recovery= excursion>0 && recovering[i] && same_side &&
          &p != &g.trajectory.points.back() && excursion <= start_bound_tolerance_ &&
          excursion <= previous_excursion[i]+1e-12;
        if (!std::isfinite(p.positions[i]) || (excursion>0 && !recovery)) {
          RCLCPP_WARN(get_logger(), "Trajectory waypoint rejected: %s q=%.9f t=%.9f limits=[%.9f,%.9f]; not a bounded start-recovery prefix", names_[i].c_str(), p.positions[i], t, model_->lower()[i], model_->upper()[i]);
          return false;
        }
        if (excursion==0) recovering[i]=false;
        previous_excursion[i]=excursion;
        if (current >= 1 && (!std::isfinite(p.velocities[i]) ||
                             std::abs(p.velocities[i]) > vmax_[i])) {
          RCLCPP_WARN(get_logger(), "Trajectory waypoint rejected: %s v=%.6f exceeds max_velocity %.6f at t=%.6f",
                      names_[i].c_str(), p.velocities[i], vmax_[i], t);
          return false;
        }
        if (current == 2 &&
            (!std::isfinite(p.accelerations[i]) ||
             (acceleration_limit_ && std::abs(p.accelerations[i]) > amax_[i]))) {
          RCLCPP_WARN(get_logger(), "Trajectory waypoint rejected: %s a=%.6f exceeds max_acceleration %.6f at t=%.6f",
                      names_[i].c_str(), p.accelerations[i], amax_[i], t);
          return false;
        }
      }
      previous = t;
      spec = current;
    }
    for (const auto &list : {g.path_tolerance, g.goal_tolerance}) {
      std::set<std::string> seen;
      for (const auto &t : list) {
        if (!seen.insert(t.name).second ||
            std::find(names_.begin(), names_.end(), t.name) == names_.end() ||
            !std::isfinite(t.position) || !std::isfinite(t.velocity) ||
            !std::isfinite(t.acceleration) || t.position < -1 ||
            t.velocity < -1 || t.acceleration < -1 || t.acceleration > 0 ||
            t.velocity > 0)
          return false;
      }
    }
    return rclcpp::Duration(g.goal_time_tolerance).seconds() >= 0;
  }
  void send(bool active, const Point &p) {
    openarmx_interfaces::msg::JointReference7 m;
    m.source_stamp = now();
    m.sequence = ++sequence_;
    m.active = active;
    m.validity_timeout_s = .1;
    for (size_t i = 0; i < 7; ++i) {
      m.joint_names[i] = names_[i];
      m.position[i] = p.positions.size() == 7 ? p.positions[i] : last_[i];
      m.velocity[i] = p.velocities.size() == 7 ? p.velocities[i] : 0;
      m.acceleration[i] = p.accelerations.size() == 7 ? p.accelerations[i] : 0;
      last_[i] = m.position[i];
    }
    pub_->publish(m);
  }
  void finish(int code, const std::string &why, bool success = false) {
    if (!goal_)
      return;
    Point hold;
    hold.positions.assign(last_.begin(), last_.end());
    send(false, hold);
    auto result = std::make_shared<Action::Result>();
    result->error_code = code;
    result->error_string = why;
    if (goal_->is_canceling())
      goal_->canceled(result);
    else if (success)
      goal_->succeed(result);
    else
      goal_->abort(result);
    goal_.reset();
    trajectory_.reset();
  }
  void accepted(std::shared_ptr<Handle> g) {
    if (goal_)
      finish(Action::Result::INVALID_GOAL, "Replaced by newer trajectory");
    goal_ = g;
    first_send_ = steady();
    auto request = g->get_goal();
    auto msg = std::make_shared<trajectory_msgs::msg::JointTrajectory>(
        request->trajectory);
    std::array<bool, 7> projected_axis{};
    for (const auto &point : msg->points)
      for (size_t i = 0; i < 7; ++i)
        projected_axis[i] = projected_axis[i] ||
          point.positions[i] < model_->lower()[i] ||
          point.positions[i] > model_->upper()[i];
    for (auto &initial : msg->points) {
      for (size_t i = 0; i < 7; ++i) {
        double bounded = std::clamp(initial.positions[i], model_->lower()[i], model_->upper()[i]);
        // Project the whole recovery plateau, including its in-bound endpoint.
        // Nonzero endpoint acceleration on a constant bound creates a quintic
        // excursion even when every waypoint position itself is legal.
        const bool recovery_boundary = projected_axis[i] &&
          (std::abs(bounded-model_->lower()[i]) <= 1e-12 ||
           std::abs(bounded-model_->upper()[i]) <= 1e-12);
        if (recovery_boundary)
          bounded = std::abs(bounded-model_->lower()[i]) <= 1e-12 ?
            model_->lower()[i] : model_->upper()[i];
        if (bounded != initial.positions[i] || recovery_boundary) {
          initial.positions[i] = bounded;
          if (!initial.velocities.empty()) initial.velocities[i] = 0;
          if (!initial.accelerations.empty()) initial.accelerations[i] = 0;
        }
      }
    }
    start_ = rclcpp::Time(msg->header.stamp).seconds();
    if (start_ <= 0)
      start_ = now().seconds();
    msg->header.stamp = rclcpp::Time(static_cast<int64_t>(start_ * 1e9));
    end_ =
        start_ + rclcpp::Duration(msg->points.back().time_from_start).seconds();
    allowance_ = rclcpp::Duration(request->goal_time_tolerance).seconds();
    if (allowance_ == 0)
      allowance_ = .5;
    path_.fill(.3);
    target_.fill(.02);
    goal_v_.fill(0);
    for (const auto &t : request->path_tolerance) {
      auto i = std::distance(names_.begin(),
                             std::find(names_.begin(), names_.end(), t.name));
      if (t.position != 0)
        path_[i] = t.position;
    }
    for (const auto &t : request->goal_tolerance) {
      auto i = std::distance(names_.begin(),
                             std::find(names_.begin(), names_.end(), t.name));
      if (t.position != 0)
        target_[i] = t.position;
    }
    Point before;
    before.positions.assign(measured_.begin(), measured_.end());
    if (!msg->points.front().velocities.empty())
      before.velocities.assign(velocity_.begin(), velocity_.end());
    if (!msg->points.front().accelerations.empty())
      before.accelerations.assign(7, 0);
    for (size_t i = 0; i < 7; ++i) {
      const double bounded = std::clamp(before.positions[i], model_->lower()[i], model_->upper()[i]);
      if (bounded != before.positions[i]) {
        RCLCPP_INFO(get_logger(), "Project measured start %s from %.9f to %.9f rad within configured tolerance",
                    names_[i].c_str(), before.positions[i], bounded);
        before.positions[i] = bounded;
        if (!before.velocities.empty()) before.velocities[i] = 0;
      }
    }
    // Flatten small quintic/cubic spline overshoots caused by MoveIt waypoints
    // grazing exact URDF position limits. Waypoints themselves are already in
    // [lower, upper]; only endpoint derivatives on boundary-grazing segments
    // are damped so the continuous 250 Hz spline stays inside exact limits.
    size_t flattened_segments = 0;
    for (int pass = 0; pass < 3; ++pass) {
      bool any_changed = false;
      double prev_t = 0.0;
      for (size_t idx = 0; idx < msg->points.size(); ++idx) {
        Point & p0 = (idx == 0) ? before : msg->points[idx - 1];
        Point & p1 = msg->points[idx];
        const double cur_t = rclcpp::Duration(p1.time_from_start).seconds();
        const double dt = cur_t - prev_t;
        prev_t = cur_t;
        if (dt <= 0.0) continue;
        const int order = !p1.accelerations.empty() ? 2 : (!p1.velocities.empty() ? 1 : 0);
        if (order == 0) continue;
        for (size_t i = 0; i < 7; ++i) {
          double v0 = p0.velocities.empty() ? 0.0 : p0.velocities[i];
          double a0 = p0.accelerations.empty() ? 0.0 : p0.accelerations[i];
          double v1 = p1.velocities.empty() ? 0.0 : p1.velocities[i];
          double a1 = p1.accelerations.empty() ? 0.0 : p1.accelerations[i];
          if (openarmx_forward_controller::clamp_segment_boundary_derivatives(
                  p0.positions[i], v0, a0, p1.positions[i], v1, a1,
                  dt, order, model_->lower()[i], model_->upper()[i],
                  kSplineOvershootClampMargin)) {
            if (!p0.velocities.empty()) p0.velocities[i] = v0;
            if (!p0.accelerations.empty()) p0.accelerations[i] = a0;
            if (!p1.velocities.empty()) p1.velocities[i] = v1;
            if (!p1.accelerations.empty()) p1.accelerations[i] = a1;
            any_changed = true;
            ++flattened_segments;
          }
        }
      }
      if (!any_changed) break;
    }
    if (flattened_segments > 0) {
      RCLCPP_INFO(get_logger(),
                  "Flattened boundary-grazing spline derivatives on %zu joint-segment(s) to preserve exact URDF limits",
                  flattened_segments);
    }
    if (trajectory_retime_) {
      // Opt-in MoveIt path: preserve the joint-space spline while uniformly
      // stretching time. Waypoint-only TOTG limits do not bound quintic peaks.
      double factor=1.;
      Point previous=before;
      double previous_time=0.;
      for (const auto &point : msg->points) {
        const double t=rclcpp::Duration(point.time_from_start).seconds();
        const double dt=t-previous_time;
        if (dt>0) {
          const int order=!point.accelerations.empty() ? 2 : (!point.velocities.empty() ? 1 : 0);
          for (size_t i=0; i<7; ++i) {
            auto bounds=openarmx_forward_controller::spline_derivative_bounds(
              previous.positions[i], previous.velocities.empty() ? 0 : previous.velocities[i],
              previous.accelerations.empty() ? 0 : previous.accelerations[i],
              point.positions[i], point.velocities.empty() ? 0 : point.velocities[i],
              point.accelerations.empty() ? 0 : point.accelerations[i], dt, order);
            factor=std::max({factor, bounds[0]/vmax_[i]*(1.+1e-7),
                            std::sqrt(bounds[1]/amax_[i])*(1.+1e-7)});
          }
        }
        previous=point; previous_time=t;
      }
      const double original_duration=rclcpp::Duration(msg->points.back().time_from_start).seconds();
      // Stay within MoveIt's normal execution allowance (1.2*T + 0.5 s),
      // reserving 0.25 s for endpoint settling and transport.
      if (!std::isfinite(factor) || original_duration*factor>original_duration*1.2+.25) {
        finish(Action::Result::INVALID_GOAL, "Spline retiming exceeds execution allowance; replan with lower scaling");
        return;
      }
      if (factor>1.) {
        for (auto &point : msg->points) {
          point.time_from_start=rclcpp::Duration::from_seconds(
            rclcpp::Duration(point.time_from_start).seconds()*factor);
          for (auto &v : point.velocities) v/=factor;
          for (auto &a : point.accelerations) a/=factor*factor;
        }
        for (auto &v : before.velocities) v/=factor;
        for (auto &a : before.accelerations) a/=factor*factor;
        end_=start_+rclcpp::Duration(msg->points.back().time_from_start).seconds();
        RCLCPP_INFO(get_logger(), "Uniform spline time scaling %.9f; velocity/acceleration limits unchanged",factor);
      }
    }
    trajectory_ = std::make_unique<joint_trajectory_controller::Trajectory>(
        now(), before, msg);
    std::copy(before.positions.begin(), before.positions.end(), last_.begin());
  }
  void tick() {
    if (!goal_)
      return;
    if (fault_paused_) {
      finish(Action::Result::PATH_TOLERANCE_VIOLATED,
             "Motor fault pause; trajectory discarded: "+fault_pause_reason_);
      return;
    }
    if(guard_enabled_&&(!guard_allowed_||steady()-guard_arrival_>.5)){
      finish(Action::Result::PATH_TOLERANCE_VIOLATED,"Torque guard: trajectory terminated; submit a new goal after recovery");return;
    }
    if (goal_->is_canceling()) {
      finish(Action::Result::SUCCESSFUL, "Canceled; hold last reference");
      return;
    }
    if (!executor_fresh() ||
        (steady() - first_send_ > .15 &&
         (!executor_reference_ || now().seconds() - executor_stamp_ > .12))) {
      finish(Action::Result::PATH_TOLERANCE_VIOLATED,
             "Downstream FPC unavailable or reference not consumed");
      return;
    }
    if (!fresh()) {
      finish(Action::Result::PATH_TOLERANCE_VIOLATED, "Joint feedback stale");
      return;
    }
    if (now().seconds() < start_) {
      Point hold;
      hold.positions.assign(last_.begin(), last_.end());
      send(true, hold);
      return;
    }
    joint_trajectory_controller::TrajectoryPointConstIter a, b;
    bool ok =
        trajectory_->sample(now(),
                            joint_trajectory_controller::interpolation_methods::
                                InterpolationMethod::VARIABLE_DEGREE_SPLINE,
                            sample_, a, b);
    if (!ok || sample_.positions.size() != 7) {
      finish(Action::Result::INVALID_GOAL, "Sampling failed");
      return;
    }
    for (size_t i = 0; i < 7; ++i) {
      const bool pos_oob = !std::isfinite(sample_.positions[i]) ||
          sample_.positions[i] < model_->lower()[i] - 1e-9 ||
          sample_.positions[i] > model_->upper()[i] + 1e-9;
      const bool vel_oob = sample_.velocities.size() == 7 &&
          (!std::isfinite(sample_.velocities[i]) ||
           std::abs(sample_.velocities[i]) > vmax_[i]);
      const bool acc_oob = sample_.accelerations.size() == 7 &&
          (!std::isfinite(sample_.accelerations[i]) ||
           (acceleration_limit_ &&
            std::abs(sample_.accelerations[i]) > amax_[i]));
      if (pos_oob || vel_oob || acc_oob) {
        const double v = sample_.velocities.size() == 7 ? sample_.velocities[i] : 0.0;
        const double a = sample_.accelerations.size() == 7 ? sample_.accelerations[i] : 0.0;
        RCLCPP_WARN(
            get_logger(),
            "Interpolated reference outside limits on %s: q=%.9f limits=[%.9f,%.9f] v=%.6f (max %.6f) a=%.6f (max %.6f, limit_enabled=%d)",
            names_[i].c_str(), sample_.positions[i], model_->lower()[i], model_->upper()[i],
            v, vmax_[i], a, amax_[i], acceleration_limit_ ? 1 : 0);
        std::string reason = "Interpolated reference outside limits on " + names_[i];
        if (pos_oob) {
          reason += " (position)";
        } else if (vel_oob) {
          reason += " (velocity)";
        } else {
          reason += " (acceleration)";
        }
        finish(Action::Result::INVALID_GOAL, reason);
        return;
      }
      // Remove floating-point spline roundoff at an exact bound only.
      sample_.positions[i] = std::clamp(sample_.positions[i], model_->lower()[i], model_->upper()[i]);
    }
    auto feedback = std::make_shared<Action::Feedback>();
    feedback->header.stamp = now();
    feedback->joint_names = names_;
    feedback->desired = sample_;
    feedback->actual.positions.assign(measured_.begin(), measured_.end());
    feedback->actual.velocities.assign(velocity_.begin(), velocity_.end());
    feedback->error.positions.resize(7);
    bool at_goal = true;
    for (size_t i = 0; i < 7; ++i) {
      double error = sample_.positions[i] - measured_[i];
      feedback->error.positions[i] = error;
      if (now().seconds() < end_ && path_[i] > 0 &&
          std::abs(error) > path_[i]) {
        finish(Action::Result::PATH_TOLERANCE_VIOLATED,
               "Path position tolerance");
        return;
      }
      if (target_[i] > 0 && std::abs(error) > target_[i])
        at_goal = false;
    }
    goal_->publish_feedback(feedback);
    send(true, sample_);
    if (now().seconds() >= end_) {
      if (at_goal)
        finish(Action::Result::SUCCESSFUL, "Reached goal", true);
      else if (now().seconds() > end_ + allowance_)
        finish(Action::Result::GOAL_TOLERANCE_VIOLATED,
               "Goal position tolerance");
    }
  }

public:
  Adapter() : Node("mit_trajectory_adapter") {
    side_ = declare_parameter<std::string>("arm", "left");
    guard_enabled_=declare_parameter<bool>("torque_guard_enable",false);
    if(guard_enabled_)guard_sub_=create_subscription<openarmx_interfaces::msg::TorqueGuardStatus>(
      "openarmx_"+side_+"_hardware_params/torque_guard_status",rclcpp::QoS(1).reliable().transient_local(),
      [this](openarmx_interfaces::msg::TorqueGuardStatus::ConstSharedPtr m){guard_arrival_=steady();guard_allowed_=m->enabled&&m->feedback_valid&&steady()-m->sample_steady_s<.2&&(m->state==m->NORMAL||m->state==m->PENDING||m->state==m->READY);});
    if (side_ != "left" && side_ != "right")
      throw std::runtime_error("arm must be left/right");
    safety_sub_=create_subscription<std_msgs::msg::String>(
      "openarmx_"+side_+"_hardware_params/safety_alert",rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr m) {
        if (m->data.rfind("MOTION_PAUSED",0)==0 || m->data.rfind("FAULT_LATCHED",0)==0 ||
            m->data.rfind("MOTOR_HEALTH_FAULT",0)==0 ||
            m->data.find("rearm=IN_PROGRESS") != std::string::npos) {
          if (!fault_paused_) RCLCPP_ERROR(get_logger(), "Trajectory input locked: %s",m->data.c_str());
          fault_paused_=true;fault_pause_reason_=m->data;
        } else if (m->data.rfind("OK",0)==0 && fault_paused_) {
          fault_paused_=false;
          fault_pause_reason_.clear();
          RCLCPP_WARN(get_logger(), "Manual re-arm received; old trajectory discarded, accepting new goals");
        }
      });
    rate_ = declare_parameter<double>("control_rate", 250);
    timeout_ = declare_parameter<double>("joint_state_timeout_s", .05);
    rcl_interfaces::msg::ParameterDescriptor start_descriptor;
    start_descriptor.read_only = true;
    start_descriptor.description = "Configure-only measured/plan start bound tolerance in radians; emitted commands retain exact URDF limits";
    start_bound_tolerance_ = declare_parameter<double>("start_state_bound_tolerance", start_bound_tolerance_, start_descriptor);
    if (!std::isfinite(start_bound_tolerance_) || start_bound_tolerance_ < 0 ||
        start_bound_tolerance_ > 0.008726646259971648)
      throw std::runtime_error("start_state_bound_tolerance must be finite in [0, 0.5 degrees] radians");
    if (!std::isfinite(rate_) || !std::isfinite(timeout_) || rate_ < 60 ||
        rate_ > 250 || timeout_ <= 0 || timeout_ > .2)
      throw std::runtime_error("rate/timeout out of range");
    auto velocity_limits = declare_parameter<std::vector<double>>(
        "max_velocity", {.5, .5, .5, .5, .5, .5, .5});
    auto acceleration_limits = declare_parameter<std::vector<double>>(
        "max_acceleration", {2, 2, 2, 2, 3, 3.5, 3.5});
    acceleration_limit_ =
        declare_parameter<bool>("acceleration_limit_enable", false);
    trajectory_retime_ = declare_parameter<bool>("trajectory_retime_enable", false);
    if (velocity_limits.size() != 7 || acceleration_limits.size() != 7)
      throw std::runtime_error("limits need seven values");
    for (size_t i = 0; i < 7; ++i) {
      if (!std::isfinite(velocity_limits[i]) || velocity_limits[i] <= 0 ||
          !std::isfinite(acceleration_limits[i]) || acceleration_limits[i] <= 0)
        throw std::runtime_error("limits must be finite and positive");
      vmax_[i] = velocity_limits[i];
      amax_[i] = acceleration_limits[i];
    }
    std::string executor_ctrl = declare_parameter<std::string>("executor_controller", "");
    if (executor_ctrl.empty()) {
      executor_ctrl = side_ + "_forward_position_controller";
    }
    executor_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        executor_ctrl + "/state", 1,
        [this](std_msgs::msg::Float64MultiArray::SharedPtr m) {
          if (m->data.size() < 72 || m->data[0] != 1 || m->data[1] != 0 ||
              !std::isfinite(m->data[60]))
            return;
          executor_arrival_ = steady();
          executor_ready_ = true;
          executor_reference_ = m->data[2] == 1 && m->data[3] == 2;
          executor_stamp_ = m->data[60];
        });
    for (int i = 1; i <= 7; ++i)
      names_.push_back("openarmx_" + side_ + "_joint" + std::to_string(i));
    pub_ = create_publisher<openarmx_interfaces::msg::JointReference7>(
        executor_ctrl + "/joint_reference", 1);
    state_ = create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", rclcpp::SensorDataQoS().keep_last(1),
        [this](sensor_msgs::msg::JointState::SharedPtr m) {
          if (m->header.stamp.sec < 0 || m->header.stamp.nanosec >= 1000000000u)
            return;
          Values q{}, v{};
          for (size_t i = 0; i < 7; ++i) {
            auto it = std::find(m->name.begin(), m->name.end(), names_[i]);
            if (it == m->name.end())
              return;
            size_t idx = std::distance(m->name.begin(), it);
            if (idx >= m->position.size() || !std::isfinite(m->position[idx]))
              return;
            q[i] = m->position[idx];
            v[i] = idx < m->velocity.size() ? m->velocity[idx] : 0;
            if (!std::isfinite(v[i]))
              return;
          }
          double stamp = rclcpp::Time(m->header.stamp).seconds();
          if (stamp < stamp_)
            return;
          measured_ = q;
          velocity_ = v;
          stamp_ = stamp;
          received_ = steady();
          have_state_ = true;
        });
    description_ = create_subscription<std_msgs::msg::String>(
        "robot_description", rclcpp::QoS(1).transient_local(),
        [this](std_msgs::msg::String::SharedPtr m) {
          if (m->data == model_xml_)
            return;
          if (goal_)
            finish(Action::Result::INVALID_GOAL, "Robot model changed");
          try {
            auto model =
                std::make_unique<openarmx_forward_controller::Dynamics>();
            model->configure(m->data, names_, {0, 0, -9.81});
            model_ = std::move(model);
            model_xml_ = m->data;
          } catch (const std::exception &e) {
            model_.reset();
            RCLCPP_ERROR(get_logger(), "%s", e.what());
          }
        });
    std::string action_name = declare_parameter<std::string>("action_name", "");
    if (action_name.empty()) {
      action_name = side_ + "_joint_trajectory_controller/follow_joint_trajectory";
    }
    server_ = rclcpp_action::create_server<Action>(
        this, action_name,
        [this](auto, const std::shared_ptr<const Action::Goal> g) {
          return validate(*g) ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE
                              : rclcpp_action::GoalResponse::REJECT;
        },
        [](auto) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this](auto g) { accepted(g); });
    timer_ = create_wall_timer(std::chrono::duration<double>(1. / rate_),
                               [this] { tick(); });
  }
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Adapter>());
  rclcpp::shutdown();
}
