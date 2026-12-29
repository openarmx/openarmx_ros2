// Copyright (c) 2026 ros2_control Development Team
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "openarmx_cartesian_trajectory_controller/cartesian_trajectory_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <exception>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "openarmx_cartesian_trajectory_controller/cartesian_trajectory.hpp"
#include "joint_trajectory_controller/trajectory.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/version.h"
// cppcheck-suppress syntaxError
#if RCLCPP_VERSION_GTE(29, 0, 0)
#include "urdf/model.hpp"
#else
#include "urdf/model.h"
#endif

namespace openarmx_cartesian_trajectory_controller
{
namespace
{
bool fill_cubic_spline_velocities(
  trajectory_msgs::msg::JointTrajectory & trajectory,
  const std::vector<double> & start_velocity)
{
  if (trajectory.points.empty()) {
    return false;
  }
  const std::size_t dof = trajectory.points.front().positions.size();
  if (dof == 0) {
    return false;
  }
  for (const auto & point : trajectory.points) {
    if (point.positions.size() != dof) {
      return false;
    }
  }
  for (auto & point : trajectory.points) {
    point.velocities.assign(dof, 0.0);
  }
  if (start_velocity.size() == dof) {
    trajectory.points.front().velocities = start_velocity;
  }
  for (std::size_t i = 1; i + 1 < trajectory.points.size(); ++i) {
    const double dt = rclcpp::Duration(trajectory.points[i + 1].time_from_start).seconds() -
      rclcpp::Duration(trajectory.points[i - 1].time_from_start).seconds();
    if (dt <= 0.0) {
      return false;
    }
    for (std::size_t j = 0; j < dof; ++j) {
      trajectory.points[i].velocities[j] =
        (trajectory.points[i + 1].positions[j] - trajectory.points[i - 1].positions[j]) / dt;
    }
  }
  if (trajectory.points.size() > 1) {
    const auto & last = trajectory.points.back();
    const auto & previous = trajectory.points[trajectory.points.size() - 2];
    const double dt = rclcpp::Duration(last.time_from_start).seconds() -
      rclcpp::Duration(previous.time_from_start).seconds();
    if (dt <= 0.0) {
      return false;
    }
    for (std::size_t j = 0; j < dof; ++j) {
      trajectory.points.back().velocities[j] =
        (last.positions[j] - previous.positions[j]) / dt;
    }
  }
  return true;
}

std::string robot_description(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node)
{
  rclcpp::Parameter parameter;
  if (!node->get_parameter("robot_description", parameter)) {
    return {};
  }
  return parameter.as_string();
}

bool pose_difference(
  const Eigen::Matrix<double, 7, 1> & current,
  const Eigen::Matrix<double, 7, 1> & target,
  Eigen::Matrix<double, 6, 1> & delta)
{
  const Eigen::Quaterniond current_q(current[6], current[3], current[4], current[5]);
  const Eigen::Quaterniond target_q(target[6], target[3], target[4], target[5]);
  if (!current_q.coeffs().allFinite() || !target_q.coeffs().allFinite() ||
      current_q.norm() < 1e-9 || target_q.norm() < 1e-9) {
    return false;
  }
  const Eigen::AngleAxisd rotation(target_q.normalized() * current_q.normalized().inverse());
  delta.head<3>() = target.head<3>() - current.head<3>();
  if (rotation.angle() < 1e-9) {
    delta.tail<3>().setZero();
  } else {
    delta.tail<3>() = rotation.axis() * rotation.angle();
  }
  return delta.allFinite();
}
/// [x, y, z, qx, qy, qz, qw], the pose layout kinematics_interface expects
Eigen::Matrix<double, 7, 1> to_pose_vector(
  const Eigen::Vector3d & position, const Eigen::Quaterniond & orientation)
{
  Eigen::Matrix<double, 7, 1> pose;
  pose << position, orientation.x(), orientation.y(), orientation.z(), orientation.w();
  return pose;
}

/// Movable joints from base to tip, in the order the kinematics plugin expects joint vectors.
/// Returns false if tip is not a descendant of base.
bool get_chain_joint_names(
  const urdf::Model & model, const std::string & base, const std::string & tip,
  std::vector<std::string> & joint_names)
{
  joint_names.clear();
  for (urdf::LinkConstSharedPtr link = model.getLink(tip); link; link = link->getParent())
  {
    if (link->name == base)
    {
      std::reverse(joint_names.begin(), joint_names.end());
      return true;
    }
    const auto & joint = link->parent_joint;
    if (
      joint && (joint->type == urdf::Joint::REVOLUTE || joint->type == urdf::Joint::CONTINUOUS ||
                joint->type == urdf::Joint::PRISMATIC))
    {
      joint_names.push_back(joint->name);
    }
  }
  return false;
}
}  // namespace

controller_interface::CallbackReturn CartesianTrajectoryController::on_init()
{
  const auto ret = JointTrajectoryController::on_init();
  if (ret != controller_interface::CallbackReturn::SUCCESS)
  {
    return ret;
  }

  try
  {
    ctc_param_listener_ = std::make_shared<ParamListener>(get_node());
  }
  catch (const std::exception & e)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception initializing parameters: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn CartesianTrajectoryController::on_configure(
  const rclcpp_lifecycle::State & previous_state)
{
  const auto ret = JointTrajectoryController::on_configure(previous_state);
  if (ret != controller_interface::CallbackReturn::SUCCESS)
  {
    return ret;
  }

  ctc_params_ = ctc_param_listener_->get_params();

  try
  {
    const auto description = robot_description(get_node());
    if (description.empty()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Parameter 'robot_description' is required.");
      return controller_interface::CallbackReturn::ERROR;
    }
    // destroy the old instance while its loader still keeps the library loaded
    kinematics_.reset();
    kinematics_loader_ =
      std::make_shared<pluginlib::ClassLoader<kinematics_interface::KinematicsInterface>>(
        ctc_params_.kinematics.plugin_package, "kinematics_interface::KinematicsInterface");
    kinematics_ = std::unique_ptr<kinematics_interface::KinematicsInterface>(
      kinematics_loader_->createUnmanagedInstance(ctc_params_.kinematics.plugin_name));
  }
  catch (const pluginlib::PluginlibException & e)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Failed to load kinematics plugin '%s': %s",
      ctc_params_.kinematics.plugin_name.c_str(), e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  if (!kinematics_->initialize(
        get_node()->get_node_parameters_interface(), ctc_params_.kinematics.tip))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to initialize the kinematics plugin.");
    return controller_interface::CallbackReturn::ERROR;
  }

  // The kinematics plugin takes joint vectors in chain order and does not know the joint names.
  urdf::Model model;
  std::vector<std::string> chain_joints;
  if (!model.initString(robot_description(get_node())))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to parse the robot description.");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!get_chain_joint_names(
        model, ctc_params_.kinematics.base, ctc_params_.kinematics.tip, chain_joints))
  {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Link '%s' is not a descendant of '%s' in the robot description.",
      ctc_params_.kinematics.tip.c_str(), ctc_params_.kinematics.base.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }
  if (params_.joints != chain_joints)
  {
    std::string expected;
    for (const auto & name : chain_joints)
    {
      expected += (expected.empty() ? "" : ", ") + name;
    }
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "Parameter 'joints' must list the joints from '%s' to '%s' in chain order: [%s].",
      ctc_params_.kinematics.base.c_str(), ctc_params_.kinematics.tip.c_str(), expected.c_str());
    return controller_interface::CallbackReturn::ERROR;
  }

  // Extract URDF joint position and velocity limits along the chain so solve_ik_along_path()
  // rejects any Cartesian trajectory that would drive joints past mechanical limits.
  joint_lower_.assign(chain_joints.size(), -std::numeric_limits<double>::infinity());
  joint_upper_.assign(chain_joints.size(), std::numeric_limits<double>::infinity());
  joint_has_limits_.assign(chain_joints.size(), false);
  joint_max_velocity_.assign(chain_joints.size(), 0.0);
  for (size_t i = 0; i < chain_joints.size(); ++i)
  {
    const auto joint = model.getJoint(chain_joints[i]);
    if (!joint || !joint->limits)
    {
      continue;
    }
    if (
      (joint->type == urdf::Joint::REVOLUTE || joint->type == urdf::Joint::PRISMATIC) &&
      std::isfinite(joint->limits->lower) && std::isfinite(joint->limits->upper) &&
      joint->limits->lower < joint->limits->upper)
    {
      joint_lower_[i] = joint->limits->lower;
      joint_upper_[i] = joint->limits->upper;
      joint_has_limits_[i] = true;
    }
    if (std::isfinite(joint->limits->velocity) && joint->limits->velocity > 0.0)
    {
      joint_max_velocity_[i] = joint->limits->velocity;
    }
  }

  auto qos = rclcpp::SystemDefaultsQoS();
  qos.keep_last(1);
  ref_subscriber_ = get_node()->create_subscription<trajectory_msgs::msg::MultiDOFJointTrajectory>(
    "~/cartesian_reference", qos,
    std::bind(&CartesianTrajectoryController::reference_callback, this, std::placeholders::_1));
  validation_event_pub_ = get_node()->create_publisher<std_msgs::msg::String>(
    "~/validation_event", rclcpp::SystemDefaultsQoS());
  command_joint_state_pub_ =
    std::make_unique<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(
      get_node()->create_publisher<sensor_msgs::msg::JointState>(
        "~/command_joint_states", rclcpp::QoS(1)));
  command_joint_state_pub_->msg_.name = command_joint_names_;
  command_joint_state_pub_->msg_.position.assign(dof_, 0.0);
  command_joint_state_pub_->msg_.velocity.assign(dof_, 0.0);
  command_joint_state_pub_->msg_.effort.assign(dof_, 0.0);

  // Disable JTC's joint-space command inputs; only ~/cartesian_reference drives this controller.
  joint_command_subscriber_.reset();
  action_server_.reset();

  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn CartesianTrajectoryController::on_activate(
  const rclcpp_lifecycle::State & previous_state)
{
  cmd_state_pub_accum_s_ = 0.0;
  return JointTrajectoryController::on_activate(previous_state);
}

controller_interface::return_type CartesianTrajectoryController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const auto ret = JointTrajectoryController::update(time, period);
  if (ret != controller_interface::return_type::OK)
  {
    return ret;
  }
  if (ctc_param_listener_ && ctc_param_listener_->is_old(ctc_params_))
  {
    ctc_params_ = ctc_param_listener_->get_params();
  }
  const double rate = ctc_params_.command_state_publish_rate;
  double dt = period.seconds();
  if (!std::isfinite(dt) || dt <= 0.0 || dt > 0.1)
  {
    dt = 0.004;
  }
  if (rate > 0.0 && command_joint_state_pub_)
  {
    const double pub_period = 1.0 / rate;
    cmd_state_pub_accum_s_ += dt;
    if (cmd_state_pub_accum_s_ + 1e-6 >= pub_period)
    {
      cmd_state_pub_accum_s_ = (cmd_state_pub_accum_s_ >= pub_period)
                                   ? std::fmod(cmd_state_pub_accum_s_, pub_period)
                                   : 0.0;
      if (command_joint_state_pub_->trylock())
      {
        auto & js = command_joint_state_pub_->msg_;
        js.header.stamp = time;
        for (size_t i = 0; i < dof_; ++i)
        {
          js.position[i] =
            (i < last_commanded_state_.positions.size() &&
             std::isfinite(last_commanded_state_.positions[i]))
              ? last_commanded_state_.positions[i]
              : 0.0;
          js.velocity[i] =
            (i < last_commanded_state_.velocities.size() &&
             std::isfinite(last_commanded_state_.velocities[i]))
              ? last_commanded_state_.velocities[i]
              : 0.0;
          js.effort[i] =
            (i < last_commanded_state_.effort.size() &&
             std::isfinite(last_commanded_state_.effort[i]))
              ? last_commanded_state_.effort[i]
              : 0.0;
        }
        command_joint_state_pub_->unlockAndPublish();
      }
    }
  }
  return ret;
}

void CartesianTrajectoryController::publish_validation_event(const std::string & payload) const
{
  if (!validation_event_pub_)
  {
    return;
  }
  std_msgs::msg::String event_msg;
  event_msg.data = payload;
  validation_event_pub_->publish(event_msg);
}

void CartesianTrajectoryController::reference_callback(
  std::shared_ptr<trajectory_msgs::msg::MultiDOFJointTrajectory> msg)
{
  if (!subscriber_is_active_)
  {
    return;
  }

  auto joint_traj = std::make_shared<trajectory_msgs::msg::JointTrajectory>();
  if (!build_joint_trajectory(*msg, *joint_traj) || !validate_trajectory_msg(*joint_traj))
  {
    return;
  }

  add_new_trajectory_msg(joint_traj);
  rt_is_holding_ = false;
}

bool CartesianTrajectoryController::build_joint_trajectory(
  const trajectory_msgs::msg::MultiDOFJointTrajectory & msg,
  trajectory_msgs::msg::JointTrajectory & joint_traj)
{
  if (ctc_param_listener_ && ctc_param_listener_->is_old(ctc_params_))
  {
    ctc_params_ = ctc_param_listener_->get_params();
  }

  if (msg.points.empty())
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "[CTC %s] Trajectory REJECTED: message has no points.",
      ctc_params_.validation_mode.c_str());
    return false;
  }
  if (!msg.header.frame_id.empty() && msg.header.frame_id != ctc_params_.kinematics.base)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "[CTC %s] Trajectory REJECTED: frame_id '%s' does not match base frame '%s'.",
      ctc_params_.validation_mode.c_str(), msg.header.frame_id.c_str(),
      ctc_params_.kinematics.base.c_str());
    return false;
  }
  const auto now = get_node()->now();
  if (rclcpp::Time(msg.header.stamp, now.get_clock_type()) > now)
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "[CTC %s] Trajectory REJECTED: future header.stamp is not supported.",
      ctc_params_.validation_mode.c_str());
    return false;
  }

  // the trajectory starts from the commanded state, NaN until the first update() has commanded
  const auto commanded = last_commanded_state_;
  const Eigen::VectorXd q_seed = Eigen::Map<const Eigen::VectorXd>(
    commanded.positions.data(), static_cast<Eigen::Index>(commanded.positions.size()));
  if (q_seed.size() != static_cast<Eigen::Index>(dof_) || !q_seed.allFinite())
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "[CTC %s] Trajectory REJECTED: no valid commanded joint state yet.",
      ctc_params_.validation_mode.c_str());
    return false;
  }
  // rest if the commanded velocity is unavailable
  std::vector<double> start_velocity;
  if (
    commanded.velocities.size() == dof_ &&
    std::all_of(
      commanded.velocities.begin(), commanded.velocities.end(),
      [](double v) { return std::isfinite(v); }))
  {
    start_velocity = commanded.velocities;
  }

  Eigen::Isometry3d current_pose;
  if (!kinematics_->calculate_link_transform(q_seed, ctc_params_.kinematics.tip, current_pose))
  {
    RCLCPP_ERROR(
      get_node()->get_logger(),
      "[CTC %s] Trajectory REJECTED: forward kinematics failed at seed state.",
      ctc_params_.validation_mode.c_str());
    return false;
  }

  auto try_build_prefix = [&](
    size_t max_points, trajectory_msgs::msg::JointTrajectory & out_traj,
    size_t & failed_wp, std::string & reason) -> bool
  {
    out_traj = trajectory_msgs::msg::JointTrajectory();
    std::vector<double> times;
    std::vector<Eigen::Vector3d> positions;
    std::vector<Eigen::Quaterniond> orientations;
    if (!build_cartesian_waypoints(
          msg, current_pose, max_points, times, positions, orientations, failed_wp, reason))
    {
      return false;
    }

    Eigen::Vector3d initial_velocity = Eigen::Vector3d::Zero();
    double initial_angular_speed = 0.0;
    Eigen::Matrix<double, 6, 1> twist;
    if (
      !start_velocity.empty() &&
      kinematics_->convert_joint_deltas_to_cartesian_deltas(
        q_seed,
        Eigen::Map<const Eigen::VectorXd>(start_velocity.data(), static_cast<Eigen::Index>(dof_)),
        ctc_params_.kinematics.tip, twist))
    {
      initial_velocity = twist.head<3>();
      const Eigen::AngleAxisd rotation(orientations[1] * orientations[0].inverse());
      if (rotation.angle() > 1e-9)
      {
        initial_angular_speed = twist.tail<3>().dot(rotation.axis());
      }
    }

    const CartesianTrajectory path(
      times, positions, orientations, initial_velocity, initial_angular_speed);
    out_traj.header.stamp = builtin_interfaces::msg::Time();
    if (!solve_ik_along_path(path, times, q_seed, out_traj, failed_wp, reason))
    {
      return false;
    }
    if (!fill_cubic_spline_velocities(out_traj, start_velocity))
    {
      failed_wp = max_points;
      reason = "failed to compute cubic spline joint velocities";
      return false;
    }
    return true;
  };

  const size_t total_points = msg.points.size();
  size_t first_failed_wp = total_points;
  std::string first_reason;
  if (try_build_prefix(total_points, joint_traj, first_failed_wp, first_reason))
  {
    publish_validation_event("ACCEPTED|" + std::to_string(total_points) + "|");
    return true;
  }

  char event_buf[512];
  const bool best_effort = (ctc_params_.validation_mode == "best_effort");
  if (!best_effort)
  {
    std::snprintf(
      event_buf, sizeof(event_buf),
      "[CTC strict] Trajectory REJECTED (0/%zu waypoints executed) at waypoint %zu/%zu: %s",
      total_points, first_failed_wp, total_points, first_reason.c_str());
    RCLCPP_ERROR(get_node()->get_logger(), "%s", event_buf);
    publish_validation_event(
      "REJECTED|0|" + std::to_string(total_points) + "|" + std::string(event_buf));
    return false;
  }

  // best_effort mode: find and execute the longest valid waypoint prefix [1..prefix_len],
  // refitting the spline cleanly so the arm comes to a smooth stop at the last valid waypoint.
  size_t candidate = (first_failed_wp > 1) ? (first_failed_wp - 1) : 0;
  while (candidate >= 1)
  {
    size_t sub_failed_wp = candidate;
    std::string sub_reason;
    trajectory_msgs::msg::JointTrajectory prefix_traj;
    if (try_build_prefix(candidate, prefix_traj, sub_failed_wp, sub_reason))
    {
      joint_traj = std::move(prefix_traj);
      std::snprintf(
        event_buf, sizeof(event_buf),
        "[CTC best_effort] Waypoint %zu/%zu REJECTED: %s | Executing valid prefix waypoints "
        "1..%zu/%zu and stopping cleanly before waypoint %zu.",
        first_failed_wp, total_points, first_reason.c_str(), candidate, total_points,
        candidate + 1);
      RCLCPP_ERROR(get_node()->get_logger(), "%s", event_buf);
      publish_validation_event(
        "PARTIAL|" + std::to_string(candidate) + "|" + std::to_string(total_points) + "|" +
        std::string(event_buf));
      return true;
    }
    candidate = (sub_failed_wp > 1 && sub_failed_wp <= candidate) ? (sub_failed_wp - 1) : (candidate - 1);
  }

  std::snprintf(
    event_buf, sizeof(event_buf),
    "[CTC best_effort] Trajectory REJECTED (no valid prefix, 0/%zu waypoints executed) at "
    "waypoint %zu/%zu: %s",
    total_points, first_failed_wp, total_points, first_reason.c_str());
  RCLCPP_ERROR(get_node()->get_logger(), "%s", event_buf);
  publish_validation_event(
    "REJECTED|0|" + std::to_string(total_points) + "|" + std::string(event_buf));
  return false;
}

bool CartesianTrajectoryController::build_cartesian_waypoints(
  const trajectory_msgs::msg::MultiDOFJointTrajectory & msg, const Eigen::Isometry3d & current_pose,
  size_t max_points, std::vector<double> & times, std::vector<Eigen::Vector3d> & positions,
  std::vector<Eigen::Quaterniond> & orientations, size_t & failed_waypoint_1based,
  std::string & failure_reason) const
{
  // Waypoint 0 is the current end-effector pose so the motion starts from where the robot is.
  times = {0.0};
  positions = {current_pose.translation()};
  orientations = {Eigen::Quaterniond(current_pose.rotation())};

  const size_t limit_n = std::min(max_points, msg.points.size());
  const bool has_timing = std::any_of(
    msg.points.begin(), msg.points.begin() + static_cast<std::ptrdiff_t>(limit_n),
    [](const auto & point)
    { return point.time_from_start.sec != 0 || point.time_from_start.nanosec != 0u; });

  char buf[320];
  for (size_t i = 0; i < limit_n; ++i)
  {
    const size_t wp_num = i + 1;
    const auto & point = msg.points[i];
    if (point.transforms.empty())
    {
      failed_waypoint_1based = wp_num;
      failure_reason = "waypoint has no transform";
      return false;
    }
    const auto & tf = point.transforms[0];
    const Eigen::Vector3d position(tf.translation.x, tf.translation.y, tf.translation.z);
    Eigen::Quaterniond orientation(tf.rotation.w, tf.rotation.x, tf.rotation.y, tf.rotation.z);
    if (!position.allFinite() || !orientation.coeffs().allFinite() || orientation.norm() < 1e-9)
    {
      failed_waypoint_1based = wp_num;
      std::snprintf(
        buf, sizeof(buf),
        "pose is not finite or has invalid quaternion (pos=[%.3f, %.3f, %.3f], q_norm=%.4f)",
        tf.translation.x, tf.translation.y, tf.translation.z, orientation.norm());
      failure_reason = buf;
      return false;
    }
    orientation.normalize();

    double t;
    if (has_timing)
    {
      t = rclcpp::Duration(point.time_from_start).seconds();
      if (t <= times.back())
      {
        if (t == 0.0 && i == 0)
        {
          continue;  // waypoint 0 is already the current pose
        }
        failed_waypoint_1based = wp_num;
        std::snprintf(
          buf, sizeof(buf),
          "time_from_start %.3fs is not strictly greater than previous %.3fs", t, times.back());
        failure_reason = buf;
        return false;
      }
      // Enforce max_cartesian_speed / max_angular_speed on explicitly timed segments as well
      // (with a 5% rounding margin so segments timed right at the nominal limit are accepted).
      const double seg_dt = t - times.back();
      const double lin_speed = (position - positions.back()).norm() / seg_dt;
      const double ang_speed = orientations.back().angularDistance(orientation) / seg_dt;
      if (
        lin_speed > ctc_params_.max_cartesian_speed * 1.05 ||
        ang_speed > ctc_params_.max_angular_speed * 1.05)
      {
        failed_waypoint_1based = wp_num;
        std::snprintf(
          buf, sizeof(buf),
          "segment speed exceeded limits (linear=%.3f m/s [max %.3f], angular=%.3f rad/s "
          "[max %.3f], seg_dt=%.3fs, target=[%.3f, %.3f, %.3f])",
          lin_speed, ctc_params_.max_cartesian_speed, ang_speed, ctc_params_.max_angular_speed,
          seg_dt, position.x(), position.y(), position.z());
        failure_reason = buf;
        return false;
      }
    }
    else  // synthesize timing from the commanded Cartesian and angular speeds
    {
      t = times.back() + min_segment_duration(
                           positions.back(), orientations.back(), position, orientation,
                           ctc_params_.max_cartesian_speed, ctc_params_.max_angular_speed,
                           ctc_params_.resample_dt);
    }
    times.push_back(t);
    positions.push_back(position);
    orientations.push_back(orientation);
  }

  if (times.size() < 2)
  {
    failed_waypoint_1based = 1;
    failure_reason = "trajectory contains no movable waypoints beyond start pose";
    return false;
  }
  return true;
}

bool CartesianTrajectoryController::solve_ik_along_path(
  const CartesianTrajectory & path, const std::vector<double> & waypoint_times, Eigen::VectorXd q,
  trajectory_msgs::msg::JointTrajectory & joint_traj, size_t & failed_waypoint_1based,
  std::string & failure_reason)
{
  const std::string & tip = ctc_params_.kinematics.tip;
  const double dt = ctc_params_.resample_dt;
  // rounding keeps the last segment between 0.5 and 1.5 dt; the last sample is pinned to the end
  const auto steps = static_cast<size_t>(std::max(1L, std::lround(path.duration() / dt)));

  auto wp_for_time = [&](double t) -> size_t
  {
    for (size_t idx = 1; idx < waypoint_times.size(); ++idx)
    {
      if (t <= waypoint_times[idx] + 1e-6)
      {
        return idx;
      }
    }
    return waypoint_times.size() > 1 ? (waypoint_times.size() - 1) : 1;
  };

  joint_traj.joint_names = params_.joints;
  joint_traj.points.reserve(steps + 1);
  // the commanded state at t=0, as JTC's prepend_commanded_state does
  trajectory_msgs::msg::JointTrajectoryPoint anchor;
  anchor.positions.assign(q.data(), q.data() + dof_);
  anchor.time_from_start = rclcpp::Duration(0, 0);
  joint_traj.points.push_back(std::move(anchor));

  constexpr double kLimitTolRad = 1e-3;
  constexpr double kMaxStepJumpRad = 0.35;
  constexpr double kMaxStepPosErrM = 0.05;
  constexpr double kMaxStepRotErrRad = 0.25;
  constexpr double kFinalPosTolM = 0.015;
  constexpr double kFinalRotTolRad = 0.08;

  char buf[384];
  Eigen::Vector3d target_position;
  Eigen::Quaterniond target_orientation;
  Eigen::VectorXd delta_q = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(dof_));
  for (size_t k = 1; k <= steps; ++k)
  {
    const double t = (k == steps) ? path.duration() : static_cast<double>(k) * dt;
    const size_t wp_num = wp_for_time(t);
    if (!path.sample(t, target_position, target_orientation))
    {
      failed_waypoint_1based = wp_num;
      std::snprintf(buf, sizeof(buf), "Cartesian path sampling failed at t=%.3fs", t);
      failure_reason = buf;
      return false;
    }

    Eigen::Isometry3d current;
    if (!kinematics_->calculate_link_transform(q, tip, current))
    {
      failed_waypoint_1based = wp_num;
      std::snprintf(buf, sizeof(buf), "forward kinematics failed at t=%.3fs", t);
      failure_reason = buf;
      return false;
    }

    Eigen::Matrix<double, 7, 1> x_current =
      to_pose_vector(current.translation(), Eigen::Quaterniond(current.rotation()));
    Eigen::Matrix<double, 7, 1> x_target = to_pose_vector(target_position, target_orientation);
    Eigen::Matrix<double, 6, 1> delta_x;
    if (
      !pose_difference(x_current, x_target, delta_x) ||
      !kinematics_->convert_cartesian_deltas_to_joint_deltas(q, delta_x, tip, delta_q))
    {
      failed_waypoint_1based = wp_num;
      std::snprintf(
        buf, sizeof(buf),
        "differential IK solver failed at t=%.3fs (target=[%.3f, %.3f, %.3f])",
        t, target_position.x(), target_position.y(), target_position.z());
      failure_reason = buf;
      return false;
    }
    if (!delta_q.allFinite())
    {
      failed_waypoint_1based = wp_num;
      std::snprintf(buf, sizeof(buf), "non-finite IK joint delta at t=%.3fs", t);
      failure_reason = buf;
      return false;
    }

    // Reject singularity blowups or excessive joint velocity steps.
    for (size_t i = 0; i < dof_; ++i)
    {
      const double abs_dq = std::abs(delta_q[static_cast<Eigen::Index>(i)]);
      if (abs_dq > kMaxStepJumpRad)
      {
        failed_waypoint_1based = wp_num;
        std::snprintf(
          buf, sizeof(buf),
          "singularity jump on joint '%s' (step=%.3f rad > %.3f rad at t=%.3fs, "
          "target=[%.3f, %.3f, %.3f])",
          params_.joints[i].c_str(), abs_dq, kMaxStepJumpRad, t,
          target_position.x(), target_position.y(), target_position.z());
        failure_reason = buf;
        return false;
      }
      if (i < joint_max_velocity_.size() && joint_max_velocity_[i] > 0.0 &&
          abs_dq / dt > joint_max_velocity_[i] * 1.25)
      {
        failed_waypoint_1based = wp_num;
        std::snprintf(
          buf, sizeof(buf),
          "joint velocity limit exceeded on joint '%s' (speed=%.2f rad/s > %.2f rad/s at t=%.3fs)",
          params_.joints[i].c_str(), abs_dq / dt, joint_max_velocity_[i], t);
        failure_reason = buf;
        return false;
      }
    }

    q += delta_q;
    if (!q.allFinite())
    {
      failed_waypoint_1based = wp_num;
      std::snprintf(buf, sizeof(buf), "non-finite joint state after IK step at t=%.3fs", t);
      failure_reason = buf;
      return false;
    }

    // Enforce URDF joint position limits at every resampled point.
    for (size_t i = 0; i < dof_; ++i)
    {
      if (i < joint_has_limits_.size() && joint_has_limits_[i])
      {
        const double qi = q[static_cast<Eigen::Index>(i)];
        if (qi < joint_lower_[i] - kLimitTolRad || qi > joint_upper_[i] + kLimitTolRad)
        {
          failed_waypoint_1based = wp_num;
          std::snprintf(
            buf, sizeof(buf),
            "joint position limit violated on joint '%s' (q=%.3f rad outside URDF [%.3f, %.3f] "
            "at t=%.3fs, target=[%.3f, %.3f, %.3f])",
            params_.joints[i].c_str(), qi, joint_lower_[i], joint_upper_[i], t,
            target_position.x(), target_position.y(), target_position.z());
          failure_reason = buf;
          return false;
        }
        q[static_cast<Eigen::Index>(i)] = std::clamp(qi, joint_lower_[i], joint_upper_[i]);
      }
    }

    // Verify FK tracking convergence / reachability along the path.
    Eigen::Isometry3d achieved;
    if (!kinematics_->calculate_link_transform(q, tip, achieved))
    {
      failed_waypoint_1based = wp_num;
      std::snprintf(buf, sizeof(buf), "post-IK forward kinematics failed at t=%.3fs", t);
      failure_reason = buf;
      return false;
    }
    const double pos_err = (achieved.translation() - target_position).norm();
    const double rot_err = Eigen::Quaterniond(achieved.rotation()).angularDistance(target_orientation);
    if (pos_err > kMaxStepPosErrM || rot_err > kMaxStepRotErrRad)
    {
      failed_waypoint_1based = wp_num;
      std::snprintf(
        buf, sizeof(buf),
        "IK diverged / target unreachable at t=%.3fs (pos_err=%.4f m [max %.3f], "
        "rot_err=%.4f rad [max %.3f], target=[%.3f, %.3f, %.3f])",
        t, pos_err, kMaxStepPosErrM, rot_err, kMaxStepRotErrRad,
        target_position.x(), target_position.y(), target_position.z());
      failure_reason = buf;
      return false;
    }
    if (k == steps && (pos_err > kFinalPosTolM || rot_err > kFinalRotTolRad))
    {
      failed_waypoint_1based = wp_num;
      std::snprintf(
        buf, sizeof(buf),
        "final IK pose did not converge at t=%.3fs (pos_err=%.4f m [max %.3f], "
        "rot_err=%.4f rad [max %.3f], target=[%.3f, %.3f, %.3f])",
        t, pos_err, kFinalPosTolM, rot_err, kFinalRotTolRad,
        target_position.x(), target_position.y(), target_position.z());
      failure_reason = buf;
      return false;
    }

    trajectory_msgs::msg::JointTrajectoryPoint jp;
    jp.positions.assign(q.data(), q.data() + dof_);
    jp.time_from_start = rclcpp::Duration::from_seconds(t);
    joint_traj.points.push_back(std::move(jp));
  }

  return true;
}

}  // namespace openarmx_cartesian_trajectory_controller

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  openarmx_cartesian_trajectory_controller::CartesianTrajectoryController,
  controller_interface::ControllerInterface)
