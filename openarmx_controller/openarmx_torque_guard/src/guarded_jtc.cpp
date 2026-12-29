// Official JTC computation/lifecycle; bounded action result retention plus
// read-only ~/command_joint_states mirror (default 100 Hz, configurable).
#include <atomic>
#include <cmath>
#include <memory>
#include <joint_trajectory_controller/joint_trajectory_controller.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp_action/create_server.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace openarmx_torque_guard {
class GuardedJointTrajectoryController
    : public joint_trajectory_controller::JointTrajectoryController {
public:
  controller_interface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &previous) override {
    constexpr auto parameter = "guard_backend_result_timeout_s";
    constexpr auto rate_param = "command_state_publish_rate";
    auto node = get_node();
    if (!node->has_parameter(parameter))
      node->declare_parameter<double>(parameter, 2.0);
    if (!node->has_parameter(rate_param))
      node->declare_parameter<double>(rate_param, 100.0);
    const auto seconds = node->get_parameter(parameter).as_double();
    if (!std::isfinite(seconds) || seconds < .5 || seconds > 30.) {
      RCLCPP_ERROR(node->get_logger(), "%s must be finite in [0.5,30]", parameter);
      return controller_interface::CallbackReturn::ERROR;
    }
    const auto pub_rate = node->get_parameter(rate_param).as_double();
    if (!std::isfinite(pub_rate) || pub_rate < 0.0 || pub_rate > 1000.0) {
      RCLCPP_ERROR(node->get_logger(), "%s must be finite in [0,1000]", rate_param);
      return controller_interface::CallbackReturn::ERROR;
    }
    command_state_publish_rate_.store(pub_rate, std::memory_order_relaxed);
    const auto result = JointTrajectoryController::on_configure(previous);
    if (result != controller_interface::CallbackReturn::SUCCESS)
      return result;
    command_joint_state_pub_ =
        std::make_unique<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(
            node->create_publisher<sensor_msgs::msg::JointState>(
                "~/command_joint_states", rclcpp::QoS(1)));
    command_joint_state_pub_->msg_.name = command_joint_names_;
    command_joint_state_pub_->msg_.position.assign(dof_, 0.0);
    command_joint_state_pub_->msg_.velocity.assign(dof_, 0.0);
    command_joint_state_pub_->msg_.effort.assign(dof_, 0.0);
    // Configuration occurs before activation, with no accepted backend goals.
    // Recreate only the transport endpoint, keeping all official callbacks.
    action_server_.reset();
    auto options = rcl_action_server_get_default_options();
    options.result_timeout.nanoseconds = static_cast<int64_t>(seconds * 1e9);
    std::string action_name = node->get_namespace();
    if (action_name != "/") action_name += "/";
    action_name += std::string(node->get_name()) + "/follow_joint_trajectory";
    action_server_ = rclcpp_action::create_server<FollowJTrajAction>(
        node, action_name,
        [this](const rclcpp_action::GoalUUID &uuid,
               std::shared_ptr<const FollowJTrajAction::Goal> goal) {
          return goal_received_callback(uuid, goal);
        },
        [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowJTrajAction>> goal) {
          return goal_cancelled_callback(goal);
        },
        [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<FollowJTrajAction>> goal) {
          goal_accepted_callback(goal);
        }, options);
    // Humble auto-declares YAML overrides before on_configure, so a descriptor
    // on declare_parameter alone cannot enforce this contract for overrides.
    // Freeze this transport option after configuration; reloading the plugin
    // is required to change it, including after cleanup/reconfiguration.
    if (!parameter_guard_) {
      parameter_guard_ = node->add_on_set_parameters_callback(
          [this](const std::vector<rclcpp::Parameter> &parameters) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            for (const auto &value : parameters) {
              if (value.get_name() == "guard_backend_result_timeout_s") {
                result.successful = false;
                result.reason = "Internal action cache timeout is configure-only; reload controller to change";
              } else if (value.get_name() == "command_state_publish_rate") {
                const double r = value.as_double();
                if (!std::isfinite(r) || r < 0.0 || r > 1000.0) {
                  result.successful = false;
                  result.reason = "command_state_publish_rate must be finite in [0, 1000]";
                } else {
                  command_state_publish_rate_.store(r, std::memory_order_relaxed);
                }
              }
            }
            return result;
          });
    }
    RCLCPP_INFO(node->get_logger(),
                "Guard backend uses official JTC with %.3f s result retention (command_joint_states=%.1f Hz)",
                seconds, pub_rate);
    return result;
  }

  controller_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &previous) override {
    cmd_state_pub_accum_s_ = 0.0;
    return JointTrajectoryController::on_activate(previous);
  }

  controller_interface::return_type
  update(const rclcpp::Time &time, const rclcpp::Duration &period) override {
    const auto ret = JointTrajectoryController::update(time, period);
    if (ret != controller_interface::return_type::OK) return ret;
    const double rate = command_state_publish_rate_.load(std::memory_order_relaxed);
    double dt = period.seconds();
    if (!std::isfinite(dt) || dt <= 0.0 || dt > 0.1) dt = 0.004;
    if (rate > 0.0 && command_joint_state_pub_) {
      const double pub_period = 1.0 / rate;
      cmd_state_pub_accum_s_ += dt;
      if (cmd_state_pub_accum_s_ + 1e-6 >= pub_period) {
        cmd_state_pub_accum_s_ = (cmd_state_pub_accum_s_ >= pub_period)
                                     ? std::fmod(cmd_state_pub_accum_s_, pub_period)
                                     : 0.0;
        if (command_joint_state_pub_->trylock()) {
          auto &js = command_joint_state_pub_->msg_;
          js.header.stamp = time;
          for (size_t i = 0; i < dof_; ++i) {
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

private:
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
  std::unique_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>
      command_joint_state_pub_;
  std::atomic<double> command_state_publish_rate_{100.0};
  double cmd_state_pub_accum_s_{0.0};
};
} // namespace openarmx_torque_guard

PLUGINLIB_EXPORT_CLASS(openarmx_torque_guard::GuardedJointTrajectoryController,
                       controller_interface::ControllerInterface)
