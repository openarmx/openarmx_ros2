// Official JTC computation/lifecycle; only its internal action result retention
// is bounded for the guarded high-rate topic->tracked-action bridge.
#include <cmath>
#include <joint_trajectory_controller/joint_trajectory_controller.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp_action/create_server.hpp>

namespace openarmx_torque_guard {
class GuardedJointTrajectoryController
    : public joint_trajectory_controller::JointTrajectoryController {
public:
  controller_interface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &previous) override {
    constexpr auto parameter = "guard_backend_result_timeout_s";
    auto node = get_node();
    if (!node->has_parameter(parameter))
      node->declare_parameter<double>(parameter, 2.0);
    const auto seconds = node->get_parameter(parameter).as_double();
    if (!std::isfinite(seconds) || seconds < .5 || seconds > 30.) {
      RCLCPP_ERROR(node->get_logger(), "%s must be finite in [0.5,30]", parameter);
      return controller_interface::CallbackReturn::ERROR;
    }
    const auto result = JointTrajectoryController::on_configure(previous);
    if (result != controller_interface::CallbackReturn::SUCCESS)
      return result;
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
          [](const std::vector<rclcpp::Parameter> &parameters) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            for (const auto &value : parameters) {
              if (value.get_name() == "guard_backend_result_timeout_s") {
                result.successful = false;
                result.reason = "Internal action cache timeout is configure-only; reload controller to change";
              }
            }
            return result;
          });
    }
    RCLCPP_INFO(node->get_logger(),
                "Guard backend uses official JTC with %.3f s result retention",
                seconds);
    return result;
  }
private:
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
};
} // namespace openarmx_torque_guard

PLUGINLIB_EXPORT_CLASS(openarmx_torque_guard::GuardedJointTrajectoryController,
                       controller_interface::ControllerInterface)
