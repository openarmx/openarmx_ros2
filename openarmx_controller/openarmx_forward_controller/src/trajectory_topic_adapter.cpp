#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>

class TrajectoryTopicAdapter final : public rclcpp::Node
{
public:
  using Action = control_msgs::action::FollowJointTrajectory;
  using Client = rclcpp_action::Client<Action>;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Action>;

  TrajectoryTopicAdapter()
  : Node("mit_trajectory_topic_adapter")
  {
    const auto arm = declare_parameter<std::string>("arm", "left");
    if (arm != "left" && arm != "right") {
      throw std::runtime_error("arm must be left/right");
    }
    const auto controller = arm + "_joint_trajectory_controller";
    action_client_ = rclcpp_action::create_client<Action>(
      this, controller + "/follow_joint_trajectory");
    trajectory_subscription_ = create_subscription<trajectory_msgs::msg::JointTrajectory>(
      controller + "/joint_trajectory", rclcpp::QoS(1).reliable(),
      [this](trajectory_msgs::msg::JointTrajectory::ConstSharedPtr message) {
        if (!message || message->points.empty()) {
          RCLCPP_WARN(get_logger(), "Ignoring empty joint trajectory topic message");
          return;
        }
        if (!action_client_->wait_for_action_server(std::chrono::milliseconds(100))) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "FollowJointTrajectory action server is not available");
          return;
        }
        if (active_goal_) {
          pending_trajectory_ = message;
          if (!canceling_) {
            canceling_ = true;
            auto handle = active_goal_;
            action_client_->async_cancel_goal(
              handle,
              [this, handle](const Client::CancelResponse::SharedPtr &) {
                if (active_goal_ == handle && pending_trajectory_) {
                  // Wait for result_callback to clear active_goal_ and dispatch;
                  // if already cleared, dispatch now.
                  return;
                }
                canceling_ = false;
                flush_pending();
              });
          }
          return;
        }
        send_trajectory(message);
      });
  }

private:
  void send_trajectory(const trajectory_msgs::msg::JointTrajectory::ConstSharedPtr & message)
  {
    if (!message || message->points.empty()) {
      return;
    }
    Action::Goal goal;
    goal.trajectory = *message;
    Client::SendGoalOptions options;
    options.goal_response_callback =
      [this](GoalHandle::SharedPtr handle) {
        if (!handle) {
          RCLCPP_WARN(get_logger(), "Trajectory topic goal was rejected");
          active_goal_.reset();
          canceling_ = false;
          flush_pending();
          return;
        }
        active_goal_ = handle;
        RCLCPP_INFO(get_logger(), "Forwarded joint_trajectory topic to action");
      };
    options.result_callback =
      [this](const GoalHandle::WrappedResult &) {
        active_goal_.reset();
        canceling_ = false;
        flush_pending();
      };
    goal_handle_future_ = action_client_->async_send_goal(goal, options);
  }

  void flush_pending()
  {
    if (active_goal_ || canceling_ || !pending_trajectory_) {
      return;
    }
    auto next = std::move(pending_trajectory_);
    send_trajectory(next);
  }

  Client::SharedPtr action_client_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr
    trajectory_subscription_;
  GoalHandle::SharedPtr active_goal_;
  std::shared_future<GoalHandle::SharedPtr> goal_handle_future_;
  trajectory_msgs::msg::JointTrajectory::ConstSharedPtr pending_trajectory_;
  bool canceling_{false};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrajectoryTopicAdapter>());
  rclcpp::shutdown();
  return 0;
}
