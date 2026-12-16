// Guarded public ingress; the backend inherits official JTC control behavior.
// Its private action-result retention is bounded by GuardedJTC configuration.
// All topic trajectories also become tracked backend actions, so cleanup has
// an observable completion barrier instead of relying on DDS queue timing.
#include <algorithm>
#include <chrono>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <control_msgs/msg/joint_trajectory_controller_state.hpp>
#include <openarmx_interfaces/msg/torque_guard_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <vector>
#include <sstream>
using Action = control_msgs::action::FollowJointTrajectory;
using ServerHandle = rclcpp_action::ServerGoalHandle<Action>;
using ClientHandle = rclcpp_action::ClientGoalHandle<Action>;
using Status = openarmx_interfaces::msg::TorqueGuardStatus;
static double steady() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
class TrajectoryGate : public rclcpp::Node {
  friend struct TrajectoryGateTestPeer;
  struct Request {
    std::shared_ptr<ServerHandle> upstream;
    ClientHandle::SharedPtr backend;
    uint64_t epoch;
    bool finished = false;
    bool cancel_requested = false;
    double dispatched = steady();
  };
  std::vector<std::shared_ptr<Request>> requests_;
  static constexpr size_t max_pending_requests_ = 8;
  trajectory_msgs::msg::JointTrajectory::ConstSharedPtr pending_topic_;
  uint64_t epoch_{0};
  bool allowed_{false};
  double receipt_{0}, boundary_{0};
  std::string instance_;
  rclcpp_action::Client<Action>::SharedPtr client_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp::Subscription<Status>::SharedPtr status_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr topic_;
  rclcpp::Publisher<
      control_msgs::msg::JointTrajectoryControllerState>::SharedPtr state_pub_,
      legacy_state_pub_;
  rclcpp::Subscription<
      control_msgs::msg::JointTrajectoryControllerState>::SharedPtr state_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cleanup_;
  rclcpp::TimerBase::SharedPtr timer_;
  bool fresh() const { return allowed_ && steady() - receipt_ < .2; }
  bool has_capacity() const {
    return std::count_if(requests_.begin(), requests_.end(),
                         [](const auto &r) { return !r->finished; }) <
           max_pending_requests_;
  }
  bool responses_complete() const {
    return std::none_of(requests_.begin(), requests_.end(),
        [](const auto &r) { return !r->finished && !r->backend; });
  }
  void cancel_backend(const std::shared_ptr<Request> &r) {
    // A later accepted JTC goal replaces the previous goal's monitor timer.
    // Let every already dispatched send-goal response arrive before sending
    // cancellation: no in-flight acceptance may supersede a canceling goal.
    if (responses_complete() && r->backend && !r->cancel_requested && !r->finished) {
      client_->async_cancel_goal(r->backend);
      r->cancel_requested = true;
    }
  }
  void terminate(const std::shared_ptr<Request> &r, const std::string &why) {
    if (r->upstream && r->upstream->is_active()) {
      auto result = std::make_shared<Action::Result>();
      result->error_code = Action::Result::PATH_TOLERANCE_VIOLATED;
      result->error_string = why;
      if (r->upstream->is_canceling())
        r->upstream->canceled(result);
      else
        r->upstream->abort(result);
    }
    cancel_backend(r);
  }
  void block(const std::string &why) {
    pending_topic_.reset();
    if (allowed_) {
      allowed_ = false;
      ++epoch_;
    }
    for (auto &r : requests_)
      if (!r->finished)
        terminate(r, why);
  }
  bool valid_stamp(const trajectory_msgs::msg::JointTrajectory &t) const {
    if (t.header.stamp.sec < 0 || t.header.stamp.nanosec >= 1000000000u)
      return false;
    const double stamp = rclcpp::Time(t.header.stamp).seconds();
    return stamp == 0 || stamp >= boundary_;
  }
  void flush_topic() {
    if (!pending_topic_ || !fresh() || !has_capacity() ||
        !client_->action_server_is_ready())
      return;
    auto pending = std::move(pending_topic_);
    if (valid_stamp(*pending)) {
      Action::Goal goal;
      goal.trajectory = *pending;
      forward(goal);
    }
  }
  void forward(const Action::Goal &goal,
               std::shared_ptr<ServerHandle> upstream = {}) {
    auto r = std::make_shared<Request>();
    r->upstream = upstream;
    r->epoch = epoch_;
    requests_.push_back(r);
    const std::weak_ptr<Request> weak_request = r;
    rclcpp_action::Client<Action>::SendGoalOptions options;
    options.goal_response_callback = [this, weak_request](ClientHandle::SharedPtr handle) {
      const auto r = weak_request.lock();
      if (!r) return;
      r->backend = handle;
      if (!handle) {
        r->finished = true;
        terminate(r, "Backend JTC rejected trajectory");
        return;
      }
      if (r->epoch != epoch_ || !fresh() ||
          (r->upstream && r->upstream->is_canceling()))
        terminate(r, "Torque guard or cancellation invalidated request");
      if (responses_complete())
        for (const auto &request : requests_)
          if (!request->finished && (request->epoch != epoch_ || !fresh() ||
              (request->upstream && request->upstream->is_canceling())))
            terminate(request, "All send-goal responses drained; cancel invalidated request");
    };
    // Request owns the client handle. Humble keeps callbacks in that handle
    // after completion, so strong Request captures would form a permanent
    // Request -> handle -> callback -> Request cycle for every streamed goal.
    options.feedback_callback =
        [weak_request](ClientHandle::SharedPtr,
            const std::shared_ptr<const Action::Feedback> feedback) {
          const auto r = weak_request.lock();
          if (!r) return;
          if (r->upstream && r->upstream->is_active() &&
              !r->upstream->is_canceling())
            r->upstream->publish_feedback(
                std::make_shared<Action::Feedback>(*feedback));
        };
    options.result_callback = [weak_request, logger=get_logger()](const ClientHandle::WrappedResult &result) {
      const auto r = weak_request.lock();
      if (!r) return;
      r->finished = result.code == rclcpp_action::ResultCode::SUCCEEDED ||
                    result.code == rclcpp_action::ResultCode::ABORTED ||
                    result.code == rclcpp_action::ResultCode::CANCELED;
      if (!r->finished)
        RCLCPP_ERROR(logger, "Backend returned UNKNOWN result; cleanup remains unconfirmed");
      if (!r->upstream || !r->upstream->is_active())
        return;
      if (r->upstream->is_canceling())
        r->upstream->canceled(result.result);
      else if (result.code == rclcpp_action::ResultCode::SUCCEEDED)
        r->upstream->succeed(result.result);
      else
        r->upstream->abort(result.result);
    };
    try {
      client_->async_send_goal(goal, options);
    } catch (const std::exception &e) {
      r->finished = true;
      terminate(r, e.what());
    }
  }

public:
  TrajectoryGate() : Node("torque_guard_trajectory_gate") {
    const auto side = declare_parameter<std::string>("arm", "left");
    const auto backend =
        declare_parameter<std::string>("backend", side + "_torque_guard_jtc");
    const auto external = declare_parameter<std::string>(
        "external", side + "_joint_trajectory_controller");
    client_ = rclcpp_action::create_client<Action>(
        this, backend + "/follow_joint_trajectory");
    server_ = rclcpp_action::create_server<Action>(
        this, external + "/follow_joint_trajectory",
        [this](const rclcpp_action::GoalUUID &,
               std::shared_ptr<const Action::Goal> goal) {
          return fresh() && has_capacity() && client_->action_server_is_ready() &&
                         valid_stamp(goal->trajectory)
                     ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE
                     : rclcpp_action::GoalResponse::REJECT;
        },
        [this](std::shared_ptr<ServerHandle> h) {
          for (auto &r : requests_)
            if (r->upstream == h && r->backend)
              cancel_backend(r);
          return rclcpp_action::CancelResponse::ACCEPT;
        },
        [this](std::shared_ptr<ServerHandle> h) {
          pending_topic_.reset();
          if (fresh() && has_capacity())
            forward(*h->get_goal(), h);
          else {
            auto r = std::make_shared<Request>();
            r->upstream = h;
            terminate(r, "Guard changed before trajectory dispatch");
          }
        });
    topic_ = create_subscription<trajectory_msgs::msg::JointTrajectory>(
        external + "/joint_trajectory", rclcpp::QoS(1).reliable(),
        [this](trajectory_msgs::msg::JointTrajectory::ConstSharedPtr t) {
          if (!fresh() || !client_->action_server_is_ready() ||
              !valid_stamp(*t))
            return;
          if (t->points.empty()) {
            pending_topic_.reset();
            for (auto &r : requests_)
              if (!r->finished)
                terminate(r, "Empty trajectory requested hold");
            return;
          }
          // Bound in-flight service traffic. Under a burst retain only the
          // newest undispatched topic trajectory; public actions are rejected
          // at capacity. Never forget an already dispatched backend request.
          pending_topic_ = t;
          flush_topic();
        });
    status_ = create_subscription<Status>(
        "openarmx_" + side + "_hardware_params/torque_guard_status",
        rclcpp::QoS(1).reliable().transient_local(),
        [this](Status::ConstSharedPtr s) {
          receipt_ = steady();
          const bool restarted =
              !instance_.empty() && instance_ != s->instance_id;
          instance_ = s->instance_id;
          const bool next =
              !restarted && s->enabled && s->feedback_valid &&
              steady() - s->sample_steady_s < .2 &&
              (s->state == Status::NORMAL || s->state == Status::PENDING ||
               s->state == Status::READY);
          if (!next)
            block("Torque protection: trajectory terminated; submit a new goal "
                  "after recovery");
          else if (!allowed_) {
            boundary_ = now().seconds();
            allowed_ = true;
          }
        });
    cleanup_ = create_service<std_srvs::srv::Trigger>(
        "~/cleanup_ready",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr response) {
          response->success =
              !allowed_ &&
              std::all_of(requests_.begin(), requests_.end(),
                          [](const auto &r) { return r->finished; });
          response->message =
              response->success
                  ? "All prior backend actions reached terminal state"
                  : "Waiting for guarded ingress cleanup";
          if (!response->success && !allowed_) {
            std::ostringstream detail;
            detail << "; tracked=" << requests_.size() << ", pending=";
            size_t shown = 0;
            for (const auto &request : requests_) {
              if (!request->finished) {
                if (++shown > 5) { detail << "..."; break; }
                detail << "[age=" << steady()-request->dispatched
                       << ", backend=";
                if (request->backend)
                  detail << static_cast<int>(request->backend->get_status());
                else
                  detail << "awaiting-response";
                detail << "]";
              }
            }
            response->message += detail.str();
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s",
                                 response->message.c_str());
          }
        });
    state_pub_ =
        create_publisher<control_msgs::msg::JointTrajectoryControllerState>(
            external + "/controller_state", 10);
    legacy_state_pub_ =
        create_publisher<control_msgs::msg::JointTrajectoryControllerState>(
            external + "/state", 10);
    state_sub_ =
        create_subscription<control_msgs::msg::JointTrajectoryControllerState>(
            backend + "/controller_state", rclcpp::QoS(1).best_effort(),
            [this](control_msgs::msg::JointTrajectoryControllerState::
                       ConstSharedPtr m) {
              state_pub_->publish(*m);
              legacy_state_pub_->publish(*m);
            });
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {
      if (allowed_ && !fresh())
        block("Torque guard status stale");
      for (const auto &request : requests_)
        if (!request->finished && (request->epoch != epoch_ || !fresh() ||
            (request->upstream && request->upstream->is_canceling())))
          terminate(request, "Deferred invalidated trajectory cancellation");
      requests_.erase(std::remove_if(requests_.begin(), requests_.end(),
                                     [](const auto &r) { return r->finished; }),
                      requests_.end());
      flush_topic();
    });
  }
};
#ifndef OPENARMX_TRAJECTORY_GATE_LIFETIME_TEST
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrajectoryGate>());
  rclcpp::shutdown();
}
#endif
