#include <algorithm>
#include <chrono>
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <openarmx_interfaces/msg/torque_guard_status.hpp>
#include <openarmx_interfaces/srv/torque_guard_control.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <vector>
using Status = openarmx_interfaces::msg::TorqueGuardStatus;
using Control = openarmx_interfaces::srv::TorqueGuardControl;
using List = controller_manager_msgs::srv::ListControllers;
using Switch = controller_manager_msgs::srv::SwitchController;
static double steady() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
class Coordinator : public rclcpp::Node {
  friend struct CoordinatorLifetimeTestPeer;
  friend struct CoordinatorStartupTestPeer;
  friend struct CoordinatorIngressTestPeer;
  enum Phase {
    Idle,
    Inspect,
    Deactivate,
    ConfirmInactive,
    Ingress,
    Acknowledge,
    WaitPhysical,
    Activate,
    ConfirmActive,
    Release,
    WaitReady,
    Failed
  };
  struct Arm {
    std::string side, controller, instance;
    std::vector<std::string> controllers;
    std::vector<std::string> active_controllers;
    Status status;
    uint64_t event = 0;
    Phase phase = Idle;
    bool received = false, busy = false, was_active = false, valid_seen = false,
         heartbeat_busy = false, link_requested = false, controller_seen_active = false;
    double last = 0, deadline = 0, next_heartbeat = 0, heartbeat_deadline = 0;
    double heartbeat_ack = 0;
    double heartbeat_connect_since = 0;
    double coordination_since = 0;
    int64_t heartbeat_request = 0;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr ingress;
    double ingress_since = 0;
    bool ping_busy = false;
    int64_t ping_request = 0;
    double ping_deadline = 0, next_ping = 0;
    rclcpp::Subscription<Status>::SharedPtr sub;
    rclcpp::Client<Control>::SharedPtr control;
  };
  std::vector<std::shared_ptr<Arm>> arms_;
  rclcpp::Client<List>::SharedPtr list_;
  rclcpp::Client<Switch>::SharedPtr switch_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr startup_ready_;
  std::string scope_;
  bool current(const std::shared_ptr<Arm> &a, const std::string &id,
               uint64_t event) const {
    return a->instance == id && a->event == event;
  }
  void fail(const std::shared_ptr<Arm> &a, const std::string &why) {
    if (a->phase == Failed)
      return;
    a->phase = Failed;
    a->busy = false;
    RCLCPP_ERROR(get_logger(),
                 "%s guard coordination failed: %s; motion remains blocked",
                 a->side.c_str(), why.c_str());
  }
  void apply_inspection(const std::shared_ptr<Arm> &a, bool found,
                        bool active, bool expect_active, Phase next) {
    // A low-threshold event may precede controller loading/activation by the
    // launch spawner. Never acknowledge cleanup of a controller that can still
    // be activated for the first time afterwards. Keep the hardware gate closed
    // and heartbeat alive; the existing 10 s group deadline still applies.
    if (a->phase == Inspect &&
        (!found || (!active && !a->controller_seen_active))) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "%s guard event %lu waiting for first activation of controller '%s'",
          a->side.c_str(), a->event, a->controller.c_str());
      return;
    }
    if (!found) {
      fail(a, "configured arm controller missing");
      return;
    }
    a->controller_seen_active = a->controller_seen_active || active;
    if (a->phase == Inspect) {
      a->was_active = active;
      a->phase = a->ingress ? Ingress : (active ? Deactivate : Acknowledge);
      a->ingress_since = steady();
    } else if (active == expect_active) {
      a->phase = next;
    } else {
      fail(a, "controller state confirmation failed");
    }
  }
  void inspect(const std::shared_ptr<Arm> &a, bool expect_active, Phase next) {
    if (!list_->service_is_ready())
      return;
    a->busy = true;
    a->deadline = steady() + 2;
    auto id = a->instance;
    auto event = a->event;
    auto pending = list_->async_send_request(
        std::make_shared<List::Request>(),
        [this, a, id, event, expect_active,
         next](rclcpp::Client<List>::SharedFuture f) {
          if (!current(a, id, event) || a->phase == Failed)
            return;
          a->busy = false;
          bool found = false, active = false;
          const auto &list = f.get()->controller;
          if (a->phase == Inspect) {
            a->active_controllers.clear();
            for (const auto &c : list) {
              if (std::find(a->controllers.begin(), a->controllers.end(),
                            c.name) != a->controllers.end()) {
                found = true;
                if (c.state == "active") {
                  active = true;
                  a->active_controllers.push_back(c.name);
                }
              }
            }
          } else if (expect_active) {
            const std::vector<std::string> targets =
                a->active_controllers.empty()
                    ? std::vector<std::string>{a->controller}
                    : a->active_controllers;
            size_t found_count = 0, active_count = 0;
            for (const auto &target : targets) {
              for (const auto &c : list) {
                if (c.name == target) {
                  ++found_count;
                  if (c.state == "active")
                    ++active_count;
                  break;
                }
              }
            }
            found = (found_count == targets.size());
            active = found && (active_count == targets.size());
          } else {
            const std::vector<std::string> targets =
                a->active_controllers.empty()
                    ? std::vector<std::string>{a->controller}
                    : a->active_controllers;
            size_t found_count = 0;
            for (const auto &c : list) {
              if (std::find(targets.begin(), targets.end(), c.name) !=
                  targets.end()) {
                ++found_count;
              }
              if (std::find(a->controllers.begin(), a->controllers.end(),
                            c.name) != a->controllers.end() &&
                  c.state == "active") {
                active = true;
              }
            }
            found = (found_count == targets.size());
          }
          apply_inspection(a, found, active, expect_active, next);
        });
    // The response deadline also removes the pending request, avoiding leaks.
    removers_.push_back({a, a->deadline, [this, id = pending.request_id]() {
                           list_->remove_pending_request(id);
                         }});
  }
  struct Removal {
    std::weak_ptr<Arm> arm;
    double deadline;
    std::function<void()> remove;
  };
  std::vector<Removal> removers_;
  void change(const std::shared_ptr<Arm> &a, bool activate) {
    if (!switch_->service_is_ready())
      return;
    auto r = std::make_shared<Switch::Request>();
    r->strictness = Switch::Request::STRICT;
    r->timeout.sec = 2;
    const std::vector<std::string> targets =
        a->active_controllers.empty()
            ? std::vector<std::string>{a->controller}
            : a->active_controllers;
    auto &vec = activate ? r->activate_controllers : r->deactivate_controllers;
    vec.insert(vec.end(), targets.begin(), targets.end());
    a->busy = true;
    a->deadline = steady() + 3;
    auto id = a->instance;
    auto event = a->event;
    auto p = switch_->async_send_request(
        r,
        [this, a, id, event, activate](rclcpp::Client<Switch>::SharedFuture f) {
          if (!current(a, id, event) || a->phase == Failed)
            return;
          a->busy = false;
          if (!f.get()->ok) {
            fail(a, "controller switch rejected");
            return;
          }
          a->phase = activate ? ConfirmActive : ConfirmInactive;
        });
    removers_.push_back({a, a->deadline, [this, id = p.request_id]() {
                           switch_->remove_pending_request(id);
                         }});
  }
  void operation(const std::shared_ptr<Arm> &a, uint8_t op, Phase next,
                 bool heartbeat = false) {
    if (!a->control->service_is_ready())
      return;
    auto r = std::make_shared<Control::Request>();
    r->instance_id = a->instance;
    r->event_id = a->status.event_id;
    r->operation = op;
    a->busy = true;
    a->deadline = steady() + .5;
    auto id = a->instance;
    auto event = a->event;
    auto p = a->control->async_send_request(
        r, [this, a, id, event, next,
            heartbeat](rclcpp::Client<Control>::SharedFuture f) {
          if (!current(a, id, event) || a->phase == Failed)
            return;
          a->busy = false;
          if (!f.get()->accepted) {
            if (!heartbeat)
              fail(a, f.get()->message);
            return;
          }
          if (!heartbeat)
            a->phase = next;
        });
    removers_.push_back(
        {a, a->deadline, [client = a->control, id = p.request_id]() {
           client->remove_pending_request(id);
         }});
  }
  void heartbeat(const std::shared_ptr<Arm> &a, double now) {
    // Discovery of a service name can precede its reply endpoint matching.
    // This initial connection phase occurs before startup_ready permits
    // hardware enable. Once any heartbeat has been acknowledged, every
    // response keeps the original 0.5 s runtime deadline.
    if (a->heartbeat_connect_since == 0)
      a->heartbeat_connect_since = now;
    if (a->heartbeat_ack == 0 && now - a->heartbeat_connect_since > 10.) {
      fail(a, "initial heartbeat connection exceeded 10s deadline");
      return;
    }
    if (a->heartbeat_busy) {
      if (now > a->heartbeat_deadline) {
        a->control->remove_pending_request(a->heartbeat_request);
        a->heartbeat_busy = false;
        if (a->heartbeat_ack > 0)
          fail(a, "heartbeat response deadline exceeded");
      }
      return;
    }
    if (now < a->next_heartbeat || !a->control->service_is_ready())
      return;
    a->next_heartbeat = now + .15;
    a->heartbeat_busy = true;
    a->heartbeat_deadline = now + .5;
    auto request = std::make_shared<Control::Request>();
    request->instance_id = a->instance;
    request->operation = Control::Request::HEARTBEAT;
    a->heartbeat_request =
        a->control
            ->async_send_request(
                request,
                [this, a](rclcpp::Client<Control>::SharedFuture f) {
                  a->heartbeat_busy = false;
                  if (!f.get()->accepted)
                    fail(a, "heartbeat rejected");
                  else
                    a->heartbeat_ack = steady();
                })
            .request_id;
  }
  void tick() {
    const double now = steady();
    for (auto i = removers_.begin(); i != removers_.end();)
      if (now >= i->deadline) {
        i->remove();
        i = removers_.erase(i);
      } else
        ++i;
    for (auto &a : arms_) {
      if (!a->received || !a->status.enabled)
        continue;
      if (a->phase == Failed)
        continue;
      // Covers unavailable services as well as slow responses. Physical load
      // may remain high indefinitely; WaitPhysical intentionally has no timer.
      if (a->phase != Idle && a->phase != WaitPhysical &&
          now - a->coordination_since > 10.) {
        fail(a, "coordination phase group exceeded 10s deadline");
        continue;
      }
      if (a->ingress && a->valid_seen) {
        if (a->ping_busy && now > a->ping_deadline) {
          a->ingress->remove_pending_request(a->ping_request);
          fail(a, "trajectory ingress unresponsive");
          continue;
        }
        if (!a->ping_busy && now >= a->next_ping) {
          a->ping_busy = true;
          a->ping_deadline = now + .5;
          a->next_ping = now + .2;
          a->ping_request =
              a->ingress
                  ->async_send_request(
                      std::make_shared<std_srvs::srv::Trigger::Request>(),
                      [a](rclcpp::Client<
                          std_srvs::srv::Trigger>::SharedFuture) {
                        a->ping_busy = false;
                      })
                  .request_id;
        }
      }
      heartbeat(a, now);
      if (a->phase == Failed)
        continue;
      if (now - a->last > .5 ||
          (a->valid_seen && (!a->status.feedback_valid ||
                             now - a->status.sample_steady_s > .2))) {
        fail(a, "status stream stale: receipt_age_s=" +
                    std::to_string(now - a->last) +
                    " sample_age_s=" +
                    std::to_string(now - a->status.sample_steady_s) +
                    " feedback_valid=" +
                    std::to_string(a->status.feedback_valid) +
                    " state=" + std::to_string(a->status.state));
        continue;
      }
      if (a->busy) {
        if (now > a->deadline)
          fail(a, "service deadline exceeded");
        continue;
      }

      if (a->link_requested) {
        a->link_requested = false;
        operation(a, Control::Request::LINKED_STOP, a->phase);
        continue;
      }
      switch (a->phase) {
      case Idle:
        break;
      case Inspect:
        inspect(a, false, Acknowledge);
        break;
      case Deactivate:
        change(a, false);
        break;
      case ConfirmInactive:
        inspect(a, false, Acknowledge);
        break;
      case Ingress: {
        if (now - a->ingress_since > 5) {
          fail(a, "trajectory ingress cleanup timeout");
          break;
        }
        if (!a->ingress->service_is_ready())
          break;
        a->busy = true;
        a->deadline = now + .5;
        auto id = a->instance;
        auto event = a->event;
        auto pending = a->ingress->async_send_request(
            std::make_shared<std_srvs::srv::Trigger::Request>(),
            [this, a, id,
             event](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture f) {
              if (!current(a, id, event) || a->phase == Failed)
                return;
              a->busy = false;
              if (f.get()->success)
                a->phase = a->was_active ? Deactivate : Acknowledge;
            });
        removers_.push_back(
            {a, a->deadline, [client = a->ingress, id = pending.request_id]() {
               client->remove_pending_request(id);
             }});
        break;
      }

      case Acknowledge:
        if (a->status.state != Status::LOCKED)
          operation(a, Control::Request::CLEANUP_CONFIRMED, WaitPhysical);
        break;
      case WaitPhysical: {
        bool ready = a->status.physically_ready && a->status.cleanup_confirmed;
        if (scope_ == "both_arms")
          for (const auto &other : arms_)
            ready = ready && (other->status.state == Status::READY ||
                              (other->status.physically_ready &&
                               other->status.cleanup_confirmed));
        if (ready) {
          a->coordination_since = now;
          a->phase = a->was_active ? Activate : Release;
        }
        break;
      }
      case Activate:
        change(a, true);
        break;
      case ConfirmActive:
        inspect(a, true, Release);
        break;
      case Release:
        if (a->status.physically_ready && a->status.cleanup_confirmed)
          operation(a, Control::Request::RELEASE, WaitReady);
        else
          fail(a, "recovery conditions changed during activation");
        break;
      case WaitReady:
        if (a->status.state == Status::READY) {
          a->phase = Idle;
          RCLCPP_INFO(get_logger(),
                      "%s guard ready: new requests only, event %lu",
                      a->side.c_str(), a->event);
        }
        break;
      case Failed:
        break;
      }
    }
  }

public:
  Coordinator() : Node("torque_guard_coordinator") {
    auto sides =
        declare_parameter<std::vector<std::string>>("arms", {"left", "right"});
    scope_ = declare_parameter<std::string>("scope", "per_arm");
    if (scope_ != "per_arm" && scope_ != "both_arms")
      throw std::invalid_argument("scope");
    list_ = create_client<List>("controller_manager/list_controllers");
    switch_ = create_client<Switch>("controller_manager/switch_controller");
    for (const auto &side : sides) {
      auto a = std::make_shared<Arm>();
      a->side = side;
      a->controller = declare_parameter<std::string>(
          side + "_controller", side + "_forward_position_controller");
      a->controllers = declare_parameter<std::vector<std::string>>(
          side + "_controllers", std::vector<std::string>{});
      if (a->controllers.empty())
        a->controllers.push_back(a->controller);
      const auto gate = declare_parameter<std::string>(side + "_ingress", "");
      if (!gate.empty())
        a->ingress =
            create_client<std_srvs::srv::Trigger>(gate + "/cleanup_ready");
      const auto prefix = "openarmx_" + side + "_hardware_params/";
      a->control = create_client<Control>(prefix + "torque_guard_control");
      a->sub = create_subscription<Status>(
          prefix + "torque_guard_status",
          rclcpp::QoS(1).reliable().transient_local(),
          [this, weak = std::weak_ptr<Arm>(a)](Status::ConstSharedPtr m) {
            auto a = weak.lock();
            if (!a) return;
            const bool restarted = a->received && a->instance != m->instance_id;
            a->last = steady();
            a->status = *m;
            a->received = true;
            a->valid_seen = a->valid_seen || m->feedback_valid;
            a->instance = m->instance_id;
            if (restarted) {
              fail(a, "hardware instance changed; restart coordinated control "
                      "stack");
              return;
            }
            if (a->phase == Failed)
              return;
            if (m->state >= Status::STOPPING && m->state != Status::READY &&
                m->event_id != a->event) {
              a->event = m->event_id;
              a->coordination_since = steady();
              a->phase = Inspect;
              a->busy = false;
              RCLCPP_WARN(get_logger(),
                          "%s torque protection event %lu, J%d: terminating "
                          "current arm controller task",
                          a->side.c_str(), a->event, m->trigger_joint);
              if (scope_ == "both_arms")
                for (auto &peer : arms_)
                  if (peer != a && peer->received &&
                      (peer->status.state < Status::STOPPING ||
                       peer->status.state == Status::READY))
                    peer->link_requested = true;
            }
          });
      arms_.push_back(a);
    }
    startup_ready_ = create_service<std_srvs::srv::Trigger>(
        "~/startup_ready",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          const auto now = steady();
          for (const auto &a : arms_) {
            if (a->phase == Failed) {
              response->message = "FAILED: " + a->side + " coordinator is locked";
              return;
            }
            if (!a->received || now - a->last > .5 ||
                !a->status.enabled || a->instance.empty() ||
                a->heartbeat_ack <= 0 || now - a->heartbeat_ack > .5) {
              response->message = "waiting for " + a->side +
                                  " status and heartbeat acknowledgement";
              return;
            }
          }
          response->success = true;
          response->message = "all configured arms have fresh status and acknowledged heartbeats";
        });
    timer_ =
        create_wall_timer(std::chrono::milliseconds(20), [this]() { tick(); });
  }
  ~Coordinator() override {
    // The single-threaded executor has stopped before destruction. Remove
    // pending callbacks while their Arm/client owners are still alive; a
    // callback capturing Arm can otherwise retain its own client indefinitely.
    timer_.reset();
    removers_.clear();
    list_->prune_pending_requests();
    switch_->prune_pending_requests();
    for (auto &a : arms_) {
      a->sub.reset();
      a->control->prune_pending_requests();
      if (a->ingress) a->ingress->prune_pending_requests();
    }
    arms_.clear();
  }
};
#ifndef OPENARMX_COORDINATOR_LIFETIME_TEST
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Coordinator>());
  rclcpp::shutdown();
}
#endif
