// Explicit opt-in bridge for legacy eight-element position commands.
#include <cmath>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
class LegacyAdapter : public rclcpp::Node {
  using Msg = std_msgs::msg::Float64MultiArray;
  std::vector<rclcpp::Subscription<Msg>::SharedPtr> subs_;

public:
  LegacyAdapter() : Node("legacy_position_splitter") {
    for (const std::string side : {"left", "right"}) {
      auto arm = create_publisher<Msg>(
          side + "_forward_position_controller/commands", 1);
      auto hand =
          create_publisher<Msg>(side + "_gripper_controller/commands", 1);
      subs_.push_back(create_subscription<Msg>(
          "legacy/" + side + "/commands", 1, [arm, hand](Msg::SharedPtr m) {
            if (m->data.size() != 8)
              return;
            for (double x : m->data)
              if (!std::isfinite(x))
                return;
            if (m->data[7] < 0 || m->data[7] > .044)
              return;
            Msg a, g;
            a.data.assign(m->data.begin(), m->data.begin() + 7);
            g.data = {m->data[7]};
            arm->publish(a);
            hand->publish(g);
          }));
    }
  }
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LegacyAdapter>());
  rclcpp::shutdown();
}
