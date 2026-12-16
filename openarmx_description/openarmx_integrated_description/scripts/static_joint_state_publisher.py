#!/usr/bin/env python3
"""Publish zero joint states for the description-only RViz launch.

The real bringup publishes joint_states from ros2_control.  The lightweight
description launch has no hardware or joint_state_publisher package available
on every workstation, so it needs a small deterministic zero-state source for
robot_state_publisher to publish movable-link TFs.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class StaticJointStatePublisher(Node):
    def __init__(self):
        super().__init__("static_joint_state_publisher")
        self.declare_parameter("bimanual", "false")
        self.declare_parameter("hand", "true")
        bimanual = str(self.get_parameter("bimanual").value).lower() in ("1", "true", "yes", "on")
        hand = str(self.get_parameter("hand").value).lower() in ("1", "true", "yes", "on")
        arms = ("left", "right") if bimanual else ("",)
        self.names = []
        for arm in arms:
            prefix = f"openarmx_{arm}_" if arm else "openarmx_"
            self.names.extend(f"{prefix}joint{i}" for i in range(1, 8))
            if hand:
                self.names.append(f"{prefix}finger_joint1")
        self.publisher = self.create_publisher(JointState, "/joint_states", 10)
        self.timer = self.create_timer(1.0 / 30.0, self.publish)
        self.guard = self.create_timer(1.0, self.check_for_live_state_publisher)
        self.get_logger().info(
            f"Publishing zero pose for {len(self.names)} display joints; "
            "will stop automatically if another /joint_states publisher appears")

    def check_for_live_state_publisher(self):
        publishers = self.get_publishers_info_by_topic("/joint_states")
        # This display helper contributes one endpoint. If ros2_control (or a
        # real joint-state publisher) appears, yield the topic to it.
        if len(publishers) > 1:
            self.timer.cancel()
            self.guard.cancel()
            self.get_logger().warn(
                "Detected another /joint_states publisher; stopping zero-state output "
                "so live robot state remains authoritative")

    def publish(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.names
        msg.position = [0.0] * len(self.names)
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = StaticJointStatePublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
