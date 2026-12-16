#!/usr/bin/env python3
"""Publish one small Cartesian step to the official Cartesian controller.

Use with the fake or real CSP Cartesian launch after the target controller is
active. The target is derived from the current TF pose, so the demo does not
need a hard-coded robot geometry.
"""
import argparse
import math

import rclpy
from geometry_msgs.msg import Transform
from rclpy.duration import Duration
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint


class CartesianDemo(Node):
    def __init__(self, args):
        super().__init__('openarmx_cartesian_demo')
        self.args = args
        self.base = args.base_frame
        self.tcp = args.tcp_frame or f'openarmx_{args.side}_link7_pico'
        self.topic = f'/{args.side}_joint_trajectory_controller/cartesian_reference'
        self.publisher = self.create_publisher(MultiDOFJointTrajectory, self.topic, 1)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

    def publish_step(self):
        try:
            current = self.tf.lookup_transform(
                self.base, self.tcp, rclpy.time.Time(), timeout=Duration(seconds=1.0))
        except TransformException as error:
            self.get_logger().error(f'等待 TF {self.base} -> {self.tcp} 失败：{error}')
            return False

        source = current.transform
        target = Transform()
        target.translation.x = source.translation.x + self.args.offset_x
        target.translation.y = source.translation.y + self.args.offset_y
        target.translation.z = source.translation.z + self.args.offset_z
        target.rotation = source.rotation
        values = (target.translation.x, target.translation.y, target.translation.z,
                  target.rotation.x, target.rotation.y, target.rotation.z, target.rotation.w)
        if not all(math.isfinite(value) for value in values):
            self.get_logger().error('TF 中存在非有限数值，已停止发布')
            return False

        message = MultiDOFJointTrajectory()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.base
        point = MultiDOFJointTrajectoryPoint()
        point.transforms.append(target)
        point.time_from_start = Duration(seconds=self.args.duration).to_msg()
        message.points.append(point)
        self.publisher.publish(message)
        self.get_logger().info(
            f'已发布 {self.topic}，偏移=({self.args.offset_x:.4f}, '
            f'{self.args.offset_y:.4f}, {self.args.offset_z:.4f}) m，持续 {self.args.duration:.2f} s')
        return True


def main():
    parser = argparse.ArgumentParser(description='OpenArmX Cartesian controller CSP demo')
    parser.add_argument('--side', choices=('left', 'right'), default='left')
    parser.add_argument('--base-frame', default='openarmx_body_link0')
    parser.add_argument('--tcp-frame')
    parser.add_argument('--offset-x', type=float, default=0.0)
    parser.add_argument('--offset-y', type=float, default=0.0)
    parser.add_argument('--offset-z', type=float, default=0.01)
    parser.add_argument('--duration', type=float, default=1.0)
    args = parser.parse_args()
    if args.duration <= 0 or not all(math.isfinite(value) for value in
                                     (args.offset_x, args.offset_y, args.offset_z, args.duration)):
        parser.error('offset 和 duration 必须是有限数值，duration 必须大于零')

    rclpy.init()
    node = CartesianDemo(args)
    try:
        deadline = node.get_clock().now() + Duration(seconds=5.0)
        while rclpy.ok() and node.get_clock().now() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.publish_step():
                break
        else:
            node.get_logger().error('没有获得可用 TF，未发布 Cartesian 目标')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
