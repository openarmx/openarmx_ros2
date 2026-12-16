#!/usr/bin/env python3
"""Send a small FollowJointTrajectory goal through the MIT trajectory adapter."""
import argparse
import math

import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class MitTrajectoryDemo(Node):
    def __init__(self, args):
        super().__init__('openarmx_mit_trajectory_demo')
        self.side = args.side
        namespace = args.namespace.strip('/')
        prefix = f'/{namespace}' if namespace else ''
        self.names = [f'openarmx_{args.side}_joint{i}' for i in range(1, 8)]
        self.state = None
        self.sub = self.create_subscription(
            JointState, f'{prefix}/joint_states' if prefix else '/joint_states',
            self.on_state, 1)
        self.client = ActionClient(
            self, FollowJointTrajectory,
            f'{prefix}/{args.side}_joint_trajectory_controller/follow_joint_trajectory')

    def on_state(self, message):
        positions = []
        for name in self.names:
            if name not in message.name:
                return
            index = message.name.index(name)
            if index >= len(message.position) or not math.isfinite(message.position[index]):
                return
            positions.append(message.position[index])
        self.state = positions

    def send(self, offset, duration):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = JointTrajectory()
        goal.trajectory.joint_names = self.names
        point = JointTrajectoryPoint()
        point.positions = list(self.state)
        point.positions[0] += offset
        point.time_from_start = Duration(seconds=duration).to_msg()
        goal.trajectory.points.append(point)
        self.get_logger().info(
            f'发送 MIT FollowJointTrajectory 目标：{self.side} J1 偏移 '
            f'{offset:.4f} rad，持续 {duration:.2f} s')
        goal_future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, goal_future, timeout_sec=5.0)
        if not goal_future.done() or goal_future.result() is None:
            self.get_logger().error('FollowJointTrajectory goal 未返回')
            return False
        handle = goal_future.result()
        if not handle.accepted:
            self.get_logger().error('FollowJointTrajectory goal 被拒绝')
            return False
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future, timeout_sec=duration + 5.0)
        if not result_future.done() or result_future.result() is None:
            self.get_logger().error('FollowJointTrajectory result 未返回')
            return False
        result = result_future.result().result
        self.get_logger().info(f'MIT 轨迹完成，error_code={result.error_code}')
        return result.error_code == 0


def main():
    parser = argparse.ArgumentParser(description='OpenArmX MIT trajectory action demo')
    parser.add_argument('--side', choices=('left', 'right'), default='left')
    parser.add_argument('--namespace', default='')
    parser.add_argument('--offset', type=float, default=0.02)
    parser.add_argument('--duration', type=float, default=1.0)
    args = parser.parse_args()
    if not math.isfinite(args.offset) or not math.isfinite(args.duration) or args.duration <= 0:
        parser.error('offset 必须有限，duration 必须大于零')
    rclpy.init()
    node = MitTrajectoryDemo(args)
    try:
        if not node.client.wait_for_server(timeout_sec=5.0):
            node.get_logger().error('FollowJointTrajectory action 不在线')
            return 2
        deadline = node.get_clock().now() + Duration(seconds=5.0)
        while rclpy.ok() and node.state is None and node.get_clock().now() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.state is None:
            node.get_logger().error('尚未收到完整的七关节 joint_states')
            return 3
        return 0 if node.send(args.offset, args.duration) else 4
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
