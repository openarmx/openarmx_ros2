#!/usr/bin/env python3
"""Activate controllers that were loaded/configured while hardware was inactive."""
import argparse
import sys
import time

import rclpy
from controller_manager_msgs.srv import ListControllers, SwitchController


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('controllers', nargs='+')
    parser.add_argument('--controller-manager', required=True)
    parser.add_argument('--timeout', type=float, default=60.0)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = rclpy.create_node('openarmx_controller_activation')
    base = args.controller_manager.rstrip('/')
    listing = node.create_client(ListControllers, base + '/list_controllers')
    switching = node.create_client(SwitchController, base + '/switch_controller')
    deadline = time.monotonic() + args.timeout

    def call(client, request):
        while not client.wait_for_service(timeout_sec=0.1):
            if time.monotonic() >= deadline:
                raise RuntimeError('Service unavailable: ' + client.srv_name)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(
            node, future, timeout_sec=max(0.0, deadline - time.monotonic()))
        if not future.done() or future.result() is None:
            raise RuntimeError('Service timed out: ' + client.srv_name)
        return future.result()

    try:
        response = call(listing, ListControllers.Request())
        states = {item.name: item.state for item in response.controller}
        missing = [name for name in args.controllers if name not in states]
        if missing:
            raise RuntimeError('Controllers not loaded: ' + ', '.join(missing))
        wrong = [name for name in args.controllers if states[name] != 'inactive']
        if wrong:
            raise RuntimeError('Controllers are not inactive before activation: ' + ', '.join(
                f'{name}={states[name]}' for name in wrong))
        request = SwitchController.Request()
        request.activate_controllers = list(args.controllers)
        request.strictness = SwitchController.Request.STRICT
        request.activate_asap = False
        request.timeout.sec = 5
        result = call(switching, request)
        if not result.ok:
            raise RuntimeError('Controller activation rejected')
        response = call(listing, ListControllers.Request())
        states = {item.name: item.state for item in response.controller}
        wrong = [name for name in args.controllers if states.get(name) != 'active']
        if wrong:
            raise RuntimeError('Controller activation not confirmed: ' + ', '.join(
                f'{name}={states.get(name, "missing")}' for name in wrong))
        node.get_logger().info('All controllers activated successfully')
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception as error:
        node.get_logger().error('Controller activation failed: ' + str(error))
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
