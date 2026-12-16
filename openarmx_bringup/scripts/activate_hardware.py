#!/usr/bin/env python3
"""Configure every component before enabling any; verify each transition."""
import argparse
import sys
import time

import rclpy
from controller_manager_msgs.srv import ListHardwareComponents, SetHardwareComponentState
from lifecycle_msgs.msg import State
from std_srvs.srv import Trigger


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('components', nargs='+')
    parser.add_argument('--controller-manager', required=True)
    parser.add_argument('--timeout', type=float, default=60.0)
    parser.add_argument('--guard-coordinator',
                        help='require the named coordinator startup-ready service before enabling')
    phase = parser.add_mutually_exclusive_group()
    phase.add_argument('--inactive-only', action='store_true',
                       help='configure hardware and leave every component inactive')
    phase.add_argument('--active-only', action='store_true',
                       help='activate already configured inactive hardware components')
    args, ros_args = parser.parse_known_args()
    if args.guard_coordinator and not args.active_only:
        parser.error('--guard-coordinator requires --active-only')
    rclpy.init(args=ros_args)
    node = rclpy.create_node('openarmx_hardware_activation')
    base = args.controller_manager.rstrip('/')
    listing = node.create_client(ListHardwareComponents, base + '/list_hardware_components')
    setting = node.create_client(SetHardwareComponentState, base + '/set_hardware_component_state')
    deadline = time.monotonic() + args.timeout

    def call(client, request, end=None):
        if end is None:
            end = min(deadline, time.monotonic() + 10.0)
        while not client.wait_for_service(timeout_sec=0.1):
            if time.monotonic() >= end:
                raise RuntimeError('Service unavailable: ' + client.srv_name)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(
            node, future, timeout_sec=max(0.0, end - time.monotonic()))
        if not future.done() or future.result() is None:
            raise RuntimeError('Service timed out: ' + client.srv_name)
        return future.result()

    def states(end=None):
        response = call(listing, ListHardwareComponents.Request(), end)
        return {component.name: component.state.id for component in response.component}

    def transition(name, target, end=None):
        request = SetHardwareComponentState.Request()
        request.name = name
        request.target_state.id = target
        response = call(setting, request, end)
        if not response.ok or response.state.id != target:
            raise RuntimeError(
                f'{name}: requested state {target}, got {response.state.id}, ok={response.ok}')
        node.get_logger().info(f'{name}: confirmed lifecycle state {target}')

    result = 1
    try:
        initial = states(deadline)
        missing = set(args.components) - set(initial)
        if missing:
            raise RuntimeError('Missing hardware components: ' + ', '.join(sorted(missing)))
        if args.active_only:
            if any(initial[name] != State.PRIMARY_STATE_INACTIVE for name in args.components):
                raise RuntimeError(
                    'Expected configured inactive hardware for --active-only; refusing to adopt another state')
            if args.guard_coordinator:
                readiness = node.create_client(Trigger, args.guard_coordinator)
                while True:
                    response = call(readiness, Trigger.Request(), deadline)
                    if response.success:
                        break
                    if response.message.startswith('FAILED:'):
                        raise RuntimeError('Torque guard startup rejected: ' + response.message)
                    if time.monotonic() >= deadline:
                        raise RuntimeError('Torque guard startup readiness timed out: ' + response.message)
                    rclpy.spin_once(node, timeout_sec=0.05)
                node.get_logger().info('Torque guard coordinator heartbeat readiness confirmed')
            node.get_logger().info('All hardware preflights passed; starting activation')
            for name in args.components:
                transition(name, State.PRIMARY_STATE_ACTIVE)
        else:
            if any(initial[name] != State.PRIMARY_STATE_UNCONFIGURED for name in args.components):
                raise RuntimeError(
                    'Expected newly launched unconfigured hardware; refusing to adopt an existing stack')
            for name in args.components:
                transition(name, State.PRIMARY_STATE_INACTIVE)
            node.get_logger().info('All hardware configured inactive; controller loading may proceed')
            if args.inactive_only:
                actual = states()
                if any(actual.get(name) != State.PRIMARY_STATE_INACTIVE for name in args.components):
                    raise RuntimeError('Hardware preflight verification failed')
                result = 0
                return result
            for name in args.components:
                transition(name, State.PRIMARY_STATE_ACTIVE)
        actual = states()
        if any(actual.get(name) != State.PRIMARY_STATE_ACTIVE for name in args.components):
            raise RuntimeError('Hardware activation verification failed')
        node.get_logger().info('All hardware active; controller spawning may proceed')
        result = 0
    except KeyboardInterrupt:
        node.get_logger().info('Hardware startup interrupted by launch shutdown')
        result = 130
    except Exception as error:
        node.get_logger().error('Hardware startup failed: ' + str(error))
        # Rollback requires a responsive manager. Never equate a crashed
        # process or a lifecycle transition with confirmed physical disable.
        try:
            end = time.monotonic() + 8.0
            actual = states(end)
            for name in reversed(args.components):
                if actual.get(name) == State.PRIMARY_STATE_ACTIVE:
                    transition(name, State.PRIMARY_STATE_INACTIVE, end)
            actual = states(end)
            if any(actual.get(name) == State.PRIMARY_STATE_ACTIVE for name in args.components):
                raise RuntimeError('Hardware remains lifecycle-active')
            node.get_logger().info('Rollback: requested hardware is not lifecycle-active')
        except Exception as rollback_error:
            node.get_logger().error('Rollback could not be confirmed: ' + str(rollback_error))
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return result


if __name__ == '__main__':
    sys.exit(main())
