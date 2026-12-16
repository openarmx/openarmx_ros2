#!/usr/bin/env python3
"""Non-RT gripper bridge:
- Topic backend (recommended Plan B default):
    * High-frequency teleop (VR / KER / sliders) publishes directly to the lightweight
      ForwardCommandController topic (<side>_gripper_controller/commands) with ZERO hop.
    * This node relays legacy 8-dim & alias gripper topics into that Topic controller,
      AND hosts an external GripperCommand ActionServer (<side>_gripper_controller/gripper_cmd)
      that bridges MoveIt / teach / panel Action goals into the same Topic controller
      without putting any Action Server overhead inside ros2_control_node.
- Action backend (explicit legacy gripper_control:=action):
    * Relays Topic / legacy 8-dim inputs to the native GripperActionController.
"""
from functools import partial
import math
import signal
import threading
import time

import rclpy
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class Relay(Node):
    def __init__(self):
        super().__init__('legacy_gripper_relay')
        self.mode = self.declare_parameter('backend', 'topic').value
        self.timeout = self.declare_parameter('command_timeout_s', 0.1).value
        self.min_interval = self.declare_parameter('action_min_interval_s', 0.04).value
        self.deadband = self.declare_parameter('action_deadband_m', 0.0005).value
        self.cancel_timeout = self.declare_parameter('cancel_timeout_s', 0.25).value
        self.pending_timeout = self.declare_parameter('pending_timeout_s', 1.0).value
        self.action_server_enable = bool(self.declare_parameter('action_server_enable', True).value)
        self.goal_tolerance = float(self.declare_parameter('goal_tolerance', 0.001).value)
        self.stall_velocity_threshold = float(self.declare_parameter('stall_velocity_threshold', 0.0001).value)
        self.stall_timeout = float(self.declare_parameter('stall_timeout', 1.0).value)
        self.action_max_duration = float(self.declare_parameter('action_max_duration_s', 5.0).value)
        selection = self.declare_parameter('arm_selection', 'both').value
        target_suffix = self.declare_parameter('target_topic_suffix', 'gripper_controller').value
        if selection not in ('both', 'left', 'right'):
            raise ValueError('arm_selection must be both/left/right')
        if self.mode not in ('topic', 'action') or not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('backend must be topic/action, command_timeout_s positive finite')
        if target_suffix not in ('gripper_controller', 'gripper_forward_position_controller'):
            raise ValueError('target_topic_suffix must be gripper_controller or gripper_forward_position_controller')

        self.cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self.targets = {}
        self.pending = {}
        self.pending_since = {}
        self.handles = {}
        self.last = {}
        self.last_send_time = {}
        self.cancelling = {}
        self.cancelling_since = {}
        self.subs = []
        self.pubs = {}
        self.action_clients = {}
        self.action_servers = {}
        self.active_action_id = {}
        self.running_actions = set()
        self.active_action_counter = 0
        self.telemetry = {}
        self.rejected = {}
        self.received = {}
        self.diagnostics = {}

        # Latest measured gripper joint states (used by Plan B Action -> Topic bridge)
        self.joint_pos = {}
        self.joint_vel = {}
        self.joint_stamp = {}

        sides = ('left', 'right') if selection == 'both' else (selection,)
        if self.mode == 'topic' and self.action_server_enable:
            self.create_subscription(
                JointState, 'joint_states', self._on_joint_states, 20, callback_group=self.cb_group
            )

        for side in sides:
            self.rejected[side] = 0
            self.diagnostics[side] = self.create_publisher(
                Float64MultiArray, f'{side}_gripper_controller/legacy_relay_state', 1
            )
            self.telemetry[side] = self.create_publisher(
                Float64MultiArray, f'{side}_gripper_controller/command_target', 1
            )
            if self.mode == 'topic':
                self.pubs[side] = self.create_publisher(
                    Float64MultiArray, f'{side}_{target_suffix}/commands', 1
                )
                sub_topics = [f'{side}_forward_position_controller/legacy_gripper_command'] + [
                    f'{side}_{sfx}/commands'
                    for sfx in ('gripper_controller', 'gripper_forward_position_controller')
                    if sfx != target_suffix
                ]
                if self.action_server_enable:
                    self.action_servers[side] = ActionServer(
                        self,
                        GripperCommand,
                        f'{side}_gripper_controller/gripper_cmd',
                        execute_callback=partial(self._execute_gripper_action, side),
                        goal_callback=partial(self._goal_callback, side),
                        cancel_callback=self._cancel_callback,
                        callback_group=self.cb_group,
                    )
            else:
                self.action_clients[side] = ActionClient(
                    self, GripperCommand, f'{side}_gripper_controller/gripper_cmd'
                )
                sub_topics = [
                    f'{side}_forward_position_controller/legacy_gripper_command',
                    f'{side}_gripper_forward_position_controller/commands',
                    f'{side}_gripper_controller/commands',
                ]
            for topic in sub_topics:
                self.subs.append(
                    self.create_subscription(
                        Float64MultiArray, topic, partial(self.receive, side), 1, callback_group=self.cb_group
                    )
                )
        self.timer = self.create_timer(0.01, self.tick, callback_group=self.cb_group)

    # ------------------------------------------------------------------
    # Plan B: Lightweight external GripperCommand Action -> Topic bridge
    # ------------------------------------------------------------------
    def _on_joint_states(self, msg: JointState):
        now = time.monotonic()
        with self._lock:
            has_vel = len(msg.velocity) == len(msg.name)
            for idx, name in enumerate(msg.name):
                if 'finger_joint1' in name:
                    self.joint_pos[name] = float(msg.position[idx])
                    self.joint_vel[name] = float(msg.velocity[idx]) if has_vel else 0.0
                    self.joint_stamp[name] = now

    def _goal_callback(self, side: str, goal_request: GripperCommand.Goal) -> GoalResponse:
        pos = float(goal_request.command.position)
        if not math.isfinite(pos):
            self.rejected[side] += 1
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _execute_gripper_action(self, side: str, goal_handle):
        raw_target = float(goal_handle.request.command.position)
        target = max(0.0, min(0.044, raw_target))
        joint_name = f'openarmx_{side}_finger_joint1'

        with self._lock:
            self.active_action_counter += 1
            my_id = self.active_action_counter
            self.active_action_id[side] = my_id
            self.running_actions.add(side)

        try:
            return self._run_gripper_action(side, goal_handle, target, joint_name, my_id)
        finally:
            with self._lock:
                if self.active_action_id.get(side) == my_id:
                    self.running_actions.discard(side)

    def _run_gripper_action(self, side: str, goal_handle, target: float, joint_name: str, my_id: int):

        # Publish target immediately to the lightweight ForwardCommandController
        cmd_msg = Float64MultiArray()
        cmd_msg.data = [target]
        self.pubs[side].publish(cmd_msg)
        telem = Float64MultiArray()
        telem.data = [target]
        self.telemetry[side].publish(telem)

        start_t = time.monotonic()
        stall_since = None
        last_pub = start_t
        last_fb = start_t
        prev_pos = None

        while rclpy.ok():
            now = time.monotonic()
            with self._lock:
                preempted = self.active_action_id.get(side) != my_id
                measured = self.joint_pos.get(joint_name, None)
                vel = self.joint_vel.get(joint_name, 0.0)

            if preempted:
                result = GripperCommand.Result()
                result.position = float(measured) if measured is not None else target
                result.effort = 0.0
                result.stalled = False
                result.reached_goal = False
                goal_handle.abort()
                return result

            if goal_handle.is_cancel_requested:
                # Hold current measured position on cancel
                if measured is not None:
                    hold = Float64MultiArray()
                    hold.data = [float(measured)]
                    self.pubs[side].publish(hold)
                result = GripperCommand.Result()
                result.position = float(measured) if measured is not None else target
                result.effort = 0.0
                result.stalled = False
                result.reached_goal = False
                goal_handle.canceled()
                return result

            # Refresh target at 50 Hz while action is active
            if now - last_pub >= 0.02:
                self.pubs[side].publish(cmd_msg)
                last_pub = now

            if measured is not None:
                if abs(measured - target) <= self.goal_tolerance:
                    result = GripperCommand.Result()
                    result.position = float(measured)
                    result.effort = 0.0
                    result.stalled = False
                    result.reached_goal = True
                    goal_handle.succeed()
                    return result

                # Detect stall (e.g. object grasped & AdaptiveGrasp locked)
                moved = (prev_pos is None) or (abs(measured - prev_pos) > 0.0002)
                if not moved and abs(vel) <= max(self.stall_velocity_threshold, 1e-4):
                    if stall_since is None:
                        stall_since = now
                    elif now - stall_since >= self.stall_timeout:
                        result = GripperCommand.Result()
                        result.position = float(measured)
                        result.effort = 0.0
                        result.stalled = True
                        result.reached_goal = False
                        goal_handle.succeed()
                        return result
                else:
                    stall_since = None
                    prev_pos = measured

                if now - last_fb >= 0.05:
                    fb = GripperCommand.Feedback()
                    fb.position = float(measured)
                    fb.effort = 0.0
                    fb.stalled = False
                    fb.reached_goal = False
                    goal_handle.publish_feedback(fb)
                    last_fb = now

            if now - start_t >= self.action_max_duration:
                result = GripperCommand.Result()
                result.position = float(measured) if measured is not None else target
                result.effort = 0.0
                result.stalled = measured is not None
                result.reached_goal = False
                goal_handle.succeed()
                return result

            time.sleep(0.02)

        result = GripperCommand.Result()
        result.position = target
        result.reached_goal = False
        goal_handle.abort()
        return result

    # ------------------------------------------------------------------
    # Topic & legacy 8-dim relay
    # ------------------------------------------------------------------
    def _clear_action_state(self, side, clear_last=True):
        self.pending[side] = False
        getattr(self, 'pending_since', {}).pop(side, None)
        self.handles.pop(side, None)
        self.cancelling.pop(side, None)
        getattr(self, 'cancelling_since', {}).pop(side, None)
        if clear_last:
            self.last.pop(side, None)

    def _start_cancel(self, side, handle, now):
        self.pending[side] = True
        self.pending_since[side] = now
        self.cancelling[side] = handle
        self.cancelling_since[side] = now
        handle.cancel_goal_async().add_done_callback(
            lambda f, s=side, h=handle: self.cancelled(s, f, h)
        )

    def receive(self, side, msg):
        if len(msg.data) not in (1, 3) or not all(math.isfinite(x) for x in msg.data) or not 0 <= msg.data[0] <= 0.044:
            self.rejected[side] += 1
            return
        now = time.monotonic()
        if len(msg.data) == 3:
            if msg.data[2] <= 0 or not 0 <= now - msg.data[1] <= min(self.timeout, msg.data[2]):
                self.rejected[side] += 1
                return
            arrival = msg.data[1]
            validity = min(self.timeout, msg.data[2])
        else:
            arrival = now
            validity = self.timeout
        previous = self.targets.get(side)
        if previous is None or now - previous[1] > previous[2]:
            self.last.pop(side, None)
        self.targets[side] = (float(msg.data[0]), arrival, validity)
        self.received[side] = arrival
        telemetry = Float64MultiArray()
        telemetry.data = [float(msg.data[0])]
        self.telemetry[side].publish(telemetry)
        # If an external action goal was running when a legacy/alias topic arrived, yield it cleanly
        if self.mode == 'topic':
            with self._lock:
                if side in self.active_action_id:
                    self.active_action_counter += 1
                    self.active_action_id[side] = self.active_action_counter

    def tick(self):
        now = time.monotonic()
        for side in self.diagnostics:
            with self._lock:
                has_active = (side in self.handles) or (side in self.running_actions)
            msg = Float64MultiArray()
            msg.data = [
                1.0,
                now - self.received[side] if side in self.received else -1.0,
                float(self.rejected[side]),
                float(has_active),
            ]
            self.diagnostics[side].publish(msg)
            if self.mode == 'action':
                if self.pending.get(side) and now - self.pending_since.get(side, now) > self.pending_timeout:
                    self.get_logger().warn(f'Gripper action RPC timed out on {side}; resetting relay state')
                    self._clear_action_state(side)
                if side in self.cancelling and now - self.cancelling_since.get(side, now) > self.cancel_timeout:
                    self.get_logger().warn(f'Gripper cancel timed out on {side}; clearing stale handle')
                    self._clear_action_state(side)

        for side, (target, stamp, validity) in list(self.targets.items()):
            if now - stamp > validity:
                self.targets.pop(side, None)
                old = self.handles.get(side)
                if self.mode == 'action' and old is not None and not self.pending.get(side) and self.cancelling.get(side) is not old:
                    self._start_cancel(side, old, now)
                continue
            if self.mode == 'topic':
                msg = Float64MultiArray()
                msg.data = [target]
                self.pubs[side].publish(msg)
                continue
            if self.pending.get(side):
                continue
            old = self.handles.get(side)
            if old is not None and self.cancelling.get(side) is old:
                continue
            last_target = self.last.get(side, -1.0)
            at_endpoint = target <= 1e-4 or target >= 0.0399
            eps = 1e-5 if (old is None or at_endpoint) else self.deadband
            if abs(target - last_target) <= eps:
                continue
            if old is not None and now - self.last_send_time.get(side, -1e9) < self.min_interval:
                continue
            if not self.action_clients[side].server_is_ready():
                continue
            goal = GripperCommand.Goal()
            goal.command.position = target
            goal.command.max_effort = 0.0
            self.pending[side] = True
            self.pending_since[side] = now
            self.last[side] = target
            self.last_send_time[side] = now
            self.action_clients[side].send_goal_async(goal).add_done_callback(
                lambda f, s=side: self.accepted(s, f)
            )

    def accepted(self, side, future):
        self.pending[side] = False
        self.pending_since.pop(side, None)
        try:
            handle = future.result()
            if not handle.accepted:
                self.last.pop(side, None)
                return
            self.handles[side] = handle
            self.cancelling.pop(side, None)
            self.cancelling_since.pop(side, None)
            handle.get_result_async().add_done_callback(lambda f, s=side, h=handle: self.completed(s, h, f))
            now = time.monotonic()
            target = self.targets.get(side)
            if target is None or now - target[1] > target[2]:
                self._start_cancel(side, handle, now)
        except Exception as e:
            self.last.pop(side, None)
            self.get_logger().error(str(e))

    def cancelled(self, side, future, handle=None):
        self.pending[side] = False
        self.pending_since.pop(side, None)
        try:
            res = future.result()
            goals_canceling = getattr(res, 'goals_canceling', None)
            if res is None or (goals_canceling is not None and len(goals_canceling) == 0):
                if handle is None or self.handles.get(side) is handle or self.cancelling.get(side) is handle:
                    self._clear_action_state(side)
        except Exception as e:
            self.get_logger().error(str(e))
            if handle is None or self.handles.get(side) is handle or self.cancelling.get(side) is handle:
                self._clear_action_state(side)

    def completed(self, side, handle, future):
        is_current = self.handles.get(side) is handle
        if is_current:
            self.handles.pop(side, None)
        if self.cancelling.get(side) is handle:
            self.cancelling.pop(side, None)
            self.cancelling_since.pop(side, None)
        try:
            result = future.result()
            if is_current and result.status != 4:
                self.last.pop(side, None)
        except Exception as e:
            if is_current:
                self.last.pop(side, None)
            self.get_logger().error(str(e))


def main():
    rclpy.init()
    node = Relay()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
