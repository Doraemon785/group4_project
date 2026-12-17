#!/usr/bin/env python3
"""Forward each sparse MoveIt trajectory to JTC as one timed action."""
import copy
from collections import deque
import json
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.task import Future
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String


def sparse_goal(request):
    goal = copy.deepcopy(request)
    points = goal.trajectory.points
    selected = list(points[::3])
    if points and (len(points) - 1) % 3:
        selected.append(points[-1])
    goal.trajectory.points = selected
    return goal


class EndpointCheck:
    """Verify the final pose using only SDK measurements taken after JTC success."""

    # Endpoint accuracy is independent of startup checks and the hold watchdog.
    HOLD = math.radians(1.)
    SPAN = .003
    WINDOW = .5
    TIMEOUT = 8.

    def __init__(self, goal, start_ns):
        self.names = goal.trajectory.joint_names
        self.target = goal.trajectory.points[-1].positions
        if (not self.names or len(self.names) != len(self.target)
                or not all(math.isfinite(v) for v in self.target)):
            raise ValueError('Invalid trajectory endpoint')
        limits = {t.name: t.position for t in goal.goal_tolerance if t.position > 0}
        self.limits = [min(self.HOLD, limits.get(j, self.HOLD)) for j in self.names]
        self.last_stamp = start_ns
        self.last_received = None
        self.samples = deque()
        self.detail = 'no fresh SDK feedback'
        self.max_span = None

    def observe(self, msg, now_ns, received):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if stamp <= self.last_stamp or not 0 <= now_ns - stamp < 500_000_000:
            return
        self.max_span = None
        q = dict(zip(msg.name, msg.position))
        if (len(q) != len(msg.name) or len(msg.name) != len(msg.position)
                or not all(math.isfinite(q.get(j, math.nan)) for j in self.names)):
            self.samples.clear()
            self.detail = 'invalid SDK joint data'
            return
        if (stamp - self.last_stamp >= 500_000_000 or
                self.samples and received - self.samples[-1][0] >= self.WINDOW):
            self.samples.clear()
        self.last_stamp = stamp
        self.last_received = received
        actual = tuple(q[j] for j in self.names)
        errors = [abs(a - b) for a, b in zip(actual, self.target, strict=True)]
        self.detail = ' '.join(f'{j}={math.degrees(e):.3f}°' for j, e in zip(self.names, errors))
        # Subtraction at a nonzero joint angle can round the boundary up slightly.
        if any(e > limit + 1e-12 for e, limit in zip(errors, self.limits)):
            self.samples.clear()
            return
        self.samples.append((received, stamp, actual))
        # Keep the shortest window covering at least 0.5 s on both clocks.
        while len(self.samples) > 4 and self.covered(self.samples[1]):
            self.samples.popleft()

    def covered(self, first):
        end = self.samples[-1]
        return end[0] - first[0] >= self.WINDOW and end[1] - first[1] >= self.WINDOW * 1e9

    def settled(self, now):
        if (len(self.samples) < 4 or now - self.samples[-1][0] >= self.WINDOW
                or not self.covered(self.samples[0])):
            return False
        self.max_span = max(max(axis) - min(axis) for axis in zip(*(s[2] for s in self.samples)))
        return self.max_span < self.SPAN


class SparseTrajectoryAdapter(Node):
    def __init__(self):
        super().__init__('arm_sparse_jtc')
        self.declare_parameter('forward', True)
        self.require_feedback = self.declare_parameter('require_feedback', False).value
        self.hardware_ready = not self.require_feedback
        group = ReentrantCallbackGroup()
        self.jtc = ActionClient(self, FollowJointTrajectory,
                                '/px100/arm_controller/follow_joint_trajectory',
                                callback_group=group)
        self.children = {}
        self.interrupted = set()
        self.checks = {}
        self.rise_endpoint = None
        if self.require_feedback:
            self.create_subscription(String, '/course/arm_state', self.on_arm_state, 1,
                                     callback_group=group)
            self.get_logger().info(
                f'SDK endpoint check enabled: limit={math.degrees(EndpointCheck.HOLD):g} deg, '
                f'window={EndpointCheck.WINDOW:g}s, timeout={EndpointCheck.TIMEOUT:g}s')
            self.create_subscription(JointState, '/px100/joint_states', self.on_joints,
                                     qos_profile_sensor_data, callback_group=group)
            self.create_subscription(Bool, '/arm_real/hardware_ready', self.on_hardware,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL), callback_group=group)
        self.busy_pub = self.create_publisher(
            Bool, '/arm_sparse_jtc/active',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.busy_pub.publish(Bool(data=False))
        self.server = ActionServer(
            self, FollowJointTrajectory, '/arm_sparse_jtc/follow_joint_trajectory',
            execute_callback=self.execute, cancel_callback=self.cancel, callback_group=group)

    def on_arm_state(self, msg):
        self.rise_endpoint = None
        state = json.loads(msg.data)
        if state.get('busy') and state.get('phase') in ('grasp_rise', 'grasp_wrist') and state.get('rise_endpoint'):
            self.rise_endpoint = state['rise_endpoint']
            self.rise_received = time.monotonic()

    def matches_pickup_rise(self, goal):
        # A concurrent RViz goal must still get the normal endpoint check.
        if not self.rise_endpoint or time.monotonic() - self.rise_received > .5:
            return False
        path = goal.trajectory
        return (len(path.joint_names) == 4 and bool(path.points)
                and self.rise_endpoint == dict(zip(path.joint_names, path.points[-1].positions)))

    def on_joints(self, msg):
        for check in self.checks.values():
            check.observe(msg, self.get_clock().now().nanoseconds, time.monotonic())

    async def wait_for_endpoint(self, key, handle, goal):
        check = EndpointCheck(goal, self.get_clock().now().nanoseconds)
        self.checks[key] = check
        done = Future()
        deadline = time.monotonic() + check.TIMEOUT

        def poll():
            if done.done():
                return
            now = time.monotonic()
            if handle.is_cancel_requested or key in self.interrupted or now >= deadline:
                done.set_result(False)
            elif check.settled(now):
                done.set_result(True)

        timer = self.create_timer(.02, poll)
        try:
            accepted = await done
            if check.last_received is None or time.monotonic() - check.last_received >= check.WINDOW:
                return False, 'no fresh SDK feedback'
            detail = check.detail
            if check.max_span is not None:
                detail += f'; max range={check.max_span:.5f} rad'
            return accepted, detail
        finally:
            self.destroy_timer(timer)
            del self.checks[key]

    def on_hardware(self, message):
        self.hardware_ready = message.data
        if not message.data:
            self.interrupted.update(self.children)
            for child in tuple(self.children.values()):
                if child is not None:
                    child.cancel_goal_async()

    def cancel(self, handle):
        child = self.children.get(bytes(handle.goal_id.uuid))
        if child is not None:
            child.cancel_goal_async()
        return CancelResponse.ACCEPT

    async def execute(self, handle):
        key = bytes(handle.goal_id.uuid)
        self.children[key] = None
        self.busy_pub.publish(Bool(data=True))
        try:
            if handle.is_cancel_requested:
                handle.canceled()
                return FollowJointTrajectory.Result()
            if not self.get_parameter('forward').value:
                raise RuntimeError('该真机调试会话仅观察和规划')
            if not self.hardware_ready:
                raise RuntimeError('ARM_FEEDBACK_INTERRUPTED: arm position interface unavailable')
            if not self.jtc.server_is_ready():
                raise RuntimeError('JTC action server unavailable')
            goal = sparse_goal(handle.request)
            self.get_logger().info(f'Forwarding one timed JTC goal with {len(goal.trajectory.points)} '
                                   f'of {len(handle.request.trajectory.points)} waypoints')
            child = await self.jtc.send_goal_async(
                goal, feedback_callback=lambda msg: handle.publish_feedback(msg.feedback))
            if not child.accepted:
                raise RuntimeError('JTC rejected the trajectory')
            self.children[key] = child
            if handle.is_cancel_requested or key in self.interrupted:
                child.cancel_goal_async()
            reply = await child.get_result_async()
            self.children[key] = None
            success = (reply.status == GoalStatus.STATUS_SUCCEEDED
                       and reply.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL)
            check_endpoint = self.require_feedback and not self.matches_pickup_rise(goal)
            if success and check_endpoint:
                settled, detail = await self.wait_for_endpoint(key, handle, goal)
            if handle.is_cancel_requested:
                handle.canceled()
                return reply.result
            if key in self.interrupted or not self.hardware_ready:
                raise RuntimeError('ARM_FEEDBACK_INTERRUPTED: arm position interface stopped during trajectory')
            if not success:
                handle.abort()
                return reply.result
            if check_endpoint:
                if not settled:
                    error = f'Arm endpoint not confirmed within {EndpointCheck.TIMEOUT:g}s: {detail}'
                    self.get_logger().error(error)
                    handle.abort()
                    return FollowJointTrajectory.Result(
                        error_code=FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED,
                        error_string=error)
                self.get_logger().info(f'Arm endpoint settled, absolute joint errors: {detail}')
            elif self.require_feedback:
                self.get_logger().info('Pickup rise: JTC succeeded, leaving TCP height verification to the course')
            handle.succeed()
            return reply.result
        except Exception as exc:
            self.get_logger().error(str(exc))
            if handle.is_cancel_requested:
                handle.canceled()
            elif handle.is_active:
                handle.abort()
            return FollowJointTrajectory.Result(error_code=FollowJointTrajectory.Result.INVALID_GOAL,
                                                error_string=str(exc))
        finally:
            self.children.pop(key, None)
            self.interrupted.discard(key)
            self.busy_pub.publish(Bool(data=bool(self.children)))


def main():
    rclpy.init()
    node = SparseTrajectoryAdapter()
    # Single-threaded callbacks interleave at await points, including cancellation.
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
