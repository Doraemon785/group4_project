#!/usr/bin/env python3
"""Forward each sparse MoveIt trajectory to JTC as one timed action."""
import copy

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool


def sparse_goal(request):
    goal = copy.deepcopy(request)
    points = goal.trajectory.points
    selected = list(points[::3])
    if points and (len(points) - 1) % 3:
        selected.append(points[-1])
    goal.trajectory.points = selected
    return goal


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
        if self.require_feedback:
            self.create_subscription(Bool, '/arm_real/hardware_ready', self.on_hardware,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL), callback_group=group)
        self.busy_pub = self.create_publisher(
            Bool, '/arm_sparse_jtc/active',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.busy_pub.publish(Bool(data=False))
        self.server = ActionServer(
            self, FollowJointTrajectory, '/arm_sparse_jtc/follow_joint_trajectory',
            execute_callback=self.execute, cancel_callback=self.cancel, callback_group=group)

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
            if key in self.interrupted or not self.hardware_ready:
                raise RuntimeError('ARM_FEEDBACK_INTERRUPTED: arm position interface stopped during trajectory')
            if reply.status == GoalStatus.STATUS_SUCCEEDED:
                handle.succeed()
            elif reply.status == GoalStatus.STATUS_CANCELED and handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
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
