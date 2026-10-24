#!/usr/bin/env python3
"""Send RViz single-click map points to Nav2's NavigateToPose action."""
import math

import rclpy
from geometry_msgs.msg import PointStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


class ClickToNavGoal(Node):
    def __init__(self):
        super().__init__('click_to_nav_goal')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_subscription(PointStamped, '/clicked_point', self.on_click, 10)

    def on_click(self, point):
        if point.header.frame_id != 'map':
            self.get_logger().warn('Set the RViz fixed frame to map before clicking a goal')
            return
        if not all(math.isfinite(v) for v in (point.point.x, point.point.y)):
            self.get_logger().warn('Ignoring a non-finite clicked point')
            return
        if not self.client.server_is_ready():
            self.get_logger().warn('NavigateToPose is not ready yet')
            return
        try:
            robot = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except Exception as exc:
            self.get_logger().warn(f'Robot pose unavailable: {exc}')
            return
        dx = point.point.x - robot.transform.translation.x
        dy = point.point.y - robot.transform.translation.y
        yaw = math.atan2(dy, dx)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = point.point.x
        goal.pose.pose.position.y = point.point.y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.get_logger().info(f'Clicked Nav2 goal: ({point.point.x:.2f}, {point.point.y:.2f})')
        self.client.send_goal_async(goal).add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                self.get_logger().warn('Nav2 rejected the clicked goal')
                return
            handle.get_result_async().add_done_callback(self.on_result)
        except Exception as exc:
            self.get_logger().error(f'Goal request failed: {exc}')

    def on_result(self, future):
        try:
            self.get_logger().info(f'Nav2 goal finished with action status {future.result().status}')
        except Exception as exc:
            self.get_logger().error(f'Goal result failed: {exc}')


def main():
    rclpy.init()
    node = ClickToNavGoal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
