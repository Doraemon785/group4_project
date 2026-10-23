#!/usr/bin/env python3
"""Publish a neutral joint state for static RViz model comparison."""
import sys
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class NeutralJointStatePublisher(Node):
    def __init__(self, urdf_path):
        super().__init__('neutral_joint_state_publisher')
        root = ET.parse(urdf_path).getroot()
        self.names = []
        self.positions = []
        for joint in root.findall('joint'):
            if joint.get('type') == 'fixed':
                continue
            name = joint.get('name')
            self.names.append(name)
            if joint.get('type') == 'prismatic':
                limit = joint.find('limit')
                lo, hi = float(limit.get('lower', '0')), float(limit.get('upper', '0'))
                self.positions.append((lo + hi) / 2.0)
            else:
                self.positions.append(0.0)
        self.publisher = self.create_publisher(JointState, '/joint_states', 10)
        self.timer = self.create_timer(0.1, self.publish)
        self.get_logger().info(
            f'Publishing neutral joint states on /joint_states for {len(self.names)} joints')

    def publish(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.names
        msg.position = self.positions
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = NeutralJointStatePublisher(sys.argv[1])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
