"""Small ROS adapters shared by traffic nodes; no simulator truth inputs."""
import json
import numpy as np
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from rclpy.qos import QoSProfile, DurabilityPolicy


def latched():
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def ros_seconds(node):
    return node.get_clock().now().nanoseconds * 1e-9


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def matrix(transform):
    value = transform.transform if hasattr(transform, 'transform') else transform
    t, q = value.translation, value.rotation
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    result[:3, 3] = [t.x, t.y, t.z]
    return result


def publish_json(publisher, value):
    publisher.publish(String(data=json.dumps(value, allow_nan=False)))


def spin(node_class):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    rclpy.init()
    node = node_class()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
