#!/usr/bin/env python3
"""Create 3 native domain. One writer owns normal drive and measured turns."""
import json
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String

from measure_base_turn import measure_turn


class NativeDrive(Node):
    def __init__(self):
        super().__init__('course_native_drive')
        self.velocity = self.create_publisher(Twist, '/cmd_vel', 1)
        self.results = self.create_publisher(String, '/course/native_turn_result', 1)
        self.create_subscription(Twist, '/course/native_drive_cmd', self.drive, 1)
        self.create_subscription(String, '/course/native_turn_request', self.request, 1)
        self.worker = None
        self.token = None
        self.result = None
        self.last_request = 0.
        self.cancel = threading.Event()

    def drive(self, command):
        if self.worker is None and self.token is None:
            self.velocity.publish(command)

    def request(self, msg):
        req = json.loads(msg.data)
        if self.worker and not self.worker.is_alive():
            self.worker.join()
            self.worker = None
        if req is None:
            self.cancel.set()
            if self.worker is None:
                self.token = None
            return
        if req['token'] == self.token or (self.result and req['token'] == self.result['token']):
            self.last_request = time.monotonic()
            if self.result and self.result['token'] == req['token']:
                self.results.publish(String(data=json.dumps(self.result)))
            return
        if self.worker is not None:
            self.cancel.set()
            return
        self.token = req['token']
        self.last_request = time.monotonic()
        self.cancel.clear()
        self.velocity.publish(Twist())
        self.worker = threading.Thread(target=self.turn, args=(req,))
        self.worker.start()

    def turn(self, req):
        try:
            zero, final, path = measure_turn(
                req['turn_deg'], canceled=lambda: self.cancel.is_set() or time.monotonic() - self.last_request > .6,
                report=self.get_logger().info, publisher=self.velocity)
            result = dict(target_deg=req['turn_deg'], zero_deg=zero, final_deg=final, csv=path)
        except Exception as exc:
            result = dict(error=str(exc))
        self.result = dict(token=req['token'], **result)
        self.get_logger().info(json.dumps(self.result, ensure_ascii=False))

    def close(self):
        self.cancel.set()
        if self.worker:
            self.worker.join()
        if rclpy.ok():
            self.velocity.publish(Twist())


def main():
    rclpy.init()
    node = NativeDrive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
