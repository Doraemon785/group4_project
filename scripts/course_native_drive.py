#!/usr/bin/env python3
"""One writer owns normal drive and measured turns in the base's ROS domain."""
import json
from statistics import median
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from measure_base_turn import (HANDOFF_TURN_PID, HANDOFF_TURN_SETTLE_SECONDS, HANDOFF_TURN_TIMEOUT_SECONDS,
                               HANDOFF_TURN_TOLERANCE_RAD, TurnTimeout, gyro_sample, measure_turn)


class NativeDrive(Node):
    def __init__(self):
        super().__init__('course_native_drive')
        self.simulated = self.get_parameter('use_sim_time').value
        self.velocity = self.create_publisher(Twist, '/cmd_vel', 1)
        self.results = self.create_publisher(String, '/course/native_turn_result', 1)
        self.create_subscription(Twist, '/course/native_drive_cmd', self.drive, 1)
        self.create_subscription(String, '/course/native_turn_request', self.request, 1)
        self.create_subscription(String, '/course/gyro_calibration_query', self.query_calibration, 1)
        self.worker = None
        self.token = None
        self.result = None
        self.last_request = 0.
        self.cancel = threading.Event()
        self.calibration = None
        self.gyro_bias = None
        self.stationary = False
        self.odom_received = 0.
        self.hazard_sample = None
        if not self.simulated:
            from irobot_create_msgs.msg import HazardDetectionVector
            self.create_subscription(HazardDetectionVector, '/hazard_detection', self.observe_hazard, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/odom', self.observe_odom, qos_profile_sensor_data)
            self.create_subscription(Imu, '/imu', self.observe_imu, qos_profile_sensor_data)

    def observe_hazard(self, msg):
        self.hazard_sample = (self.now_seconds(), msg)

    def observe_odom(self, msg):
        twist = msg.twist.twist
        self.stationary = abs(twist.angular.z) + abs(twist.linear.x) <= .01
        self.odom_received = self.now_seconds()
        if self.calibration is not None and not self.stationary:
            self.calibration[1].clear()

    def observe_imu(self, msg):
        if self.calibration is None or not self.stationary or self.now_seconds() - self.odom_received > .3:
            return
        token, samples = self.calibration
        try:
            stamp, rate = gyro_sample(msg)
        except RuntimeError:
            samples.clear()
            return
        if samples and not (0 < stamp - samples[-1][0] <= 300_000_000):
            samples.clear()
        samples.append((stamp, rate))
        if len(samples) >= 30 and stamp - samples[0][0] >= 2_000_000_000:
            self.gyro_bias = median(rate for _, rate in samples)
            self.calibration = None
            self.last_calibration = token
            self.publish_calibration(token)

    last_calibration = None

    def publish_calibration(self, token):
        self.results.publish(String(data=json.dumps(dict(
            token=token, gyro_bias=self.gyro_bias, kind='calibration'))))

    def query_calibration(self, _):
        # Read-only replay, never start collecting or interrupt a turn.
        if self.calibration is None and self.last_calibration is not None and self.gyro_bias is not None:
            self.publish_calibration(self.last_calibration)


    def now_seconds(self):
        return self.get_clock().now().nanoseconds / 1e9 if self.simulated else time.monotonic()

    def drive(self, command):
        if self.worker is None and self.token is None and self.calibration is None:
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
        if req.get('kind') == 'calibration':
            if self.simulated or self.worker is not None:
                return
            if req['token'] == self.last_calibration:
                self.publish_calibration(req['token'])
            elif self.calibration is None or self.calibration[0] != req['token']:
                self.gyro_bias = None
                self.token = None
                self.calibration = (req['token'], [])
                self.velocity.publish(Twist())
            return
        if not self.simulated and self.gyro_bias is None:
            self.results.publish(String(data=json.dumps(dict(
                token=req['token'], error='陀螺仪零偏尚未校准'))))
            return
        if req['token'] == self.token or (self.result and req['token'] == self.result['token']):
            self.last_request = self.now_seconds()
            if self.result and self.result['token'] == req['token']:
                self.results.publish(String(data=json.dumps(self.result)))
            return
        if self.worker is not None:
            self.cancel.set()
            return
        self.token = req['token']
        self.last_request = self.now_seconds()
        self.cancel.clear()
        self.velocity.publish(Twist())
        self.worker = threading.Thread(target=self.turn, args=(req,))
        self.worker.start()

    def turn(self, req):
        handoff = req.get('kind') == 'handoff_align' and not self.simulated
        gains = HANDOFF_TURN_PID if handoff else ((.8, .3, .1) if self.simulated else (8., 1., .5))
        options = dict(gyro_pid_hold=True, gyro_settle_seconds=HANDOFF_TURN_SETTLE_SECONDS,
                       timeout_seconds=HANDOFF_TURN_TIMEOUT_SECONDS,
                       angle_tolerance_rad=HANDOFF_TURN_TOLERANCE_RAD) if handoff else {}
        try:
            zero, final, path = measure_turn(
                req['turn_deg'], *gains,
                use_gyro=not self.simulated, gyro_bias=self.gyro_bias, canceled=lambda: self.cancel.is_set() or self.now_seconds() - self.last_request > .6,
                report=self.get_logger().info, publisher=self.velocity,
                native_hazard=None if self.simulated else lambda: self.hazard_sample,
                simulation_clock=self.now_seconds if self.simulated else None, **options)
            result = dict(target_deg=req['turn_deg'], zero_deg=zero, final_deg=final, csv=path)
            if handoff:
                result.update(entry_deg=result.pop('zero_deg'), pid=gains, settle_seconds=HANDOFF_TURN_SETTLE_SECONDS)
        except TurnTimeout as exc:
            result = (dict(timed_out=True, target_deg=req['turn_deg'], final_deg=exc.final_deg,
                           csv=exc.path, timeout_seconds=HANDOFF_TURN_TIMEOUT_SECONDS)
                      if handoff else dict(error=str(exc)))
        except Exception as exc:
            result = dict(error=str(exc))
            if str(exc) in ('No fresh hazard', 'No fresh imu', 'No fresh odom'):
                result['retryable_feedback'] = True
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
