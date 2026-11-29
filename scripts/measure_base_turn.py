#!/usr/bin/env python3
"""Measure a signed base turn (left positive) using native Create 3 odometry."""
import csv
from datetime import datetime
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from irobot_create_msgs.msg import HazardDetection, HazardDetectionVector
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data


def measure_turn(target_deg=7.2, kp=.8, ki=.3, kd=.1, canceled=lambda: False, report=print,
                 *, publisher=None):
    if not all(math.isfinite(v) for v in (target_deg, kp, ki, kd)) or target_deg == 0:
        raise ValueError('请输入有效的角度和 PID')
    if min(kp, ki, kd) < 0:
        raise ValueError('PID 增益必须大于等于零')
    standalone = publisher is None
    if standalone:
        rclpy.init()
    node = rclpy.create_node('measure_base_turn')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    latest = {}
    def update(key, message):
        latest[key] = (time.monotonic(), message)

    node.create_subscription(Odometry, '/odom', lambda msg: update('odom', msg),
                             qos_profile_sensor_data)
    node.create_subscription(HazardDetectionVector, '/hazard_detection',
                             lambda msg: update('hazard', msg), qos_profile_sensor_data)
    if standalone:
        publisher = node.create_publisher(Twist, '/cmd_vel', 1)
    path = datetime.now().strftime('/tmp/base_turn_%Y%m%d_%H%M%S_%f.csv')
    started = False
    try:
        end = time.monotonic() + 6
        while time.monotonic() < end:
            if canceled():
                raise RuntimeError('测试已取消')
            executor.spin_once(timeout_sec=.05)
        start = time.monotonic()
        previous_yaw = None
        angle = 0.0
        stop = None
        integral = 0.0
        last_sample = None
        with open(path, 'x') as output:
            writer = csv.writer(output)
            writer.writerow(['elapsed_s', 'odom_stamp_ns', 'turn_deg', 'measured_rad_s', 'cmd_rad_s'])
            while True:
                executor.spin_once(timeout_sec=.04)
                if canceled():
                    raise RuntimeError('测试已取消')
                now = time.monotonic()
                for key in ('odom', 'hazard'):
                    if key not in latest or now - latest[key][0] > .4:
                        raise RuntimeError(f'No fresh {key}')
                # BACKUP_LIMIT restricts reverse translation. This test only requests yaw.
                if any(item.type != HazardDetection.BACKUP_LIMIT
                       for item in latest['hazard'][1].detections):
                    raise RuntimeError(f"Active hazard: {latest['hazard'][1].detections}")
                if node.count_publishers('/cmd_vel') != 1 or not publisher.get_subscription_count():
                    raise RuntimeError('Base command channel unavailable or shared')
                odom = latest['odom'][1]
                stamp = odom.header.stamp.sec * 10**9 + odom.header.stamp.nanosec
                if now-start > max(12., 10. + 2 * math.radians(abs(target_deg)) / .2):
                    raise RuntimeError('Measurement timed out')
                if stamp == last_sample:
                    continue
                dt = 0.0 if last_sample is None else (stamp - last_sample) * 1e-9
                if dt < 0:
                    raise RuntimeError("Odometry timestamp moved backwards")
                last_sample = stamp
                q = odom.pose.pose.orientation
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                if previous_yaw is None:
                    if abs(odom.twist.twist.angular.z) + abs(odom.twist.twist.linear.x) > .002:
                        raise RuntimeError('Base already moving')
                else:
                    angle += math.remainder(yaw - previous_yaw, 2*math.pi)
                previous_yaw = yaw
                error = math.radians(target_deg) - angle
                if stop is None and abs(error) <= .00192688435:
                    stop = now
                    zero_deg = math.degrees(angle)
                    report(f'首次发零速 {zero_deg:+.3f}°，正在测量停稳角度')
                cmd = Twist()
                if stop is None:
                    proposed_integral = integral + error * dt
                    rate = odom.twist.twist.angular.z
                    requested = kp * error + ki * proposed_integral - kd * rate
                    if abs(requested) <= .2 or requested * error < 0:
                        integral = proposed_integral
                    cmd.angular.z = max(-.2, min(.2, kp * error + ki * integral - kd * rate))
                publisher.publish(cmd)
                started = True
                writer.writerow([now-start, stamp, math.degrees(angle), odom.twist.twist.angular.z, cmd.angular.z])
                if stop is not None and now-stop >= 2 and abs(odom.twist.twist.angular.z) < .002:
                    return zero_deg, math.degrees(angle), path
    finally:
        if started:
            for _ in range(6):
                publisher.publish(Twist())
                time.sleep(.04)
        print(path, flush=True)
        executor.shutdown()
        node.destroy_node()
        if standalone:
            rclpy.shutdown()


if __name__ == '__main__':
    print(measure_turn())
