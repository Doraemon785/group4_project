#!/usr/bin/env python3
"""Measure a signed base turn (left positive) using measured odometry."""
import csv
from datetime import datetime
import math
from statistics import median
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data

DEFAULT_GYRO_SETTLE_SECONDS = .4
DEFAULT_TURN_TOLERANCE_RAD = .00192688435
HANDOFF_TURN_PID = (1., .03, .051)
HANDOFF_TURN_SETTLE_SECONDS = 3.
HANDOFF_TURN_TIMEOUT_SECONDS = 8.
HANDOFF_TURN_TOLERANCE_RAD = math.radians(.2)


class TurnTimeout(RuntimeError):
    def __init__(self, final_deg, path):
        super().__init__('转向或停稳测量超时')
        self.final_deg = final_deg
        self.path = path


class GyroAngle:
    """Bias-corrected trapezoidal integration in IMU header time."""

    def __init__(self, bias):
        self.bias = bias
        self.previous = None
        self.angle = 0.

    def update(self, stamp, raw_rate):
        rate = raw_rate - self.bias
        dt = 0.
        if self.previous is not None:
            previous_stamp, previous_rate = self.previous
            dt = (stamp - previous_stamp) * 1e-9
            if not 0. < dt <= .4:
                raise RuntimeError('IMU 时间戳倒退或采样断档')
            self.angle += .5 * (rate + previous_rate) * dt
        self.previous = stamp, rate
        return self.angle, rate, dt


def gyro_sample(msg):
    rate = msg.angular_velocity.z
    if not math.isfinite(rate) or msg.angular_velocity_covariance[0] == -1:
        raise RuntimeError('IMU 未提供有效角速度')
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec, rate


def measure_turn(target_deg=7.2, kp=.8, ki=.3, kd=.1, canceled=lambda: False, report=print,
                 *, publisher=None, simulation_clock=None, use_gyro=False, angle_report=None, odom_rate_control=False, gyro_bias=None,
                 native_hazard=None, gyro_settle_seconds=DEFAULT_GYRO_SETTLE_SECONDS,
                 gyro_pid_hold=False, timeout_seconds=None, angle_tolerance_rad=DEFAULT_TURN_TOLERANCE_RAD):
    """Return the angle on first entering tolerance, the settled angle, and the CSV path."""
    if (not all(math.isfinite(v) for v in (target_deg, kp, ki, kd))
            or (target_deg == 0 and not gyro_pid_hold)):
        raise ValueError('请输入有效的角度和 PID')
    if min(kp, ki, kd) < 0:
        raise ValueError('PID 增益必须大于等于零')
    if odom_rate_control and not use_gyro:
        raise ValueError('里程计积分对照模式需要陀螺仪读回')
    if gyro_pid_hold and (not use_gyro or odom_rate_control):
        raise ValueError('持续 PID 停稳仅适用于陀螺仪闭环')
    if not math.isfinite(gyro_settle_seconds) or gyro_settle_seconds <= 0:
        raise ValueError('停稳持续时间必须为正数')
    if timeout_seconds is not None and (not math.isfinite(timeout_seconds) or timeout_seconds <= 0):
        raise ValueError('转向总时限必须为正数')
    if not math.isfinite(angle_tolerance_rad) or angle_tolerance_rad <= 0:
        raise ValueError('转向角度容限必须为正数')
    simulated = simulation_clock is not None
    now_seconds = simulation_clock if simulated else time.monotonic
    if not simulated:
        from irobot_create_msgs.msg import HazardDetection, HazardDetectionVector
    standalone = publisher is None
    if standalone:
        rclpy.init()
    node = rclpy.create_node('measure_base_turn')
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    latest = {}
    def update(key, message):
        latest[key] = (now_seconds(), message)

    node.create_subscription(Odometry, '/odometry/filtered' if simulated else '/odom',
                             lambda msg: update('odom', msg),
                             qos_profile_sensor_data)
    if use_gyro:
        node.create_subscription(Imu, '/imu/data' if simulated else '/imu',
                                 lambda msg: update('imu', msg), qos_profile_sensor_data)
    if not simulated and native_hazard is None:
        node.create_subscription(HazardDetectionVector, '/hazard_detection',
                                 lambda msg: update('hazard', msg), qos_profile_sensor_data)
    if standalone:
        publisher = node.create_publisher(Twist, '/cmd_vel', 1)
    path = datetime.now().strftime('/tmp/base_turn_' + ('odom_gyro_' if odom_rate_control else 'gyro_' if use_gyro else '') + '%Y%m%d_%H%M%S_%f.csv')
    started = False
    try:
        end = now_seconds() + (0.4 if gyro_bias is not None else 6)
        bias_samples = {}
        if use_gyro and gyro_bias is None:
            report('请保持底盘静止，正在采集陀螺仪零偏…')
        while now_seconds() < end:
            if canceled():
                raise RuntimeError('测试已取消')
            executor.spin_once(timeout_sec=.05)
            if use_gyro and gyro_bias is None and 'imu' in latest and 'odom' in latest:
                twist = latest['odom'][1].twist.twist
                if abs(twist.angular.z) + abs(twist.linear.x) > .01:
                    raise RuntimeError('零偏校准期间底盘移动，未发送转向')
                stamp, rate = gyro_sample(latest['imu'][1])
                bias_samples[stamp] = rate
        if use_gyro and gyro_bias is None:
            if len(bias_samples) < 10 or max(bias_samples) - min(bias_samples) < 1e9:
                raise RuntimeError('没有足够的静止 IMU 样本')
            gyro_bias = median(bias_samples.values())
        if use_gyro:
            gyro = GyroAngle(gyro_bias)
        odom_integrator = GyroAngle(0.) if odom_rate_control else None
        gyro_angle = 0.
        start = now_seconds()
        previous_yaw = None
        angle = 0.0
        first_in_range = None
        integral = 0.0
        last_sample = None
        settled_since = None
        turn_timeout = max(12., 10. + 2 * math.radians(abs(target_deg)) / .2)
        extra_settle = (gyro_settle_seconds if gyro_pid_hold else
                        max(0., gyro_settle_seconds - DEFAULT_GYRO_SETTLE_SECONDS))
        with open(path, 'x') as output:
            writer = csv.writer(output)
            writer.writerow(['elapsed_s', 'imu_stamp_ns' if use_gyro and not odom_rate_control else 'odom_stamp_ns',
                             'turn_deg', 'measured_rad_s', 'cmd_rad_s'] +
                            (['gyro_turn_deg'] if odom_rate_control else []) +
                            ['odom_angular_rad_s', 'angle_in_range', 'settled_for_s'])
            while True:
                executor.spin_once(timeout_sec=.04)
                if canceled():
                    raise RuntimeError('测试已取消')
                now = now_seconds()
                if native_hazard is not None:
                    hazard = native_hazard()
                    if hazard is not None:
                        latest['hazard'] = hazard
                required = ('odom',) if simulated else ('odom', 'hazard')
                keys = (*required, 'imu') if use_gyro else required
                missing = next((key for key in keys if key not in latest or now-latest[key][0] > .4), None)
                if missing:
                    if native_hazard is not None and not started:
                        start = now
                        continue  # cold DDS discovery: hold zero until fresh input
                    raise RuntimeError(f'No fresh {missing}')
                # BACKUP_LIMIT restricts reverse translation. This test only requests yaw.
                if not simulated and any(item.type != HazardDetection.BACKUP_LIMIT
                       for item in latest['hazard'][1].detections):
                    raise RuntimeError(f"Active hazard: {latest['hazard'][1].detections}")
                if node.count_publishers('/cmd_vel') != 1 or not publisher.get_subscription_count():
                    raise RuntimeError('Base command channel unavailable or shared')
                odom = latest['odom'][1]
                if timeout_seconds is not None:
                    expired = now - start >= timeout_seconds
                else:
                    expired = now - start > turn_timeout + (
                        extra_settle if use_gyro and first_in_range is not None else 0.)
                if expired:
                    raise TurnTimeout(math.degrees(gyro_angle if odom_rate_control else angle), path)
                if use_gyro and not started and abs(odom.twist.twist.linear.x) + abs(odom.twist.twist.angular.z) > .01:
                    raise RuntimeError('转向前底盘未停稳')
                if odom_rate_control:
                    imu_stamp, raw = gyro_sample(latest['imu'][1])
                    if gyro.previous is None or imu_stamp != gyro.previous[0]:
                        gyro_angle, _, _ = gyro.update(imu_stamp, raw)
                        if angle_report is not None:
                            angle_report(math.degrees(gyro_angle))
                    stamp = odom.header.stamp.sec * 10**9 + odom.header.stamp.nanosec
                    if stamp == last_sample:
                        continue
                    last_sample = stamp
                    angle, rate, dt = odom_integrator.update(stamp, odom.twist.twist.angular.z)
                elif use_gyro:
                    stamp, raw = gyro_sample(latest['imu'][1])
                    if stamp == last_sample:
                        continue
                    last_sample = stamp
                    angle, rate, dt = gyro.update(stamp, raw)
                    if angle_report is not None:
                        angle_report(math.degrees(angle))
                else:
                    stamp = odom.header.stamp.sec * 10**9 + odom.header.stamp.nanosec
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
                    rate = odom.twist.twist.angular.z
                error = math.radians(target_deg) - angle
                in_range = abs(error) <= angle_tolerance_rad
                if first_in_range is None and in_range:
                    first_in_range = now
                    entry_deg = math.degrees(angle)
                    if gyro_pid_hold:
                        report(f'首次进入目标范围 {entry_deg:+.3f}°，PID 保持闭环，等待连续停稳 {gyro_settle_seconds:g} 秒')
                    elif use_gyro:
                        report(f'首次发零速 {entry_deg:+.3f}°，等待连续停稳 {gyro_settle_seconds:g} 秒')
                    else:
                        report(f'首次发零速 {entry_deg:+.3f}°，正在测量停稳角度')
                done = False
                if first_in_range is not None:
                    if use_gyro:
                        still = abs(odom.twist.twist.angular.z) <= .01
                        if not still or (gyro_pid_hold and not in_range):
                            settled_since = None
                        elif settled_since is None:
                            settled_since = now
                        else:
                            done = now - settled_since >= gyro_settle_seconds
                    else:
                        done = now-first_in_range >= 2 and abs(rate) < .002
                cmd = Twist()
                if not done and (first_in_range is None or gyro_pid_hold):
                    proposed_integral = integral + error * dt
                    requested = kp * error + ki * proposed_integral - kd * rate
                    if abs(requested) <= .2 or requested * error < 0:
                        integral = proposed_integral
                    cmd.angular.z = max(-.2, min(.2, kp * error + ki * integral - kd * rate))
                publisher.publish(cmd)
                started = True
                dwell = now - settled_since if settled_since is not None else 0.
                writer.writerow([now-start, stamp, math.degrees(angle), rate, cmd.angular.z] +
                                ([math.degrees(gyro_angle)] if odom_rate_control else []) +
                                [odom.twist.twist.angular.z, in_range, dwell])
                if done:
                    if gyro_pid_hold:
                        report(f'连续停稳 {dwell:.3f} 秒，闭环完成，总耗时 {now-start:.3f} 秒')
                    return entry_deg, math.degrees(gyro_angle if odom_rate_control else angle), path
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
