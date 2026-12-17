#!/usr/bin/env python3
"""Reuse or start the managed course and check actual feedback, not just node names."""
import argparse
import json
from time import monotonic

import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Imu, JointState, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger


SENSORS = (
    ('/course/hardware/odom', Odometry),
    ('/imu/data', Imu),
    ('/scan', LaserScan),
    ('/camera_debug/rgb/compressed', CompressedImage),
    ('/course/hardware/depth/compressedDepth', CompressedImage),
    ('/camera_debug/gimbal_joint_states', JointState),
    ('/px100/arm_controller/controller_state', JointTrajectoryControllerState),
)
SESSION = '/traffic/test/session'
MISSION = '/mission/state'


class Check:
    def __init__(self, node):
        self.node = node
        self.latest = {}
        self.data = {}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic in (SESSION, MISSION):
            node.create_subscription(String, topic, lambda msg, key=topic: self.status(key, msg), latched)

    def status(self, topic, msg):
        self.data[topic] = json.loads(msg.data)

    def wait(self, predicate, seconds):
        end = monotonic() + seconds
        while not predicate() and monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.15)
        return bool(predicate())

    def session(self):
        return self.data.get(SESSION, {})

    def ensure_idle(self, require_mission=False):
        self.wait(lambda: MISSION in self.data, 5)
        if require_mission and self.data.get(MISSION, {}).get('active') is not False:
            raise RuntimeError('未确认现有任务空闲，保留当前课程。')
        if self.data.get(MISSION, {}).get('active'):
            raise RuntimeError('课程已有任务在运行，请先在 RViz 取消。')

    def sensors(self):
        def frame(topic, msg):
            if hasattr(msg, 'data') and not msg.data:
                return
            self.latest[topic] = monotonic()

        for topic, kind in SENSORS:
            self.node.create_subscription(kind, topic, lambda msg, key=topic: frame(key, msg),
                                          qos_profile_sensor_data)

        def missing():
            return [topic for topic, _ in SENSORS if monotonic() - self.latest.get(topic, -1e10) > 5.]

        if not self.wait(lambda: not missing(), 22):
            raise RuntimeError('未收到实时数据 ' + ', '.join(missing()))
        print('里程计、IMU、雷达、RGB-D、云台和 JTC 均收到反馈。', flush=True)

    def check_course(self):
        # Only systemd on the robot may create the real manager.
        reset = self.node.create_client(Trigger, '/traffic/test/reset')
        self.wait(lambda: SESSION in self.data, 8)
        previous = self.session()
        if previous.get('phase') == 'error':
            self.ensure_idle()
            if not self.wait(reset.service_is_ready, 5):
                raise RuntimeError('课程复位服务未响应')
            future = reset.call_async(Trigger.Request())
            if not self.wait(future.done, 8):
                raise RuntimeError('课程复位无回复，未重复发复位请求')
            if not future.result().success:
                raise RuntimeError(future.result().message)

        def outcome():
            status = self.session()
            if previous.get('phase') == 'error' and status.get('generation') == previous['generation']:
                return False
            return status.get('phase') in ('ready', 'error')

        self.wait(outcome, 110)
        status = self.session()
        if not outcome() or status.get('phase') != 'ready':
            raise RuntimeError(f"课程未就绪（{status.get('phase', '未发现')}）"
                               f"{status.get('error', '')}\n日志 {status.get('log_path') or 'journalctl --user -u tony-course-compute'}")
        if not self.wait(lambda: self.data.get(MISSION, {}).get('ready') is True and
                         self.data[MISSION].get('active') is False, 10):
            raise RuntimeError('课程管理器已就绪，但任务节点没有报告待命')
        # The filter belongs to the managed course, so check it after launch.
        def filtered_scan(msg):
            if msg.ranges:
                self.latest['/scan_nav2'] = monotonic()

        self.node.create_subscription(LaserScan, '/scan_nav2', filtered_scan, qos_profile_sensor_data)
        if not self.wait(lambda: '/scan_nav2' in self.latest, 5):
            raise RuntimeError('未收到 /scan_nav2，请检查 course_scan_filter 和 laser_filters 依赖')
        print('AMCL、Nav2 激光和课程已就绪。请在 RViz 手动开始，脚本未发送运动目标。')


def main():
    parser = argparse.ArgumentParser()
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--preflight', action='store_true')
    group.add_argument('--require-idle', action='store_true')
    group.add_argument('--sensors', action='store_true')
    group.add_argument('--unowned', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('real_course_startup_check')
    try:
        check = Check(node)
        if args.sensors:
            check.sensors()
        elif args.unowned:
            if check.wait(lambda: SESSION in check.data or MISSION in check.data, 4):
                raise RuntimeError('域 129 已有课程，未启动重复控制器。')
        elif args.preflight or args.require_idle:
            check.ensure_idle(args.require_idle)
        else:
            check.check_course()
    except RuntimeError as error:
        parser.exit(1, f'{error}\n')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
