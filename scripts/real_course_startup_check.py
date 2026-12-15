#!/usr/bin/env python3
"""Reuse or start the managed course and check actual feedback, not just node names."""
import argparse
import json
import subprocess
from pathlib import Path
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

    def ensure_idle(self):
        self.wait(lambda: MISSION in self.data, 3)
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

    def start_or_recover(self):
        reset = self.node.create_client(Trigger, '/traffic/test/reset')
        self.wait(lambda: SESSION in self.data, 3)
        previous = self.session()
        proc = None
        manager_log = None
        if not previous:
            if reset.service_is_ready():
                raise RuntimeError('发现课程复位服务，但收不到状态，未创建第二个实例。')
            logs = Path.home()/'.local/state/tony_slam'
            logs.mkdir(parents=True, exist_ok=True)
            manager_log = logs/'real_course_startup.log'
            command = ['ros2', 'run', 'tony_slam', 'traffic_session_manager.py', '--ros-args']
            for parameter in ('topology:=true', 'full_course:=true', 'real:=true',
                              'gui:=false', 'rviz:=true', 'map_view:=true',
                              'use_surveyed_field:=true', 'enable_motion:=true',
                              'arm_execution:=sparse_jtc', 'autostart_mission:=false'):
                command.extend(('-p', parameter))
            with manager_log.open('a') as log:
                proc = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log,
                                        stderr=subprocess.STDOUT, start_new_session=True)
        elif previous.get('phase') == 'error':
            self.ensure_idle()
            if not self.wait(reset.service_is_ready, 5):
                raise RuntimeError('课程复位服务未响应')
            future = reset.call_async(Trigger.Request())
            if not self.wait(future.done, 8):
                raise RuntimeError('课程复位无回复，未重复发复位请求')
            if not future.result().success:
                raise RuntimeError(future.result().message)

        def outcome():
            if proc and proc.poll() is not None:
                raise RuntimeError(f'课程管理器退出，请查看 {manager_log}')
            status = self.session()
            if previous.get('phase') == 'error' and status.get('generation') == previous['generation']:
                return False
            return status.get('phase') in ('ready', 'error')

        self.wait(outcome, 110)
        status = self.session()
        if not outcome() or status.get('phase') != 'ready':
            raise RuntimeError(f"课程未就绪（{status.get('phase', '未发现')}）"
                               f"{status.get('error', '')}\n日志 {status.get('log_path') or manager_log}")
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
    parser.add_argument('--preflight', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('real_course_startup_check')
    try:
        check = Check(node)
        check.ensure_idle()
        if not args.preflight:
            check.sensors()
            check.start_or_recover()
    except RuntimeError as error:
        parser.exit(1, f'{error}\n')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
