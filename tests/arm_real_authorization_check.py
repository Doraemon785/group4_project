#!/usr/bin/env python3
"""Authorization/cancel races against a delayed action server, no hardware.

Run in localhost ROS domain 207. Fake controller never sends motor commands.
"""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import SetBool
import yaml

ROOT = Path(__file__).resolve().parents[1]
NAMES = ['waist', 'shoulder', 'elbow', 'wrist_angle']


class DelayedController(Node):
    def __init__(self):
        super().__init__('delayed_controller_test_double')
        self.group = ReentrantCallbackGroup()
        self.requests = self.cancels = 0
        self.delay = .35
        self.cancel_delay = 0.
        self.list_delay = 0.
        self.moving = False
        self.state = {}
        self.js = self.create_publisher(JointState, '/px100/joint_states', 1)
        self.commands = self.create_publisher(JointState, '/arm_real/commanded_joint_states',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.hb = self.create_publisher(Empty, '/arm_real/heartbeat', 1)
        self.cs = self.create_publisher(JointTrajectoryControllerState,
            '/px100/arm_controller/controller_state', 1)
        self.hw = self.create_publisher(Bool, '/arm_real/hardware_ready',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/arm_real/status', self.status, 10,
                                 callback_group=self.group)
        self.create_timer(.03, self.tick, callback_group=self.group)
        self.create_service(ListControllers, '/px100/controller_manager/list_controllers',
                            self.list_controllers, callback_group=self.group)
        self.server = ActionServer(self, FollowJointTrajectory,
            '/px100/arm_controller/follow_joint_trajectory', self.execute,
            goal_callback=self.accept, cancel_callback=self.cancel,
            callback_group=self.group)
        self.client = ActionClient(self, FollowJointTrajectory, '/arm_real/follow_joint_trajectory',
                                   callback_group=self.group)
        self.enable = self.create_client(SetBool, '/arm_real/set_enabled', callback_group=self.group)

    def tick(self):
        q = [0., -.3, .2, .1]
        state = JointState(name=NAMES, position=[
            .02*math.sin(time.monotonic()*30) if self.moving else 0., -.3, .2, .1])
        state.header.stamp = self.get_clock().now().to_msg()
        self.js.publish(state)
        self.commands.publish(JointState(name=NAMES, position=q))
        self.hb.publish(Empty())
        self.hw.publish(Bool(data=True))
        msg = JointTrajectoryControllerState(joint_names=NAMES)
        msg.reference.positions = q
        msg.output.positions = q
        self.cs.publish(msg)

    def status(self, msg):
        self.state = json.loads(msg.data)

    def list_controllers(self, _, reply):
        time.sleep(self.list_delay)
        reply.controller = [ControllerState(name='arm_controller', state='active')]
        return reply

    def accept(self, _):
        self.requests += 1
        time.sleep(self.delay)
        return GoalResponse.ACCEPT

    def cancel(self, _):
        self.cancels += 1
        return CancelResponse.ACCEPT

    def execute(self, handle):
        end = time.monotonic() + 4
        while not handle.is_cancel_requested and time.monotonic() < end:
            time.sleep(.01)
        result = FollowJointTrajectory.Result()
        if handle.is_cancel_requested:
            time.sleep(self.cancel_delay)
            handle.canceled()
        else:
            handle.succeed()
        return result


def test_goal():
    g = FollowJointTrajectory.Goal()
    g.trajectory.joint_names = NAMES
    p = JointTrajectoryPoint(positions=[0., -.3, .2, .1])
    p.time_from_start.sec = 4
    g.trajectory.points = [p]
    return g


def wait(condition, timeout=6):
    end = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < end, 'condition timeout'
        time.sleep(.01)


def result(future, timeout=6):
    wait(future.done, timeout)
    return future.result()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    assert os.environ.get('ROS_DOMAIN_ID') == '207'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    args.output.mkdir(parents=True, exist_ok=True)
    params = args.output/'supervisor.yaml'
    params.write_text(yaml.safe_dump({'/**': {'ros__parameters': {
        'require_register_feedback': False, 'robot_description': (ROOT/'urdf/robot.urdf').read_text(), 'stop_timeout': 1.2}}}))
    rclpy.init()
    node = DelayedController()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    log = (args.output/'supervisor.log').open('w')
    process = subprocess.Popen([sys.executable,
        str(ROOT/'hardware/tony_arm_control/scripts/arm_execution_supervisor.py'),
        '--ros-args', '--params-file', str(params)], stdout=log, stderr=subprocess.STDOUT)
    checks = []
    try:
        wait(lambda: node.enable.service_is_ready() and node.client.server_is_ready())
        time.sleep(.8)
        def enable(value):
            return result(node.enable.call_async(SetBool.Request(data=value)))
        assert enable(True).success
        upstream = result(node.client.send_goal_async(test_goal()))
        assert upstream.accepted
        wait(lambda: node.requests == 1)
        assert enable(False).success
        assert result(upstream.get_result_async()).status != GoalStatus.STATUS_SUCCEEDED
        wait(lambda: node.state.get('state') == 'DISABLED')
        assert node.cancels == 1
        for _ in range(3):
            assert enable(False).success
        time.sleep(.15)
        assert node.cancels == 1
        checks.append('stop before downstream acceptance cancels late goal exactly once')
        assert enable(True).success
        first = result(node.client.send_goal_async(test_goal()))
        second = result(node.client.send_goal_async(test_goal()))
        assert first.accepted and not second.accepted
        assert result(first.cancel_goal_async()).goals_canceling
        assert result(first.get_result_async()).status == GoalStatus.STATUS_CANCELED
        wait(lambda: node.state.get('state') == 'DISABLED')
        checks.append('single owner rejects concurrent goal; upstream cancel reaches JTC')
        node.list_delay = .3
        enabling = node.enable.call_async(SetBool.Request(data=True))
        time.sleep(.08)
        assert enable(False).success
        assert not result(enabling).success
        checks.append('stop wins against an in-flight authorization check')
        node.list_delay = 0.
        node.delay = 0.
        assert enable(True).success
        moving_goal = result(node.client.send_goal_async(test_goal()))
        wait(lambda: node.requests == 3)
        node.moving = True
        time.sleep(.15)
        assert enable(False).success
        assert result(moving_goal.get_result_async()).status != GoalStatus.STATUS_SUCCEEDED
        wait(lambda: node.state.get('state') == 'STOPPING')
        assert not enable(True).success
        node.moving = False
        wait(lambda: node.state.get('state') == 'DISABLED')
        checks.append('cancel acknowledgment alone cannot re-arm while measured joints still move')
        node.cancel_delay = 1.6
        assert enable(True).success
        goal = result(node.client.send_goal_async(test_goal()))
        wait(lambda: node.requests == 4)
        assert enable(False).success
        wait(lambda: node.state.get('state') == 'FAULT')
        assert not enable(True).success
        assert result(goal.get_result_async()).status != GoalStatus.STATUS_SUCCEEDED
        assert not enable(True).success
        checks.append('missing timely stop confirmation latches fault, including after late result')
        report = dict(passed=True, checks=checks, requests=node.requests, cancels=node.cancels)
        (args.output/'report.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2))
    finally:
        process.terminate()
        try:
            process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            process.kill(); process.wait()
        log.close()
        executor.shutdown()
        thread.join()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
