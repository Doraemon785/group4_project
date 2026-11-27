#!/usr/bin/env python3
"""Bring up ros2_control in a paused Gazebo Classic world before starting the course."""
import argparse
import math
import subprocess
from time import monotonic

import rclpy
from control_msgs.msg import JointTrajectoryControllerState
from controller_manager.controller_manager_services import (
    configure_controller, list_controllers, load_controller)
from controller_manager_msgs.srv import SwitchController
from moveit_msgs.srv import GetStateValidity
from sensor_msgs.msg import JointState
from rclpy.qos import qos_profile_sensor_data

from tony_slam_arm.description import ARM_JOINTS


MANAGER = '/px100/controller_manager'


def world(*arguments):
    subprocess.run(['gz', 'world', *arguments], check=True, timeout=10)


def start(node, controllers, expected, tolerances):
    def states():
        return {c.name: c.state for c in list_controllers(node, MANAGER, 60.).controller}

    arm_samples = []
    joint_samples = []
    node.create_subscription(JointState, '/px100/joint_states',
                             joint_samples.append, qos_profile_sensor_data)
    node.create_subscription(JointTrajectoryControllerState, '/px100/arm_controller/controller_state',
                             arm_samples.append, qos_profile_sensor_data)
    initial = states()
    for name in controllers:
        state = initial.get(name)
        if state is None:
            if not load_controller(node, MANAGER, name, 10.).ok:
                raise RuntimeError(f'could not load {name}')
            state = 'unconfigured'
        if state == 'unconfigured' and not configure_controller(node, MANAGER, name, 10.).ok:
            raise RuntimeError(f'could not configure {name}')

    configured = states()
    pending = [name for name in controllers if configured.get(name) != 'active']
    if pending:
        if any(configured.get(name) != 'inactive' for name in pending):
            raise RuntimeError(f'unexpected controller states: {configured}')
        client = node.create_client(SwitchController, MANAGER + '/switch_controller')
        if not client.wait_for_service(timeout_sec=10.):
            raise RuntimeError('switch_controller unavailable')
        request = SwitchController.Request()
        request.activate_controllers = pending
        request.strictness = SwitchController.Request.STRICT
        future = client.call_async(request)
        # The manager applies a switch in its physics update callback. Leave the
        # world paused and advance single ticks so a stalled RPC cannot drop the arm.
        for _ in range(12):
            world('-s')
            rclpy.spin_until_future_complete(node, future, timeout_sec=.25)
            if future.done():
                break
        if not future.done() or not future.result().ok:
            raise RuntimeError('group activation failed in paused startup')

    active = states()
    if any(active.get(name) != 'active' for name in controllers):
        raise RuntimeError(f'controllers not ready: {active}')
    # Paused simulation publishes only on requested ticks. Allow both DDS
    # readers to match before issuing those ticks, then dispatch both callbacks.
    discovery_deadline = monotonic() + 10.
    topics = ('/px100/joint_states', '/px100/arm_controller/controller_state')
    while not all(node.count_publishers(topic) for topic in topics):
        if monotonic() >= discovery_deadline:
            raise RuntimeError('controller feedback publishers not discovered')
        rclpy.spin_once(node, timeout_sec=.1)
    for _ in range(5):
        # The JTC state publisher runs at 50 Hz in simulation time.
        world('-m', '25')
        deadline = monotonic() + 1.
        while not (arm_samples and joint_samples) and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=max(0., deadline - monotonic()))
        if arm_samples and joint_samples:
            break
    if not arm_samples or not joint_samples:
        raise RuntimeError(f'missing startup feedback: JTC samples={len(arm_samples)}, joints={len(joint_samples)}')
    sample = arm_samples[-1]
    for label, positions in [('target', sample.reference.positions),
                             ('measured', sample.feedback.positions)]:
        measured = dict(zip(sample.joint_names, positions))
        if any(name not in measured or not math.isclose(measured[name], angle, abs_tol=tol)
               for name, angle, tol in zip(ARM_JOINTS, expected, tolerances)):
            raise RuntimeError(f'wrong initial arm {label}: {measured}; expected {expected}')
    validity = node.create_client(GetStateValidity, '/check_state_validity')
    if not validity.wait_for_service(timeout_sec=30.):
        raise RuntimeError('MoveIt state validity service unavailable')
    request = GetStateValidity.Request()
    request.group_name = 'arm'
    request.robot_state.is_diff = True
    request.robot_state.joint_state = joint_samples[-1]
    result = validity.call_async(request)
    rclpy.spin_until_future_complete(node, result, timeout_sec=10.)
    if not result.done():
        raise RuntimeError('MoveIt did not confirm initial arm state')
    if not result.result().valid:
        pairs = [(p.contact_body_1, p.contact_body_2) for p in result.result().contacts]
        raise RuntimeError(f'invalid initial arm state; contacts: {pairs}')
    node.get_logger().info(f'Controllers active: {controllers}; initial arm reference '
                           f'{list(sample.reference.positions)}, feedback {list(sample.feedback.positions)}')
    world('-p', '0')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--arm', type=float, nargs=4, required=True)
    parser.add_argument('--tolerances', type=float, nargs=4, required=True)
    parser.add_argument('--gimbal', action='store_true')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    rclpy.init()
    node = rclpy.create_node('course_controller_startup')
    names = ['joint_state_broadcaster', 'arm_controller', 'left_gripper', 'right_gripper']
    if args.gimbal:
        names.append('gimbal_controller')
    try:
        start(node, names, args.arm, args.tolerances)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
