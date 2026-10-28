#!/usr/bin/env python3
"""Exercise real MoveIt planning/execution against verified Mock hardware only.

Launch arm_moveit_demo.launch.py rviz:=false domain_id:=202 first. This fixture
refuses the robot domain and verifies the backend before sending any trajectory.
"""
import argparse
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import time

assert os.environ.get('ROS_DOMAIN_ID') == '202', 'Use isolated Mock test domain202'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1', 'Fixture is local-only'

import rclpy
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, RobotState
from moveit_msgs.srv import (ApplyPlanningScene, GetMotionPlan, GetPositionFK,
                             GetPositionIK, GetStateValidity)
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String


class Audit:
    def __init__(self):
        self.node = rclpy.create_node('arm_mock_integration_check')
        self.latest = None
        self.samples = []
        self.node.create_subscription(JointState, '/px100/joint_states', self.on_state, 100)
        self.executor = ActionClient(self.node, ExecuteTrajectory, '/execute_trajectory')
        self.stop_pub = self.node.create_publisher(String, '/trajectory_execution_event', 10)
        self.checks = []

    def on_state(self, m):
        self.latest = m
        self.samples.append(dict(zip(m.name, m.position)))

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.02)

    def wait(self, future, timeout=15):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        assert future.done(), 'ROS operation timed out'
        return future.result()

    def call(self, kind, topic, request):
        client = self.node.create_client(kind, topic)
        try:
            assert client.wait_for_service(timeout_sec=15), topic
            return self.wait(client.call_async(request))
        finally:
            self.node.destroy_client(client)

    def state(self, changes=None):
        assert self.latest
        state = RobotState()
        state.joint_state = deepcopy(self.latest)
        state.joint_state.header.stamp = self.node.get_clock().now().to_msg()
        values = dict(zip(state.joint_state.name, state.joint_state.position))
        values.update(changes or {})
        if 'left_finger' in values:
            values['right_finger'] = -values['left_finger']
        state.joint_state.name = list(values)
        state.joint_state.position = list(values.values())
        state.joint_state.velocity = []
        state.joint_state.effort = []
        return state

    def validity(self, state):
        return self.call(GetStateValidity, '/check_state_validity',
                         GetStateValidity.Request(robot_state=state))

    def plan(self, group, values, duration=5.):
        request = GetMotionPlan.Request()
        req = request.motion_plan_request
        req.group_name, req.pipeline_id, req.planner_id = group, 'ompl', 'RRTConnectkConfigDefault'
        req.start_state = self.state()
        req.allowed_planning_time, req.num_planning_attempts = duration, 2
        req.max_velocity_scaling_factor = req.max_acceleration_scaling_factor = .2
        constraints = Constraints()
        for name, position in values.items():
            constraints.joint_constraints.append(JointConstraint(
                joint_name=name, position=float(position), tolerance_above=.0001,
                tolerance_below=.0001, weight=1.))
        req.goal_constraints = [constraints]
        return self.call(GetMotionPlan, '/plan_kinematic_path', request).motion_plan_response

    def execute(self, trajectory, stop=False):
        assert self.executor.wait_for_server(timeout_sec=10)
        handle = self.wait(self.executor.send_goal_async(ExecuteTrajectory.Goal(trajectory=trajectory)))
        assert handle.accepted
        result = handle.get_result_async()
        if stop:
            self.spin(.5)
            # Humble ExecuteTrajectory blocks its cancellation callback while
            # executing. Use the official MoveGroupInterface::stop/RViz Stop path.
            self.stop_pub.publish(String(data='stop'))
        return self.wait(result, timeout=35)

    def check_positions(self, goal, tolerance=.001):
        self.spin(.2)
        actual = dict(zip(self.latest.name, self.latest.position))
        assert all(abs(actual[k]-v) < tolerance for k, v in goal.items()), (goal, actual)
        assert abs(actual['left_finger']+actual['right_finger']) < 1e-8
        return actual


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--output', default='/tmp/arm_mock_check.json')
    args = p.parse_args()
    rclpy.init()
    audit = Audit()
    report = {'domain': 202, 'physical_commands_sent': False}
    try:
        hardware = audit.call(ListHardwareComponents, '/px100/controller_manager/list_hardware_components',
                              ListHardwareComponents.Request()).component
        assert len(hardware) == 1 and hardware[0].class_type == 'mock_components/GenericSystem'
        commands = {c.name for c in hardware[0].command_interfaces}
        assert commands == {j+'/position' for j in
                            ['waist', 'shoulder', 'elbow', 'wrist_angle', 'left_finger']}
        controllers = audit.call(ListControllers, '/px100/controller_manager/list_controllers',
                                 ListControllers.Request()).controller
        deadline = time.monotonic()+15
        while time.monotonic() < deadline and {c.name for c in controllers if c.state == 'active'} != {
                'joint_state_broadcaster', 'arm_controller', 'gripper_controller'}:
            audit.spin(.1)
            controllers = audit.call(ListControllers, '/px100/controller_manager/list_controllers',
                                     ListControllers.Request()).controller
        assert {c.name for c in controllers if c.state == 'active'} == {
            'joint_state_broadcaster', 'arm_controller', 'gripper_controller'}
        audit.checks.append('real_ros2_control_mock_backend_and_three_active_controllers')
        deadline = time.monotonic()+10
        while audit.latest is None and time.monotonic() < deadline:
            audit.spin(.1)
        assert audit.latest is not None, 'No Mock joint feedback'
        audit.check_positions(dict(waist=0., shoulder=0., elbow=0., wrist_angle=0., left_finger=.026))
        assert audit.validity(audit.state()).valid, 'Initial whole-robot state collides'
        assert not audit.node.get_publishers_info_by_topic('/cmd_vel')
        audit.checks.append('stationary_startup_with_valid_whole_robot_and_no_base_velocity_source')

        target = dict(waist=.2, shoulder=.25, elbow=-.25, wrist_angle=.1)
        plan = audit.plan('arm', target)
        assert plan.error_code.val == 1, plan.error_code
        assert set(plan.trajectory.joint_trajectory.joint_names) == set(target)
        result = audit.execute(plan.trajectory)
        assert result.status == GoalStatus.STATUS_SUCCEEDED and result.result.error_code.val == 1
        report['arm_final'] = audit.check_positions(target)
        audit.checks.append('moveit_arm_plan_execute_reaches_mock_joint_feedback')

        for value in [.035, .017, .026]:
            plan = audit.plan('hand', {'left_finger': value})
            assert plan.error_code.val == 1, plan.error_code
            result = audit.execute(plan.trajectory)
            assert result.result.error_code.val == 1, result
            audit.check_positions({'left_finger': value})
        assert all(abs(s['left_finger']+s['right_finger']) < 1e-8 for s in audit.samples)
        audit.checks.append('moveit_gripper_open_close_and_right_finger_mimic_feedback')

        fk_req = GetPositionFK.Request(header=self_header(audit), fk_link_names=['px100/ee_gripper_link'],
                                       robot_state=audit.state())
        fk = audit.call(GetPositionFK, '/compute_fk', fk_req)
        assert fk.error_code.val == 1
        ik = GetPositionIK.Request()
        ik.ik_request.group_name = 'arm'
        ik.ik_request.ik_link_name = 'px100/ee_gripper_link'
        ik.ik_request.robot_state = audit.state(dict(waist=0., shoulder=0., elbow=0., wrist_angle=0.))
        ik.ik_request.pose_stamped = fk.pose_stamped[0]
        ik.ik_request.avoid_collisions = True
        ik.ik_request.timeout.sec = 1
        solved = audit.call(GetPositionIK, '/compute_ik', ik)
        assert solved.error_code.val == 1, solved.error_code
        fk_req.robot_state = solved.solution
        actual_fk = audit.call(GetPositionFK, '/compute_fk', fk_req)
        x, y = fk.pose_stamped[0].pose.position, actual_fk.pose_stamped[0].pose.position
        assert math.dist((x.x,x.y,x.z), (y.x,y.y,y.z)) < .001
        audit.checks.append('four_dof_position_ik_solves_a_reachable_nonzero_target')

        colliding = dict(waist=0., shoulder=-1.2, elbow=0., wrist_angle=0.)
        invalid = audit.validity(audit.state(colliding))
        assert not invalid.valid and invalid.contacts
        report['collision_contacts'] = [[c.contact_body_1, c.contact_body_2] for c in invalid.contacts]
        rejected = audit.plan('arm', colliding, duration=1.)
        assert rejected.error_code.val != 1
        audit.checks.append('arm_against_robot_body_collision_detected_and_goal_rejected')

        box = CollisionObject(id='mock_test_block', header=self_header(audit), operation=CollisionObject.ADD)
        box.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[.10,.10,.10])]
        pose = deepcopy(fk.pose_stamped[0].pose)
        pose.orientation.x = pose.orientation.y = pose.orientation.z = 0.
        pose.orientation.w = 1.
        box.primitive_poses = [pose]
        scene = ApplyPlanningScene.Request()
        scene.scene.is_diff = True
        scene.scene.world.collision_objects = [box]
        assert audit.call(ApplyPlanningScene, '/apply_planning_scene', scene).success
        assert not audit.validity(audit.state()).valid
        box.operation = CollisionObject.REMOVE
        scene.scene.world.collision_objects = [box]
        assert audit.call(ApplyPlanningScene, '/apply_planning_scene', scene).success
        assert audit.validity(audit.state()).valid
        audit.checks.append('planning_scene_object_blocks_and_removal_restores_validity')

        plan = audit.plan('arm', dict(waist=.65, shoulder=.35, elbow=-.35, wrist_angle=0.))
        assert plan.error_code.val == 1
        result = audit.execute(plan.trajectory, stop=True)
        assert result.result.error_code.val == -7, result  # MoveIt PREEMPTED
        audit.spin(.3)
        stopped = dict(zip(audit.latest.name, audit.latest.position))
        audit.spin(.4)
        audit.check_positions(stopped, tolerance=1e-6)
        report['stop_action_status'] = result.status
        audit.checks.append('rviz_stop_event_interrupts_mock_trajectory_and_holds_position')
        report['passed'] = audit.checks
        report['joint_state_samples'] = len(audit.samples)
        Path(args.output).write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2))
    finally:
        audit.node.destroy_node()
        rclpy.shutdown()


def self_header(audit):
    from std_msgs.msg import Header
    return Header(frame_id='world', stamp=audit.node.get_clock().now().to_msg())


if __name__ == '__main__':
    main()
