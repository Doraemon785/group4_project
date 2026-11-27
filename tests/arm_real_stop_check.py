#!/usr/bin/env python3
"""Isolated, non-hardware regression: real JTC + thin SDK interface + proxy.

Needs the locally built tony_arm_control and official interbotix_xs_msgs.
Launches only child processes in localhost ROS domain 206; no robot/serial SDK.
"""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

import rclpy
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from interbotix_xs_msgs.msg import JointGroupCommand, JointSingleCommand
from interbotix_xs_msgs.srv import RobotInfo, RegisterValues
from moveit_msgs.srv import GetMotionPlan
from moveit_msgs.msg import Constraints, JointConstraint, RobotState
from moveit_msgs.action import ExecuteTrajectory
import yaml
from tony_slam_arm.real import real_descriptions

ROOT = Path(__file__).resolve().parents[1]
NAMES = ['waist', 'shoulder', 'elbow', 'wrist_angle']


class Probe(Node):
    def __init__(self):
        super().__init__('arm_stop_regression_probe')
        self.q = [0., -.3, .2, .1]
        self.bias = .004  # Below explicit handover gap; larger errors are tested separately.
        self.commands = []
        self.singles = []
        self.device_goals = list(self.q)
        self.send_feedback = True
        self.frozen_stamp = None
        self.send_heartbeat = True
        self.status = {}
        self.js = self.create_publisher(JointState, '/px100/joint_states', 1)
        self.hb = self.create_publisher(Empty, '/arm_real/heartbeat', 1)
        self.create_subscription(JointGroupCommand, '/px100/commands/joint_group', self.command, 10)
        self.create_subscription(JointSingleCommand, '/px100/commands/joint_single', self.single, 10)
        self.create_service(RobotInfo, '/px100/get_robot_info', self.info)
        self.create_service(RegisterValues, '/px100/get_motor_registers', self.registers)
        self.create_subscription(String, '/arm_real/status', self.on_status, 10)
        self.create_timer(.01, self.tick)
        self.service = self.create_client(SetBool, '/arm_real/set_enabled')
        self.controller_list = self.create_client(ListControllers, '/px100/controller_manager/list_controllers')
        self.action = ActionClient(self, FollowJointTrajectory, '/arm_real/follow_joint_trajectory')
        self.wrist_action = ActionClient(self, FollowJointTrajectory, '/arm_real_wrist/follow_joint_trajectory')
        self.mode_service = self.create_client(SetBool, '/arm_real/set_wrist_mode')

    def command(self, msg):
        assert msg.name == 'arm'
        self.commands.append(list(msg.cmd))
        self.device_goals = list(msg.cmd)
        self.q = list(msg.cmd)
        self.q[1] -= self.bias

    def single(self, msg):
        assert msg.name == 'wrist_angle'
        self.singles.append((msg.name, msg.cmd))
        self.device_goals[3] = msg.cmd
        self.q[3] = msg.cmd

    def info(self, _, reply):
        reply.joint_names = NAMES
        reply.num_joints = 4
        return reply

    def registers(self, request, reply):
        assert request.cmd_type == 'group' and request.name == 'arm'
        q = self.device_goals if request.reg == 'Goal_Position' else self.q
        reply.values = [round(2048 + v*4096/(2*__import__('math').pi)) for v in q]
        return reply

    def on_status(self, msg):
        self.status = json.loads(msg.data)

    def tick(self):
        if self.send_feedback:
            self.js.publish(JointState(header=__import__('std_msgs.msg', fromlist=['Header']).Header(
                stamp=self.frozen_stamp or self.get_clock().now().to_msg()), name=NAMES+['left_finger','right_finger'],
                position=self.q+[.026,-.026]))
        if self.send_heartbeat:
            self.hb.publish(Empty())

    def until(self, predicate, timeout=8):
        end = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() > end:
                raise AssertionError(f'Timed out; status={self.status}')
            rclpy.spin_once(self, timeout_sec=.02)

    def wait(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.02)

    def result(self, future, timeout=8):
        self.until(future.done, timeout)
        return future.result()

    def enable(self, value):
        reply = self.result(self.service.call_async(SetBool.Request(data=value)))
        assert reply.success, reply.message
        return reply

    def goal(self, duration=3, delta=.03):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = NAMES
        q = list(self.commands[-1] if self.commands else self.q)
        q[0] += delta
        point = JointTrajectoryPoint(positions=q)
        point.time_from_start.sec = duration
        goal.trajectory.points = [point]
        return self.result(self.action.send_goal_async(goal))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    assert os.environ.get('ROS_DOMAIN_ID') == '206', 'Test requires isolated domain 206'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    args.output.mkdir(parents=True, exist_ok=True)
    runtime = Path(tempfile.mkdtemp(prefix='arm_stop_check_'))
    description = real_descriptions((ROOT/'urdf/robot.urdf').read_text(),
        (ROOT/'urdf/robot.srdf').read_text(), yaml.safe_load((ROOT/'config/moveit/initial_positions.yaml').read_text()))
    model = description['robot_description']
    params = runtime/'robot.yaml'
    params.write_text(yaml.safe_dump({'/**': {'ros__parameters': {'robot_description': model}}}))
    children = []
    logs = []
    def start(name, command):
        log = (args.output/f'{name}.log').open('w')
        logs.append(log)
        child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        children.append(child)
        return child
    rclpy.init()
    p = Probe()
    checks = []
    try:
        start('controller', ['ros2', 'run', 'controller_manager', 'ros2_control_node',
              '--ros-args', '-r', '__ns:=/px100', '--params-file', str(params),
              '--params-file', str(ROOT/'config/moveit/real_controllers.yaml')])
        p.until(lambda: p.controller_list.service_is_ready(), 15)
        start('spawner', ['ros2', 'run', 'controller_manager', 'spawner', 'arm_controller',
                         '-c', '/px100/controller_manager', '--inactive'])
        def inactive():
            f = p.controller_list.call_async(ListControllers.Request())
            reply = p.result(f)
            return any(c.name == 'arm_controller' and c.state == 'inactive' for c in reply.controller)
        p.until(inactive)
        start('wrist_spawner', ['ros2', 'run', 'controller_manager', 'spawner', 'wrist_controller',
                              '-c', '/px100/controller_manager', '--inactive'])
        def wrist_inactive():
            reply = p.result(p.controller_list.call_async(ListControllers.Request()))
            return any(c.name == 'wrist_controller' and c.state == 'inactive' for c in reply.controller)
        p.until(wrist_inactive)
        p.wait(.3)
        assert not p.commands, 'Inactive startup must not emit a pose'
        checks.append('inactive startup emits no SDK command')
        start('supervisor', ['ros2', 'run', 'tony_arm_control', 'arm_execution_supervisor.py',
              '--ros-args', '--params-file', str(params), '--params-file',
              str(ROOT/'hardware/tony_arm_control/config/execution_supervisor.yaml')])
        p.until(lambda: p.service.service_is_ready() and p.action.server_is_ready())
        assert not p.goal().accepted
        checks.append('disabled trajectory rejected')
        # Simulate explicit supported manual reposition with both controllers
        # inactive. Cache initialization must not send any device command.
        p.q[1] = -.25
        p.device_goals = list(p.q)  # operator preparation preloaded device goal
        p.wait(.6)
        initialize = p.create_client(Trigger, '/arm_real/initialize_supported_pose')
        p.until(initialize.service_is_ready)
        assert p.result(initialize.call_async(Trigger.Request())).success
        assert not p.commands
        checks.append('explicit inactive initialization refreshes stale command cache without device writes')
        # Test activation is explicit; never run the torque/serial preparation helper.
        from controller_manager_msgs.srv import SwitchController
        switch = p.create_client(SwitchController, '/px100/controller_manager/switch_controller')
        p.until(switch.service_is_ready)
        q = SwitchController.Request(activate_controllers=['arm_controller'], strictness=2)
        q.timeout.sec = 3
        assert p.result(switch.call_async(q)).ok
        p.until(lambda: bool(p.commands))
        assert abs(p.commands[0][1] + .25) < 1e-6, p.commands[0]
        assert not p.result(initialize.call_async(Trigger.Request())).success
        checks.append('activation uses explicit new pose; cache reset is rejected while controller owns interfaces')
        p.wait(.7)
        initial_target = p.commands[-1][1]
        assert abs(p.q[1] - initial_target + p.bias) < 1e-6
        p.enable(True)
        goal = p.goal(duration=2)
        assert goal.accepted
        assert p.result(goal.get_result_async(), 6).status == 4  # SUCCEEDED
        p.wait(.5)
        assert abs(p.commands[-1][1] - initial_target) < 1e-6
        checks.append('real JTC succeeds with finite static error; final target retained')
        p.enable(False)
        count = len(p.commands)
        p.wait(.3)
        assert len(p.commands) == count
        checks.append('stop after success does not rebase final target to measurement')
        p.enable(True)
        goal = p.goal(duration=5, delta=.08)
        assert goal.accepted
        pending = goal.get_result_async()
        p.wait(.5)
        before_stop = len(p.commands)
        p.enable(False)
        reply = p.result(pending)
        assert reply.status != 4
        p.wait(.5)
        assert len(p.commands) >= before_stop
        stopped_target = p.commands[-1]
        count = len(p.commands)
        for _ in range(4):
            p.enable(False)
            p.wait(.2)
        assert p.commands[-1] == stopped_target
        assert len(p.commands) == count
        checks.append('active stop cancels JTC; four repeated stops preserve fixed hold despite bias')
        p.enable(True)
        p.wait(.3)
        assert p.commands[-1] == stopped_target
        p.enable(False)
        assert p.commands[-1] == stopped_target
        checks.append('re-enable/disable without a trajectory sends no new target')
        # A stable offset cannot silently become a new command at the next start.
        p.q[1] -= .02
        p.wait(.8)
        p.enable(True)
        count = len(p.commands)
        assert not p.goal().accepted
        p.wait(.2)
        assert len(p.commands) == count
        p.enable(False)
        p.q[1] += .02
        p.wait(.8)
        checks.append('command-to-measurement gap rejects trajectory before any SDK write')
        # Explicitly switch official controllers and command only the wrist.
        reply = p.result(p.mode_service.call_async(SetBool.Request(data=True)))
        assert reply.success, reply.message
        p.until(lambda: p.status.get('mode') == 'wrist')
        p.wait(.8)
        passive = p.device_goals[:3]
        group_count = len(p.commands)
        p.enable(True)
        assert not p.goal().accepted, 'Full-arm action cannot execute in wrist mode'
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = ['wrist_angle']
        point = JointTrajectoryPoint(positions=[p.q[3]+.04])
        point.time_from_start.sec = 2
        g.trajectory.points = [point]
        wrist = p.result(p.wrist_action.send_goal_async(g))
        assert wrist.accepted
        assert p.result(wrist.get_result_async()).status == 4
        assert p.singles and p.device_goals[:3] == passive and len(p.commands) == group_count
        checks.append('official wrist JTC succeeds using single commands; all unselected device goals unchanged')
        p.wait(.8)  # Fresh device readback after reaching the previous endpoint.
        # Verify the actual MoveIt planning group and controller selection, not
        # only direct FollowJointTrajectory calls. No RViz/robot is launched.
        load = lambda name: yaml.safe_load((ROOT/'config/moveit'/name).read_text())
        ompl = load('ompl_planning.yaml'); ompl['wrist_test'] = json.loads(json.dumps(ompl['arm']))
        moveit_params = dict(robot_description=model,
            robot_description_semantic=description['robot_description_semantic'],
            robot_description_kinematics=load('kinematics.yaml'),
            robot_description_planning=load('joint_limits.yaml'),
            planning_pipelines=['ompl'], default_planning_pipeline='ompl', ompl=ompl)
        moveit_params.update(load('real_moveit_controllers.yaml'))
        moveit_params.update(load('trajectory_execution.yaml'))
        moveit_params['trajectory_execution'].update(allowed_goal_duration_margin=4.0,
                                                    allowed_start_tolerance=.01)
        mp = runtime/'moveit.yaml'
        mp.write_text(yaml.safe_dump({'/**': {'ros__parameters': moveit_params}}))
        start('moveit', ['ros2','run','moveit_ros_move_group','move_group','--ros-args',
                        '--params-file',str(mp),'-r','joint_states:=/px100/joint_states'])
        planner = p.create_client(GetMotionPlan, '/plan_kinematic_path')
        executor = ActionClient(p, ExecuteTrajectory, '/execute_trajectory')
        p.until(lambda: planner.service_is_ready() and executor.server_is_ready(), 20)
        request = GetMotionPlan.Request()
        request.motion_plan_request.group_name = 'wrist_test'
        request.motion_plan_request.allowed_planning_time = 5.0
        request.motion_plan_request.max_velocity_scaling_factor = .15
        request.motion_plan_request.max_acceleration_scaling_factor = .15
        request.motion_plan_request.start_state = RobotState(joint_state=JointState(
            name=NAMES+['left_finger','right_finger'], position=p.q+[.026,-.026]))
        request.motion_plan_request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name='wrist_angle', position=p.q[3]+.035,
                            tolerance_above=.0001, tolerance_below=.0001, weight=1.0)])]
        plan = p.result(planner.call_async(request), 10).motion_plan_response
        assert plan.error_code.val == 1, plan.error_code
        assert plan.trajectory.joint_trajectory.joint_names == ['wrist_angle']
        executed = p.result(executor.send_goal_async(ExecuteTrajectory.Goal(trajectory=plan.trajectory)))
        assert executed.accepted
        result = p.result(executed.get_result_async(), 12)
        assert result.result.error_code.val == 1, result
        assert p.device_goals[:3] == passive and len(p.commands) == group_count
        checks.append('MoveIt wrist_test plans and executes through wrist proxy/JTC with whole-robot model retained')
        p.wait(.8)
        g.trajectory.points[0].positions[0] += .08
        g.trajectory.points[0].time_from_start.sec = 5
        wrist = p.result(p.wrist_action.send_goal_async(g))
        assert wrist.accepted
        p.wait(.3)
        cancel_at = time.monotonic()
        p.enable(False)
        assert p.result(wrist.get_result_async()).status != 4
        p.wait(.15)
        assert p.status.get('state') == 'STOPPING', p.status
        p.until(lambda: p.status.get('state') == 'DISABLED')
        assert time.monotonic() - cancel_at >= .5
        assert p.device_goals[:3] == passive and len(p.commands) == group_count
        count = len(p.singles)
        for _ in range(3):
            p.enable(False); p.wait(.2)
        assert len(p.singles) == count and p.device_goals[:3] == passive
        checks.append('wrist cancel/repeated stops preserve shoulder goals and require post-stop observation window')
        reply = p.result(p.mode_service.call_async(SetBool.Request(data=False)))
        assert reply.success, reply.message
        p.wait(.8)
        p.enable(True)
        goal = p.goal(duration=5)
        assert goal.accepted
        pending = goal.get_result_async()
        p.send_heartbeat = False
        assert p.result(pending, 5).status != 4
        p.until(lambda: p.status.get('state') == 'DISABLED')
        p.wait(.5)
        held = p.commands[-1]
        p.wait(.6)
        assert p.commands[-1] == held
        checks.append('GUI lease expiry cancels once on robot side and locks execution')
        p.send_heartbeat = True
        p.wait(.3)
        p.enable(True)
        p.bias = .15
        goal = p.goal(duration=5)
        assert goal.accepted
        p.wait(.3)
        # If no changed command has arrived yet, inject load error explicitly.
        p.q = list(p.commands[-1]); p.q[1] -= p.bias
        reply = p.result(goal.get_result_async(), 5)
        assert reply.status != 4
        assert reply.result.error_code == -4, reply
        p.until(lambda: p.status.get('state') == 'FAULT')
        held = p.commands[-1]
        p.wait(.7)
        assert p.commands[-1] == held
        checks.append('JTC path tolerance abort propagates; persistent hold error locks fault instead of false stopped success')
        # Stale SDK state cannot be used to invent a replacement hold pose.
        p.frozen_stamp = p.get_clock().now().to_msg()
        count = len(p.commands)
        p.wait(1.0)
        assert len(p.commands) == count
        reply = p.result(p.service.call_async(SetBool.Request(data=True)))
        assert not reply.success
        assert not p.status['hardware_ready']
        checks.append('replayed stale samples at 100 Hz do not refresh hardware state or authorize a new pose')
        report = dict(passed=True, checks=checks, final_status=p.status,
                      sdk_commands=len(p.commands), shoulder_bias=p.bias)
        (args.output/'report.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2))
    finally:
        for child in reversed(children):
            child.terminate()
        for child in reversed(children):
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill(); child.wait()
        for log in logs:
            log.close()
        p.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
