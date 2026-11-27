#!/usr/bin/env python3
"""Source-level control contract tests. Local ROS domain 208; no device backend."""
import importlib.util
import json
import math
import os
from pathlib import Path
import time

import rclpy
from rclpy.parameter import Parameter
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTrajectoryControllerState
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ROOT = Path(__file__).resolve().parents[1]


def main():
    assert os.environ.get('ROS_DOMAIN_ID') == '208'
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    spec = importlib.util.spec_from_file_location('supervisor', ROOT/'hardware/tony_arm_control/scripts/arm_execution_supervisor.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    # Pass ROS parameters through a temporary YAML, exactly as the backend does.
    import tempfile, yaml
    with tempfile.TemporaryDirectory(prefix='arm_semantics_') as directory:
        params = Path(directory)/'params.yaml'
        params.write_text(yaml.safe_dump({'/**': {'ros__parameters': {
            'robot_description': (ROOT/'urdf/robot.urdf').read_text(),
            'require_register_feedback': False}}}))
        rclpy.init(args=['--ros-args', '--params-file', str(params)])
        node = module.ArmExecutionSupervisor()
        checks = []
        try:
            names = list(node.names)
            q = [0., -.3, .2, .1]
            node.feedback = dict(zip(names, q)); node.last_commands = dict(zip(names, q))
            g = FollowJointTrajectory.Goal()
            g.trajectory.joint_names = names[::-1]
            g.trajectory.points = [JointTrajectoryPoint(positions=q[::-1])]
            assert node.trajectory_error(g) == ''
            checks.append('joint-name mapping accepts reordered valid trajectory')
            node.feedback['shoulder'] -= .035
            assert 'rebase' in node.trajectory_error(g)
            checks.append('historical 2-degree shoulder rebase rejected before execution')
            node.feedback['shoulder'] += .035
            g.trajectory.points[0].positions[0] = math.nan
            assert 'invalid' in node.trajectory_error(g)
            checks.append('NaN trajectory cannot reach the SDK')
            g.trajectory.points[0].positions = q[::-1]
            g.trajectory.points[0].velocities = [0., 0., math.inf, 0.]
            assert 'Invalid velocities' in node.trajectory_error(g)
            checks.append('nonfinite derivative rejected')
            msg = JointTrajectoryControllerState(joint_names=names[::-1])
            msg.reference.positions = q[::-1]; msg.output.positions = q[::-1]
            node.on_controller(msg)
            assert node.reference == dict(zip(names, q))
            checks.append('controller reference/output normalized by names, not array order')
            sample = JointState(name=names, position=q)
            sample.header.stamp = node.get_clock().now().to_msg()
            node.on_feedback(sample)
            received = node.feedback_at
            sample.position[1] -= .1
            node.on_feedback(sample)
            assert node.feedback_at == received and node.feedback['shoulder'] == q[1]
            checks.append('duplicate source stamp cannot refresh or replace measured state')
            node.history.clear()
            now = time.monotonic()
            node.history.extend([(now-.6, tuple(q)), (now, tuple(q))])
            node.feedback_at = now
            assert node.stationary()
            node.reset_stop_window()
            assert not node.stationary()
            checks.append('pre-cancel stationary history never proves post-cancel standstill')
            node.feedback = dict(zip(names, q)); node.last_commands = dict(zip(names, q))
            node.require_registers = True
            node.register_at = node.present_at = time.monotonic()
            node.command_changed_at = time.monotonic()-1
            node.goal_ticks = {n: round(2048+v*4096/(2*math.pi)) for n, v in zip(names,q)}
            node.present_ticks = dict(node.goal_ticks)
            assert not node.hold_error()
            node.goal_ticks['wrist_angle'] += 12
            assert 'does not match' in node.hold_error()
            checks.append('published command is not mistaken for device acknowledgment')
            print(json.dumps(dict(passed=True, checks=checks), indent=2))
        finally:
            node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
