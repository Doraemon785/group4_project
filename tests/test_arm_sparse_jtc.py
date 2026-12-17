"""Check that the course JTC adapter preserves the requested trajectory schedule."""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
import math
import json
import unittest
from types import SimpleNamespace

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

script = Path(__file__).resolve().parents[1] / 'scripts' / 'arm_sparse_jtc.py'
spec = spec_from_file_location('arm_sparse_jtc', script)
adapter = module_from_spec(spec)
spec.loader.exec_module(adapter)


class SparseTrajectoryTest(unittest.TestCase):
    def test_only_live_matching_pick_rise_bypasses_joint_settling(self):
        node = adapter.SparseTrajectoryAdapter.__new__(adapter.SparseTrajectoryAdapter)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['wrist_angle', 'waist', 'shoulder', 'elbow']
        goal.trajectory.points = [JointTrajectoryPoint(positions=[-1., .1, 1., 0.])]
        endpoint = dict(waist=.1, shoulder=1., elbow=0., wrist_angle=-1.)
        for phase in ('grasp_rise', 'grasp_wrist', 'stowing', 'base_insert'):
            node.on_arm_state(SimpleNamespace(data=json.dumps(
                dict(phase=phase, busy=True, rise_endpoint=endpoint))))
            self.assertEqual(node.matches_pickup_rise(goal), phase in ('grasp_rise', 'grasp_wrist'))
            goal.trajectory.points[0].positions[0] = -.99
            self.assertFalse(node.matches_pickup_rise(goal))
            goal.trajectory.points[0].positions[0] = -1.
            node.rise_received = 0.
            self.assertFalse(node.matches_pickup_rise(goal))

    def test_original_timing_and_endpoint(self):
        for count, expected in [(1, [0]), (7, [0, 3, 6]), (8, [0, 3, 6, 7])]:
            with self.subTest(count=count):
                goal = FollowJointTrajectory.Goal()
                goal.trajectory.joint_names = ['waist']
                goal.goal_time_tolerance = Duration(sec=4)
                goal.trajectory.points = [
                    JointTrajectoryPoint(positions=[float(index)], time_from_start=Duration(sec=index))
                    for index in range(count)
                ]
                forwarded = adapter.sparse_goal(goal)
                self.assertEqual(forwarded.trajectory.points, [goal.trajectory.points[i] for i in expected])
                self.assertEqual(forwarded.trajectory.joint_names, goal.trajectory.joint_names)
                self.assertEqual(forwarded.goal_time_tolerance, goal.goal_time_tolerance)
                self.assertEqual(len(goal.trajectory.points), count)


class EndpointTest(unittest.TestCase):
    def setUp(self):
        self.goal = FollowJointTrajectory.Goal()
        self.goal.trajectory.joint_names = ['waist', 'shoulder']
        self.goal.trajectory.points = [JointTrajectoryPoint(positions=[1., .5])]
        self.check = adapter.EndpointCheck(self.goal, 10**9)

    def sample(self, ms, error=0., *, now=None):
        msg = JointState(name=['gripper', 'shoulder', 'waist'], position=[2., .5 + error, 1.])
        stamp = 10**9 + ms * 10**6
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
        now = ms if now is None else now
        self.check.observe(msg, 10**9 + now * 10**6, now / 1000.)
        return self.check.settled(now / 1000.)

    def test_requires_fresh_full_window_and_correct_endpoint(self):
        for ms in range(100, 1000, 100):
            self.assertFalse(self.sample(ms, math.radians(1.01)))
        for ms in range(1000, 1500, 100):
            self.assertFalse(self.sample(ms))
        self.assertTrue(self.sample(1500, .001))
        self.assertFalse(self.sample(1600, math.radians(4.)))

    def test_slow_drift_and_missing_feedback_reset_window(self):
        for ms in range(100, 1000, 100):
            self.assertFalse(self.sample(ms, ms * .00001))
        self.assertFalse(self.sample(1500))
        self.assertFalse(self.sample(1600, float('nan')))
        for ms in range(1700, 2200, 100):
            self.assertFalse(self.sample(ms))
        self.assertTrue(self.sample(2200))
        self.assertFalse(self.check.settled(2.8))

    def test_replayed_feedback_cannot_satisfy_settling(self):
        for ms in range(100, 1100, 100):
            self.assertFalse(self.sample(0, now=ms))
            self.assertFalse(self.sample(100, now=ms))
        self.assertFalse(self.sample(400, now=1100))
        self.assertEqual(len(self.check.samples), 1)

    def test_stricter_action_tolerance_is_preserved(self):
        self.goal.goal_tolerance = [JointTolerance(name='shoulder', position=.01)]
        self.check = adapter.EndpointCheck(self.goal, 10**9)
        for ms in range(100, 1000, 100):
            self.assertFalse(self.sample(ms, .012))

    def test_one_degree_inclusive_even_with_looser_request(self):
        self.goal.goal_tolerance = [JointTolerance(name='shoulder', position=.05)]
        for sign in (-1, 1):
            self.check = adapter.EndpointCheck(self.goal, 10**9)
            for ms in range(100, 700, 100):
                settled = self.sample(ms, sign * math.radians(1.))
            self.assertTrue(settled)
            self.assertFalse(self.sample(700, sign * math.radians(1.001)))
