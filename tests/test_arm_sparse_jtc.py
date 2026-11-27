"""Check that the course JTC adapter preserves the requested trajectory schedule."""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
import unittest

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

script = Path(__file__).resolve().parents[1] / 'scripts' / 'arm_sparse_jtc.py'
spec = spec_from_file_location('arm_sparse_jtc', script)
adapter = module_from_spec(spec)
spec.loader.exec_module(adapter)


class SparseTrajectoryTest(unittest.TestCase):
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
