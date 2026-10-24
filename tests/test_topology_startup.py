"""Construct both ROS nodes to catch launch/parameter integration failures."""
from pathlib import Path
import unittest
import rclpy
from tony_slam_traffic.topological_mission import TopologicalMission
from tony_slam_traffic.course_events import CourseEvents


class StartupTests(unittest.TestCase):
    def test_nodes_construct_with_declared_parameters(self):
        root=Path(__file__).resolve().parents[1]
        rclpy.init(args=['--ros-args','-p','route_file:='+str(root/'config/topological_route.yaml'),
                        '-p','events_file:='+str(root/'config/course_events.yaml'),
                        '-p','world_file:='+str(root/'gazebo/course_world.sdf'),'-p','enabled:=false'])
        mission=events=None
        try:
            mission=TopologicalMission();events=CourseEvents()
            self.assertEqual(mission.phase,'idle')
            self.assertEqual(len(mission.route['transitions']),4)
            self.assertFalse(events.get_parameter('enabled').value)
        finally:
            if events:
                events.stop_event.set();events.worker.join(timeout=1.);events.destroy_node()
            if mission:mission.destroy_node()
            rclpy.shutdown()


if __name__=='__main__':unittest.main()
