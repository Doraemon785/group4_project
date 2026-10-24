"""Integration contracts at the task/BT boundary, without simulator truth."""
import threading
import time
from pathlib import Path
import unittest
from unittest.mock import Mock
import numpy as np
import rclpy
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from tony_slam_traffic.topological_mission import TopologicalMission
from tony_slam_traffic.topology_geometry import ObservedGrid
from tony_slam_traffic.supervisor import TrafficSupervisor


class ContinuityTests(unittest.TestCase):
    def setUp(self):
        route=Path(__file__).resolve().parents[1]/'config/topological_route.yaml'
        rclpy.init(args=['--ros-args','-p','route_file:='+str(route)])
        self.node=TopologicalMission()
        self.node.goal_pub=Mock();self.node.control_pub=Mock()
        self.node.nav=Mock();self.node.nav.send_goal_async.return_value=Mock()
        self.node.active=True

    def tearDown(self):
        self.node.destroy_node();rclpy.shutdown()

    def test_many_horizons_use_one_public_action(self):
        for distance in np.arange(.8,2.0,.15):
            self.node.navigate(np.array([distance,0.]),0.,'advance')
        self.assertEqual(self.node.nav.send_goal_async.call_count,1)
        self.assertGreater(self.node.goal_updates,5)
        self.assertEqual(self.node.goal_count,1)

    def test_uncertainty_uses_bounded_observe_then_checked_backup(self):
        n=self.node
        n.grid=ObservedGrid(np.zeros((200,200)),.02,[-2,-2])
        n.pose=Mock(return_value=(np.zeros(2),0.))
        n.ready=Mock(return_value=True)
        n.scan_points=Mock(return_value=np.empty((0,2)))
        n.geometry_since=n.get_clock().now().nanoseconds/1e9-2
        n.uncertain(ValueError('wall missing'))
        self.assertEqual(n.control_pub.publish.call_args.args[0].data,18)
        self.assertEqual(n.recovery_count,1)
        n.on_bt_event(String(data='observe:success'));n.recovery_wait_until=0
        n.uncertain(ValueError('wall still missing'))
        self.assertEqual(n.control_pub.publish.call_args.args[0].data,20)
        n.on_bt_event(String(data='backup:success'));n.recovery_wait_until=0
        n.recovery_count=2
        n.uncertain(ValueError('wall still missing'))
        self.assertEqual(n.control_pub.publish.call_args.args[0].data,16)

    def test_traffic_hold_cannot_request_observation_or_backup(self):
        n=self.node;n.traffic={'stop_required':True}
        n.step()
        self.assertEqual(n.phase,'traffic_hold')
        self.assertEqual(n.control_pub.publish.call_args.args[0].data,0)
        self.assertIsNone(n.recovery)

    def test_resume_uses_latest_rolling_pose_but_keeps_ordinary_goal(self):
        proxy=Mock();proxy.lock=threading.RLock();proxy.latest_mission_goal=PoseStamped()
        proxy.latest_mission_goal.pose.position.x=2.4;proxy.mission_goal_received=time.monotonic()
        request=NavigateToPose.Goal();request.pose.pose.position.x=.8
        request.behavior_tree='/share/config/topological_navigation.xml'
        resumed=TrafficSupervisor.request_for_resume(proxy,request)
        self.assertEqual(resumed.pose.pose.position.x,2.4)
        self.assertEqual(request.pose.pose.position.x,.8)
        request.behavior_tree=''
        self.assertEqual(TrafficSupervisor.request_for_resume(proxy,request).pose.pose.position.x,.8)
        request.behavior_tree='/share/config/topological_navigation.xml';proxy.mission_goal_received=0.
        self.assertIsNone(TrafficSupervisor.request_for_resume(proxy,request))


if __name__=='__main__':unittest.main()
