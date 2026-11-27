"""Integration contracts at the task/BT boundary, without simulator truth."""
from pathlib import Path
import unittest
from unittest.mock import Mock, patch
from threading import RLock
from types import SimpleNamespace
from nav2_msgs.action import NavigateToPose
from tony_slam_traffic.supervisor import TrafficSupervisor
import numpy as np
import rclpy
from tony_slam_traffic.topological_mission import TopologicalMission
from tony_slam_traffic.topology_geometry import CenterCostmap, ObservedGrid


class ContinuityTests(unittest.TestCase):
    def setUp(self):
        route=Path(__file__).resolve().parents[1]/'config/topological_route.yaml'
        rclpy.init(args=['--ros-args','-p','route_file:='+str(route)])
        self.node=TopologicalMission()
        free = np.zeros((100, 100), dtype=np.int8)
        self.node.grid = ObservedGrid(free, .05, [-1., -1.])
        self.node.center_costmap = CenterCostmap(free, .05, [-1., -1.])
        self.node.goal_pub=Mock();self.node.control_pub=Mock()
        self.node.nav=Mock();self.node.nav.send_goal_async.return_value=Mock()
        self.node.active=True

    def tearDown(self):
        self.node.destroy_node();rclpy.shutdown()

    def test_in_flight_destination_survives_missing_geometry(self):
        n = self.node
        n.traffic = {'stop_required': False}
        n.navigate(np.array([2., 0.]), 0., 'advance')
        n.sending.done.return_value = False
        n.pose = Mock(side_effect=AssertionError('in-flight navigation sampled geometry'))
        n.step()
        self.assertEqual(n.phase, 'running')
        self.assertEqual(n.nav.send_goal_async.call_count, 1)
        self.assertEqual(n.nav.send_goal_async.call_args.args[0].behavior_tree, '')
        n.control_pub.publish.assert_not_called()
        n.goal_pub.publish.assert_not_called()

    def test_no_semantic_destination_waits_without_commanding_recovery(self):
        n = self.node
        n.uncertain(ValueError('no observed destination'))
        self.assertEqual(n.phase, 'waiting_geometry')
        n.control_pub.publish.assert_not_called()
        n.nav.send_goal_async.assert_not_called()

    def test_clear_nav2_cell_does_not_authorize_unobserved_goal_envelope(self):
        n = self.node
        grid = n.grid.grid.copy()
        grid[20, 61] = -1  # Next to the known-free center at (2, 0).
        n.grid = ObservedGrid(grid, .05, [-1., -1.])
        for kind in ('advance', 'corner', 'return'):
            with self.assertRaisesRegex(ValueError, 'SLAM'):
                n.navigate([2., 0.], 0., kind)
        n.nav.send_goal_async.assert_not_called()

    def test_station_goal_waits_for_slam_before_sending_once(self):
        from runpy import run_path
        course = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/full_course_mission.py'))['CourseMission']
        n = self.node
        n.field = True
        n.pose = lambda: (np.zeros(2), 0.)
        n.start_blocked = course.start_blocked.__get__(n)
        n.direct_goal = course.direct_goal.__get__(n)
        n.pending_direct_goal = n.direct_future = n.direct_result = n.direct_handle = None
        n.nav.send_goal_async.return_value.done.return_value = False
        explored = n.grid
        n.grid = None
        n.direct_goal([2., 0.], .1)
        self.assertFalse(course.direct_done(n))
        n.nav.send_goal_async.assert_not_called()
        n.grid = explored
        self.assertFalse(course.direct_done(n))
        self.assertFalse(course.direct_done(n))
        n.nav.send_goal_async.assert_called_once()
        nominal_request = n.nav.send_goal_async.call_args.args[0]
        handle = Mock(accepted=True)
        n.direct_future.done.return_value = True
        n.direct_future.result.return_value = handle
        handle.get_result_async.return_value.result.return_value.status = 6
        n.reselect_direct_goal = course.reselect_direct_goal.__get__(n)
        self.assertFalse(course.direct_done(n))
        self.assertFalse(course.direct_done(n))
        self.assertTrue(n.active)
        self.assertEqual(n.nav.send_goal_async.call_count, 2)
        self.assertNotEqual(n.nav.send_goal_async.call_args.args[0].pose.pose.position,
                            nominal_request.pose.pose.position)

    def test_corner_commits_on_nav2_success_and_returns_directly_to_start(self):
        n = self.node
        n.heading = 0.
        n.traffic = {'stop_required': False}
        n.start_pose = [0., 0., 0.]
        n.corners = [{'id': t['id']} for t in n.route['transitions'][:-1]]
        n.goal = dict(kind='corner', x=1., y=2., yaw=1.57)
        n.result = Mock()
        n.result.result.return_value.status = 4
        n.ready = Mock(return_value=True)
        n.step()
        self.assertEqual(len(n.corners), len(n.route['transitions']))
        self.assertEqual(n.goal['kind'], 'return')
        self.assertEqual(n.nav.send_goal_async.call_count, 1)

    def test_aborted_corner_does_not_advance_the_route(self):
        n = self.node
        n.traffic = {'stop_required': False}
        n.goal = dict(kind='corner', x=1., y=2., yaw=1.57)
        n.result = Mock()
        n.result.result.return_value.status = 6
        n.step()
        self.assertTrue(n.active)
        self.assertEqual(n.phase, 'waiting_geometry')
        self.assertEqual(n.corners, [])
        self.assertIsNone(n.goal)
        self.assertFalse(n.grid.goal_candidates([[1., 2.]], n.navigation_clearance,
                                                n.center_costmap, n.rejected_goals)[0])
        replacement = n.nearby_destination([1., 2.])
        self.assertIsNotNone(replacement)
        self.assertFalse(np.array_equal(n.center_costmap.cells(replacement), n.center_costmap.cells([1., 2.])))

    def test_newly_blocked_active_goal_cancels_once_and_waits_before_reselection(self):
        n = self.node
        n.traffic = {'stop_required': False}
        n.goal = dict(kind='advance', x=2., y=0., yaw=0.)
        n.result = Mock()
        n.result.done.return_value = False
        handle = n.nav_handle = Mock()
        n.center_costmap.costs = n.center_costmap.costs.astype(np.uint8)
        n.center_costmap.costs[20, 60] = 254
        n.step()
        n.step()
        handle.cancel_goal_async.assert_called_once()
        n.nav.send_goal_async.assert_not_called()
        n.result.done.return_value = True
        n.result.result.return_value.status = 5
        n.step()
        self.assertTrue(n.active)
        self.assertIsNone(n.goal)
        self.assertEqual(len(n.rejected_goals), 1)

    def test_traffic_hold_leaves_goal_owned_by_the_proxy(self):
        n = self.node
        n.traffic = {'stop_required': True}
        n.step()
        self.assertEqual(n.phase, 'traffic_hold')
        n.control_pub.publish.assert_not_called()

    def test_proxy_resumes_same_destination_after_traffic_hold(self):
        request = NavigateToPose.Goal()
        request.pose.header.frame_id = 'map'
        request.pose.pose.position.x = 2.4
        handle = Mock(request=request, is_cancel_requested=False)
        handle.goal_id.uuid = bytes(16)
        backend = Mock(accepted=True)
        backend.get_result_async.return_value.done.return_value = True
        backend.get_result_async.return_value.result.return_value.status = 4
        client = Mock()
        client.send_goal_async.return_value.result.return_value = backend
        proxy = SimpleNamespace(lock=RLock(), backends={'navigate_to_pose': client},
                                get_clock=self.node.get_clock, state=Mock())
        proxy.state.side_effect = [{'stop_required': stop} for stop in (False, True, False, False)]
        with patch('tony_slam_traffic.supervisor.time.sleep'):
            TrafficSupervisor.execute(proxy, handle, 'navigate_to_pose', NavigateToPose)
        backend.cancel_goal_async.assert_called_once()
        handle.succeed.assert_called_once()
        self.assertEqual(client.send_goal_async.call_count, 2)
        for call in client.send_goal_async.call_args_list:
            self.assertEqual(call.args[0].pose.pose, request.pose.pose)
            self.assertEqual(call.args[0].pose.header.frame_id, 'map')


if __name__=='__main__':unittest.main()
