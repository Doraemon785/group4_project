"""Integration contracts at the task/BT boundary, without simulator truth."""
from pathlib import Path
import unittest
from unittest.mock import Mock, patch
from threading import RLock
from types import SimpleNamespace
from nav2_msgs.action import NavigateToPose
from std_srvs.srv import Trigger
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
        self.node.pose = Mock(return_value=(np.zeros(2), 0.))
        self.node.active=True

    def tearDown(self):
        self.node.destroy_node();rclpy.shutdown()

    def test_ten_centimetres_is_not_a_new_navigation_goal(self):
        for distance in (.087, .10):
            self.node.navigate([distance, 0.], 0., 'advance')
        self.node.nav.send_goal_async.assert_not_called()
        self.node.navigate([.101, 0.], 0., 'advance')
        self.node.nav.send_goal_async.assert_called_once()

    def test_return_at_start_xy_still_submits_start_yaw(self):
        n = self.node
        n.return_tree = '/tmp/return_to_start.xml'
        n.navigate([0., 0.], 1.2, 'return')
        request = n.nav.send_goal_async.call_args.args[0]
        self.assertEqual(request.behavior_tree, n.return_tree)
        self.assertAlmostEqual(request.pose.pose.orientation.z, np.sin(.6))
        self.assertTrue(n.active)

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

    def test_trusted_start_is_saved_without_local_signature_or_wall(self):
        n = self.node
        n.active = False
        n.trust_start = True
        n.ready = Mock(return_value=True)
        n.pose = Mock(return_value=(np.array([.4, .6]), .2))
        result = n.start(Trigger.Request(), Trigger.Response())
        self.assertTrue(result.success)
        self.assertEqual(n.start_pose, [.4, .6, .2])
        self.assertIsNone(n.start_structure)
        self.assertIsNone(n.initial_wall)
        n.nav.send_goal_async.assert_not_called()

    def test_no_semantic_destination_waits_without_commanding_recovery(self):
        n = self.node
        n.uncertain(ValueError('no observed destination'))
        self.assertEqual(n.phase, 'waiting_geometry')
        n.control_pub.publish.assert_not_called()
        n.nav.send_goal_async.assert_not_called()

    def test_semantic_endpoint_independent_of_slam_free_disk(self):
        n = self.node
        n.grid = ObservedGrid(np.full_like(n.grid.grid, -1), .05, [-1., -1.])
        for kind in ('advance', 'corner', 'return'):
            n.navigate([2., 0.], 0., kind)
        self.assertEqual(n.nav.send_goal_async.call_count, 3)

    def test_station_goal_sends_without_slam_and_retains_target_on_abort(self):
        from runpy import run_path
        course = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/full_course_mission.py'))['CourseMission']
        n = self.node
        n.field = True
        n.check_aborted_start = course.check_aborted_start.__get__(n)
        n.handle_direct_endpoint = course.handle_direct_endpoint.__get__(n)
        n.planner_rejection_ns = 0
        n.course_stage = 'field_approach'
        n.pose = lambda: (np.zeros(2), 0.)
        n.start_blocked = course.start_blocked.__get__(n)
        n.direct_goal = course.direct_goal.__get__(n)
        n.pending_direct_goal = n.direct_future = n.direct_result = n.direct_handle = None
        n.nav.send_goal_async.return_value.done.return_value = False
        n.grid = None
        n.direct_goal([2., 0.], .1)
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
        n.costmap_stamp_ns = n.abort_check[2] + 1
        course.finish_abort_check(n)
        self.assertFalse(n.active)
        self.assertEqual(n.nav.send_goal_async.call_count, 1)
        np.testing.assert_allclose(n.direct_target, [nominal_request.pose.pose.position.x,
                                                    nominal_request.pose.pose.position.y])
        self.assertEqual(n.rejected_goals, [])

    def test_view_sends_nominal_goal_and_replaces_it_if_it_becomes_blocked(self):
        from runpy import run_path
        course = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/full_course_mission.py'))['CourseMission']
        n = self.node
        n.field = True
        n.handle_direct_endpoint = course.handle_direct_endpoint.__get__(n)
        n.course_stage = 'field_view'
        n.docking = {'inspection_distance': .62}
        goal = np.array([2., 1.])
        n.start_blocked = lambda: False
        n.direct_goal = course.direct_goal.__get__(n)
        n.reselect_direct_goal = course.reselect_direct_goal.__get__(n)
        n.direct_handle = n.direct_result = None
        n.center_costmap.costs = n.center_costmap.costs.astype(np.uint8)
        x, y = n.center_costmap.cells(goal)[0]
        n.center_costmap.costs[y, x] = 255
        n.grid = None
        n.direct_goal(goal, .1)
        np.testing.assert_allclose(n.direct_target, goal)
        handle = n.direct_future.result.return_value
        handle.get_result_async.return_value.done.return_value = False
        self.assertFalse(course.direct_done(n))
        handle.cancel_goal_async.assert_not_called()
        n.center_costmap.costs[y-1:y+2, x-1:x+2] = 254
        self.assertFalse(course.direct_done(n))
        self.assertFalse(course.direct_done(n))
        handle.cancel_goal_async.assert_called_once()
        handle.get_result_async.return_value.done.return_value = True
        handle.get_result_async.return_value.result.return_value.status = 5
        self.assertFalse(course.direct_done(n))
        self.assertFalse(course.direct_done(n))
        self.assertTrue(n.center_costmap.free(n.direct_target)[0])
        station = goal + .62 * np.array([np.cos(.1), np.sin(.1)])
        self.assertAlmostEqual(np.linalg.norm(n.direct_target - station), .62)
        self.assertFalse(np.array_equal(n.direct_target, goal))
        self.assertEqual(n.nav.send_goal_async.call_count, 2)
        handle.get_result_async.return_value.result.return_value.status = 4
        self.assertTrue(course.direct_done(n))
        self.assertIsNone(n.pending_direct_goal)

    def test_corner_commits_on_nav2_success_and_returns_directly_to_start(self):
        n = self.node
        n.pose = Mock(return_value=(np.array([1., 2.]), 1.57))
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
        self.assertFalse(n.active)
        self.assertEqual(n.corners, [])
        self.assertEqual(n.goal['kind'], 'corner')
        self.assertEqual(n.rejected_goals, [])

    def test_time_fault_preserves_action_and_goal_even_when_start_is_blocked(self):
        from std_msgs.msg import String
        n = self.node
        n.traffic = {'stop_required': False}
        n.navigate([2., 0.], .1, 'advance')
        goal = n.goal.copy()
        n.center_costmap.costs = n.center_costmap.costs.astype(np.uint8)
        n.center_costmap.costs[20, 20] = 254  # The measured start at (0, 0).
        handle = n.sending.result.return_value
        result = handle.get_result_async.return_value
        result.done.return_value = False
        n.on_controller_timing(String(data='odom pose: now-stamp=2.600000 s'))
        self.assertTrue(n.hold_for_controller_time())
        self.assertIn('2.600000', n.status_message())
        self.assertEqual(n.phase, 'timing_hold')
        self.assertEqual(n.goal, goal)
        self.assertEqual(n.rejected_goals, [])
        handle.cancel_goal_async.assert_not_called()
        n.on_controller_timing(String(data=''))
        self.assertFalse(n.hold_for_controller_time())
        n.step()
        self.assertIs(n.result, result)
        self.assertEqual(n.goal, goal)
        n.nav.send_goal_async.assert_called_once()

    def test_finished_success_during_hold_waits_for_tf_then_rechecks_endpoint(self):
        n = self.node
        n.navigate([2., 0.], .1, 'advance')
        n.controller_timing = 'stale odom'
        result = n.sending.result.return_value.get_result_async.return_value
        result.result.return_value.status = 4
        n.fresh_navigation_position = Mock(side_effect=[ValueError('stale'), np.array([1.99, 0.])])
        self.assertTrue(n.hold_for_controller_time())
        self.assertEqual(n.phase, 'timing_hold')
        self.assertFalse(n.hold_for_controller_time())
        self.assertIs(n.result, result)
        self.assertEqual(n.controller_timing, '')
        n.nav.send_goal_async.assert_called_once()

    def test_premature_success_resends_original_goal_after_tf_recovers(self):
        n = self.node
        n.navigate([2., 0.], .1, 'advance')
        original = n.goal.copy()
        n.controller_timing = 'stale odom'
        n.sending.result.return_value.get_result_async.return_value.result.return_value.status = 4
        n.fresh_navigation_position = Mock(return_value=np.array([1.5, 0.]))
        self.assertTrue(n.hold_for_controller_time())
        self.assertEqual(n.goal, original)
        self.assertEqual(n.nav.send_goal_async.call_count, 2)

    def test_unknown_and_off_grid_are_not_evidence_of_a_blocked_endpoint(self):
        n = self.node
        n.center_costmap.costs = n.center_costmap.costs.astype(np.uint8)
        for value in (0, 252, 253, 254, 255):
            n.center_costmap.costs[20, 60] = value
            self.assertEqual(n.endpoint_invalid([2., 0.]), value in (253, 254))
        self.assertFalse(n.endpoint_invalid([-100., 100.]))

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
