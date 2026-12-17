"""Only one velocity owner, with traffic and freshness interlocks in every mode."""
import math
from collections import deque
from copy import deepcopy
from itertools import product
import xml.etree.ElementTree as ET
import asyncio,json,time,unittest
from pathlib import Path
from runpy import run_path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, call, patch
import numpy as np
import rclpy
import yaml
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, Pose, Quaternion, TransformStamped, Twist
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from tf2_ros import TransformException
from tony_slam_arm.field_keepout import FieldKeepout, rasterize
from tony_slam_arm.geometry import CollisionModel, chassis_footprint
from tony_slam_traffic.footprint import swept_free
from tony_slam_traffic.topology_geometry import CenterCostmap, ObservedGrid
from tony_slam_traffic.gate import TrafficVelocityGate


class CourseGateTests(unittest.TestCase):
    def setUp(self):
        rclpy.init(args=['--ros-args','-p','course_control:=true'])
        self.node=TrafficVelocityGate();self.sent=[]
        self.node.publisher=SimpleNamespace(publish=self.sent.append)
        self.node.hold=False;self.refresh()

    def tearDown(self):
        self.node.destroy_node();rclpy.shutdown()

    def refresh(self):
        n=self.node;now=n.get_clock().now().nanoseconds/1e9;n.state_time=n.command_time=n.dock_time=now
        n.command=Twist();n.command.linear.x=.12;n.dock=Twist();n.dock.linear.x=.045

    def mode(self,mode):
        self.node.on_course(String(data=json.dumps({'mode':mode})));self.node.tick()
        return self.sent[-1].linear.x

    def test_switches_the_single_output_between_navigation_and_docking(self):
        self.assertEqual(self.mode('nav'),.12)
        self.node.dock.angular.z = -.013
        self.assertEqual(self.mode('dock'),.045)
        self.assertEqual(self.sent[-1].angular.z, -.013)
        self.assertEqual(self.mode('hold'),0.)

    def test_traffic_stop_overrides_both_motion_sources(self):
        self.node.hold=True
        self.assertEqual(self.mode('nav'),0.)
        self.assertEqual(self.mode('dock'),0.)

    def test_stale_heartbeat_or_docking_command_stops(self):
        self.mode('dock');self.node.course_time-=1.;self.node.tick()
        self.assertEqual(self.sent[-1].linear.x,0.)
        self.node.dock_time-=1.
        self.assertEqual(self.mode('dock'),0.)

    def test_bad_mode_and_malformed_payload_stop(self):
        for text in ['[]','null','{','{"mode":"unexpected"}']:
            self.node.on_course(String(data=text));self.node.tick()
            self.assertEqual(self.sent[-1].linear.x,0.)


class FieldDockingTests(unittest.TestCase):
    def test_course_initializes_gyro_and_retries_until_its_own_valid_bias(self):
        cls = self.mission()
        node = object.__new__(cls)
        node.gyro_bias, node.active, node.phase = None, False, 'idle'
        node.gyro_calibration_token = 'current'
        node.gyro_calibration_request = Mock()
        node.odom_time, node.speed = 9.9, .02
        node.gyro_steering_ready = Mock(return_value=True)
        node.get_logger = Mock()
        with patch.dict(cls.initialize_gyro.__globals__, ros_seconds=lambda _: 10.):
            node.initialize_gyro()
            node.gyro_calibration_request.publish.assert_not_called()
            node.speed = 0.
            self.assertFalse(node.ready())
            node.initialize_gyro()
            node.pick_turn_result(String(data=json.dumps(dict(kind='calibration', token='old', gyro_bias=1.))))
            self.assertIsNone(node.gyro_bias)
            node.initialize_gyro()
            requests = [json.loads(call.args[0].data) for call in node.gyro_calibration_request.publish.call_args_list]
            self.assertEqual(requests, [dict(kind='calibration', token='current')]*2)
            node.pick_turn_result(String(data=json.dumps(dict(kind='calibration', token='current', gyro_bias=0.))))
            self.assertEqual(node.gyro_bias, 0.)
            node.initialize_gyro()
            self.assertEqual(node.gyro_calibration_request.publish.call_count, 2)

    @staticmethod
    def mission():
        return run_path(str(Path(__file__).resolve().parents[1] /
                            'scripts/full_course_mission.py'))['CourseMission']

    def test_pick_final_pose_goes_to_arm_without_second_pose_gate(self):
        cls = self.mission()
        tf = TransformStamped()
        tf.transform.rotation.w = 1.
        target = {'position': [.34, .025, .08], 'yaw': 0.}
        node = SimpleNamespace(operation='pick', surveyed_field=True, station=None, station_handoff_complete=True,
            arm_state={}, stopped_on_odometry=Mock(return_value=True), field_target=Mock(return_value=('workpiece', target)),
            get_clock=Mock(), get_logger=Mock(), tf=Mock(), docking_error=Mock(return_value=(.006, 0., math.radians(2.1))),
            field_targets={}, target_pub=Mock(), arm_clients={'pick':Mock()}, station_pose_accepted=Mock(return_value=False))
        node.uses_local_pick_realign = cls.uses_local_pick_realign.__get__(node)
        node.get_clock.return_value.now.return_value.nanoseconds = 100
        node.tf.lookup_transform.return_value = tf
        self.assertTrue(cls.field_step(node, 'settle'))
        node.station_pose_accepted.assert_not_called()
        self.assertEqual(node.station, dict(frame='odom', stage='pick', stamp=100,
                                            objects={'workpiece':target}, local_pick_realign=True))

    def test_pick_unreachable_can_trigger_multiple_local_realigns(self):
        cls = self.mission()
        tf = TransformStamped()
        tf.transform.rotation.w = 1.
        node = SimpleNamespace(operation='pick', surveyed_field=True, station_handoff_complete=True, active=True,
            real=True, gyro_bias=0., gyro_steering_ready=lambda:True, tf=Mock(), get_logger=Mock(),
            station_turn_clear=Mock(return_value=True), field_target=Mock(return_value=('workpiece', {'position':[.34,.025,.08]})),
            stopped_on_odometry=lambda:True, transition=Mock(), arm_state={'error':'目标不可达'},
            course_stage='manipulate', finish_pick_realign=Mock(), fail=Mock())
        node.uses_local_pick_realign = cls.uses_local_pick_realign.__get__(node)
        node.tf.lookup_transform.return_value = tf
        node.transition.side_effect = lambda stage: setattr(node, 'course_stage', stage)
        tokens = set()
        for stamp in (100, 200, 300):
            node.station = {'stamp': stamp}
            self.assertTrue(cls.consume_pick_realign(node, stamp - 1))
            self.assertEqual(node.station['stamp'], stamp)
            self.assertTrue(cls.consume_pick_realign(node, stamp))
            self.assertEqual(node.course_stage, 'pick_realign')
            cls.pick_realign_step(node)
            req = node.pick_turn_request
            self.assertAlmostEqual(req['turn_deg'], math.degrees(math.atan2(.025, .34)))
            self.assertNotIn(req['token'], tokens)
            tokens.add(req['token'])
            cls.pick_turn_result(node, String(data=json.dumps({'token':req['token'], 'final_deg':req['turn_deg']})))
            self.assertIsNone(node.pick_turn_request)
        self.assertEqual(node.finish_pick_realign.call_count, 3)
        node.fail.assert_not_called()

    def test_pickup_view_sends_exact_pose_once_and_searches_only_after_stop(self):
        cls = self.mission()
        handle = Mock(accepted=True)
        result = handle.get_result_async.return_value
        result.done.side_effect = [False, False, True]
        result.result.return_value.status = 4
        nav = Mock()
        nav.send_goal_async.return_value.done.return_value = True
        nav.send_goal_async.return_value.result.return_value = handle
        node = SimpleNamespace(pickup_view=(-1.13, -5.50, 2.33), pickup_view_tree='pickup-view.xml', return_tree='return-to-start.xml',
                               nav=nav, direct_future=None, direct_result=None, goal_count=0,
                               pose=lambda: (None, 2.33+math.radians(5)), turn_retry_at=0.,
                               docking={'pickup_view_trim_tolerance_deg': 5.},
                               get_clock=Mock(), get_logger=Mock(), fail=Mock(),
                               transition=Mock(), stopped_on_odometry=Mock(side_effect=[False, True]),
                               begin_field_station=Mock(), pickup_detect_after=None)
        node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=10)
        node.get_clock.return_value.now.return_value.nanoseconds = 11_000_000_000
        self.assertEqual(cls.first_driving_stage(node), 'pickup_view_drive')
        for _ in range(3):
            cls.pickup_view_step(node, 'pickup_view_drive')
        nav.send_goal_async.assert_called_once()
        goal = nav.send_goal_async.call_args.args[0]
        self.assertEqual((goal.pose.header.frame_id, goal.pose.pose.position.x, goal.pose.pose.position.y),
                         ('map', -1.13, -5.50))
        self.assertAlmostEqual(2 * math.atan2(goal.pose.pose.orientation.z, goal.pose.pose.orientation.w), 2.33)
        self.assertEqual(goal.behavior_tree, 'pickup-view.xml')
        node.transition.assert_called_once_with('pickup_view_settle')
        cls.pickup_view_step(node, 'pickup_view_settle')
        self.assertIsNone(node.pickup_detect_after)
        node.begin_field_station.assert_not_called()
        cls.pickup_view_step(node, 'pickup_view_settle')
        self.assertEqual(node.pickup_detect_after, 11.)
        node.transition.assert_called_with('pickup_view_search')
        cls.pickup_view_step(node, 'pickup_view_search')
        node.begin_field_station.assert_called_once()
        node.fail.assert_not_called()

    def test_pickup_view_gyro_trim_rechecks_map_before_detection(self):
        cls = self.mission()
        node = SimpleNamespace(active=True, real=True, gyro_bias=0., turn_retry_at=0.,
            gyro_steering_ready=Mock(return_value=True), station_turn_clear=Mock(return_value=True),
            pickup_view=(-1.13, -5.50, 2.33), docking={'pickup_view_trim_tolerance_deg': 5.},
            tf=Mock(), pose=Mock(), get_clock=Mock(), get_logger=Mock(), transition=Mock(),
            stopped_on_odometry=Mock(return_value=True), course_stage='pickup_view_settle',
            pickup_detect_after=None, station_view_turn=None, fail=Mock())
        node.start_station_view_turn = cls.start_station_view_turn.__get__(node)
        node.get_clock.return_value.now.return_value.nanoseconds = 12_000_000_000
        tf = TransformStamped()
        tf.transform.rotation.w = 1.
        node.tf.lookup_transform.return_value = tf
        node.pose.return_value = (None, 2.33 + math.radians(30.5))
        node.gyro_steering_ready.return_value = False
        cls.pickup_view_step(node, node.course_stage)
        self.assertIsNone(node.station_view_turn)
        node.gyro_steering_ready.return_value = True
        node.station_turn_clear.return_value = False
        cls.pickup_view_step(node, node.course_stage)
        self.assertIsNone(node.station_view_turn)
        node.station_turn_clear.return_value = True
        cls.pickup_view_step(node, node.course_stage)
        first = node.station_view_turn['request']
        self.assertEqual((node.mode, first['kind']), ('dock','handoff_align'))
        self.assertAlmostEqual(first['turn_deg'], -30.5)
        self.assertAlmostEqual(node.station_view_turn['heading'], math.radians(-30.5))
        self.assertEqual(cls.pickup_camera_view(node, True)['gimbal_track'], False)
        cls.pick_turn_result(node, String(data=json.dumps(dict(token='stale', final_deg=-30.5))))
        self.assertIsNotNone(node.station_view_turn)
        cls.pick_turn_result(node, String(data=json.dumps(dict(token=first['token'], timed_out=True))))
        self.assertIsNone(node.station_view_turn)
        self.assertIsNone(node.still_since_ns)
        node.stopped_on_odometry.return_value = False
        cls.pickup_view_step(node, node.course_stage)
        self.assertIsNone(node.station_view_turn)
        self.assertIsNone(node.pickup_detect_after)
        # Across the +/-pi wrap the next shortest correction is +6 degrees.
        node.stopped_on_odometry.return_value = True
        node.pickup_view = (-1.13, -5.50, math.radians(-179))
        node.pose.return_value = (None, math.radians(175))
        cls.pickup_view_step(node, node.course_stage)
        second = node.station_view_turn['request']
        self.assertNotEqual(second['token'], first['token'])
        self.assertAlmostEqual(second['turn_deg'], 6.)
        node.transition.assert_not_called()
        cls.pick_turn_result(node, String(data=json.dumps(dict(token=second['token'], final_deg=6.))))
        node.pose.return_value = (None, math.radians(176))
        cls.pickup_view_step(node, node.course_stage)
        self.assertEqual(node.pickup_detect_after, 12.)
        self.assertEqual(node.mode, 'hold')
        node.transition.assert_called_once_with('pickup_view_search')
        node.fail.assert_not_called()

    def test_pre_stop_images_are_not_detected_by_either_pickup_camera(self):
        root = Path(__file__).resolve().parents[1] / 'scripts'
        header = Header(stamp=Time(sec=10))
        gimbal = run_path(str(root/'course_gimbal.py'))['CourseGimbal']
        g = SimpleNamespace(info=SimpleNamespace(k=np.eye(3).ravel()), place=False,
                            images=[SimpleNamespace(header=header)], pickup_detect_after=11.,
                            image_goal=np.zeros(2), detections={10.: object()}, samples=deque([object()]),
                            bridge=Mock())
        with patch.dict(gimbal.observe.__globals__, detect_pickup_tag=Mock()) as ns:
            gimbal.observe(g)
            ns['detect_pickup_tag'].assert_not_called()
        self.assertIsNone(g.image_goal)
        self.assertFalse(g.detections or g.samples)
        rgbd = run_path(str(root/'course_rgbd.py'))['RGBD']
        r = SimpleNamespace(rgb=SimpleNamespace(header=header), pickup_detect_after=11.)
        with patch.dict(rgbd.field_observations.__globals__, marker_pose=Mock()) as ns:
            rgbd.field_observations(r, SimpleNamespace(header=Header(stamp=Time(sec=12))),
                                    None, None, None, None, None)
            ns['marker_pose'].assert_not_called()

    def test_real_start_waits_for_its_own_moveit_stow_before_navigation(self):
        mission = self.mission()
        node = object.__new__(mission)
        node.yaw_pid = Mock()
        node.mission_timer = Mock()
        node.clear_workstations()
        node.clear_navigation_run()
        node.real = node.field = node.trust_start = True
        node.ready = Mock(return_value=True)
        node.pose = Mock(return_value=(np.zeros(2), 0.))
        node.refresh_boundary_observations = node.associate_start_wall = Mock()
        node.get_logger = node.get_clock = Mock()
        node.get_clock().now().nanoseconds = 0
        node.phase = 'idle'
        node.begin_field_station = Mock()
        client = Mock()
        node.gimbal_home_client = Mock()
        node.arm_clients = {'stow': client}
        node.arm_state = {'phase': 'stowed', 'stow_id': 'previous', 'busy': False}
        self.assertTrue(node.start(None, Trigger.Response()).success)
        self.assertEqual((node.mode, node.course_stage), ('hold', 'startup_home'))
        node.step()
        client.call_async.assert_not_called()
        node.gimbal_home_client.call_async.return_value.result.return_value = Trigger.Response(success=True)
        node.step()
        self.assertEqual((node.mode, node.course_stage), ('hold', 'startup_stow'))
        client.service_is_ready.return_value = False
        node.step()
        client.call_async.assert_not_called()
        client.service_is_ready.return_value = True
        node.step()
        response = client.call_async.return_value
        response.done.return_value = True
        response.result.return_value = Trigger.Response(success=True, message='new')
        node.step()
        self.assertEqual(node.course_stage, 'startup_stow')
        node.arm_state.update(stow_id='new', phase='stowing', busy=True)
        node.step()
        self.assertEqual(node.course_stage, 'startup_stow')
        node.arm_state.update(phase='stowed', busy=False)
        node.step()
        self.assertEqual(node.course_stage, 'outer')
        client.call_async.assert_called_once()
        node.begin_field_station.assert_not_called()

    def test_navigation_failure_does_not_stop_manual_arm(self):
        node = object.__new__(self.mission())
        node.yaw_pid = node.mission_timer = Mock()
        node.clear_workstations()
        node.active = True
        node.cancel_owned_goal = node.get_logger = Mock()
        node.arm_state = {'phase': 'stowing', 'busy': True}
        node.cancel_arm_goal = Mock()
        node.arm_clients = {'cancel': Mock()}
        node.fail('navigation error')
        self.assertEqual((node.phase, node.active, node.mode), ('failed', False, 'hold'))
        node.cancel_arm_goal.call_async.assert_not_called()
        node.arm_clients['cancel'].call_async.assert_not_called()
        self.assertEqual(node.arm_state['phase'], 'stowing')

    def test_rejected_startup_stow_keeps_navigation_held(self):
        mission = self.mission()
        node = object.__new__(mission)
        node.yaw_pid = Mock()
        node.mission_timer = Mock()
        node.clear_workstations()
        node.active = True
        node.course_stage = 'startup_stow'
        node.arm_clients = {'stow': Mock(), 'cancel': Mock()}
        node.arm_state = {'phase': 'ready'}
        node.arm_future = Mock()
        node.arm_future.result.return_value = Trigger.Response(success=False, message='Arm busy')
        node.cancel_owned_goal = node.get_logger = Mock()
        node.step()
        self.assertEqual((node.mode, node.phase, node.active), ('hold', 'failed', False))
        self.assertIn('Arm busy', node.message)

    def test_real_reset_stops_active_task_even_with_stale_odom_and_recorded_payload(self):
        mission = self.mission()
        node = object.__new__(mission)
        node.clear_navigation_run()
        node.yaw_pid = Mock()
        node.mission_timer = Mock()
        node.clear_workstations()
        node.field, node.phase, node.run_id = True, 'canceled', 'previous'
        node.start_pose, node.goal, node.corners = [1, 2, 3], {'x': 4}, ['first']
        node.completed, node.field_targets = ['pick'], {'workpiece': {}}
        node.grid, node.center_costmap, node.local_grid, node.tf = (object() for _ in range(4))
        live = (node.grid, node.center_costmap, node.local_grid, node.tf)
        node.get_clock = Mock(return_value=SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**9)))
        node.speed, node.odom_time = 0., 1.
        node.arm_state = {'ready': True, 'busy': False}
        node.heartbeat, node.publish = Mock(), Mock()

        node.active = True
        node.speed, node.odom_time = .12, 0.
        node.arm_state.update(ready=False, busy=True, payload_offset=.01)
        node.sending = Mock()
        node.stop_children, node.cancel_owned_goal = Mock(), Mock()
        self.assertTrue(node.prepare_reset(None, Trigger.Response()).success)
        self.assertFalse(node.active)
        node.stop_children.assert_called_once()
        node.cancel_owned_goal.assert_called_once()
        self.assertEqual((node.phase, node.mode, node.run_id), ('resetting', 'hold', 'previous'))
        self.assertFalse(node.start(None, Trigger.Response()).success)
        # The manager will replace the process, rather than partially clearing it.
        self.assertEqual((node.grid, node.center_costmap, node.local_grid, node.tf), live)
        node.heartbeat.assert_called_once()
        node.publish.assert_called_once()

    def test_place_uses_this_pick_radius_from_either_side_of_round_pedestal(self):
        error = self.mission().docking_error
        node = SimpleNamespace(operation='place', arm_state={})
        for radius in (.30, .35):
            node.arm_state['pick_record'] = {'distance': radius}
            for bearing in (0., 1.2, -2.4):
                actual = .34
                target = {'position': [actual * math.cos(bearing), actual * math.sin(bearing), .056]}
                radial, _, yaw = error(node, target, np.eye(4))
                self.assertAlmostEqual(radial, actual - radius)
                self.assertAlmostEqual(yaw, bearing)
        node.arm_state.clear()
        with self.assertRaises(ValueError):
            error(node, target, np.eye(4))

    def test_place_lookahead_uses_live_center_and_preserves_final_bearing(self):
        steer = self.mission().placement_steering_error
        node = SimpleNamespace(docking={'place_lookahead': .10},
                               cfg={'docking_tolerance': .008}, place_axis_odom=None)
        self.assertAlmostEqual(steer(node, {'position': [.6, 0.]}, np.eye(4), .3, 0.), 0.)
        for lateral in (-.02, .02):
            with self.subTest(lateral=lateral):
                target = {'position': [.6, lateral]}
                bearing = math.atan2(lateral, .6)
                self.assertAlmostEqual(steer(node, target, np.eye(4), .3, bearing),
                                       math.atan2(lateral, .10))
                self.assertAlmostEqual(steer(node, target, np.eye(4), .004, bearing), bearing)
                self.assertAlmostEqual(steer(node, target, np.eye(4), -.02, bearing), bearing)

    def test_place_marker_uses_current_record_and_expires_after_release(self):
        mission = self.mission()
        node = object.__new__(mission)
        node.field, node.start_pose = True, (0., 0.)
        node.field_targets, node.docking = {}, {}
        node.field_normal, node.operation, node.course_stage = 0., 'place', 'manipulate'
        node.field_target = Mock(return_value=('bowl', {'position': [0., 0., .056]}))
        identity = TransformStamped()
        identity.transform.rotation.w = 1.
        node.tf, node.field_marks = Mock(), Mock()
        node.tf.lookup_transform.return_value = identity
        with patch.object(mission.__base__, 'publish'):
            for radius in (.31, .33, None):
                node.arm_state = {'pick_record': {'distance': radius} if radius else None}
                node.publish()
                markers = node.field_marks.publish.call_args.args[0].markers
                if radius is None:
                    self.assertEqual(markers, [])
                else:
                    point = markers[0].pose.position
                    self.assertAlmostEqual(math.hypot(point.x, point.y), radius)

    def test_outer_navigation_before_station_detection_needs_no_camera_messages(self):
        route = Path(__file__).resolve().parents[1] / 'config/field_topological_route.yaml'
        rclpy.init(args=['--ros-args', '-p', f'route_file:={route}'])
        self.addCleanup(rclpy.shutdown)
        node = self.mission()()
        self.addCleanup(node.destroy_node)
        node.grid = Mock()
        node.map_received = node.get_clock().now().nanoseconds/1e9 - 30.
        node.nav_active = True
        node.traffic = {'stop_required': False, 'vision_fault': True}
        with patch.object(node.nav, 'server_is_ready', return_value=True):
            self.assertFalse(node.ready())
            node.travel_clearance = .30  # measured footprint available before any camera observation
            self.assertFalse(node.ready())
            node.center_costmap = Mock()
            self.assertTrue(node.ready())
            self.assertFalse(node.begin_field_station())
            node.nav_active = False
            self.assertFalse(node.ready())

    def test_fixed_map_course_uses_ordered_landmarks_and_awaits_station(self):
        root = Path(__file__).resolve().parents[1]
        rclpy.init(args=['--ros-args', '-p', f'route_file:={root}/config/field_topological_route.yaml',
                         '-p', f'landmarks_file:={root}/maps/real_field_landmarks.yaml',
                         '-p', 'return_behavior_tree:=return_to_start.xml'])
        self.addCleanup(rclpy.shutdown)
        node = self.mission()()
        self.addCleanup(node.destroy_node)
        node.pickup_view = None  # Check ordered corner routing without an annotated view pose.
        position = np.array([.1, -5.])
        node.pose = Mock(return_value=(position, 2.9))
        node.grid = Mock()
        node.travel_clearance = .2
        node.arm_time = node.get_clock().now().nanoseconds / 1e9
        node.map_received = 0.
        node.center_costmap = CenterCostmap(np.zeros((140, 140)), .1, [-5., -10.])
        node.nav_active, node.nav, node.tf = True, Mock(), Mock()
        node.traffic = {'stop_required': False}
        node.tf.can_transform.return_value = False
        self.assertFalse(node.ready())
        node.tf.can_transform.return_value = True
        self.assertTrue(node.start(None, Trigger.Response()).success)
        self.assertEqual(node.start_pose, [.1, -5., 2.9])
        node.grid.nearest_right_wall.assert_not_called()
        node.grid.supplement_scan.assert_not_called()

        # No pick observation yet: still send the fixed NW approach, even on an old latched map.
        node.gimbal_home_client = Mock()
        node.gimbal_home_client.call_async.return_value.result.return_value = Trigger.Response(success=True)
        node.step()
        node.step()
        node.step()
        for step, event in zip(node.route['transitions'], ('pick', None, 'place')):
            name = step['id']
            x, y, heading = node.fixed_corners[name]
            if name == 'southwest_corner':
                heading = node.fixed_corners['northwest_corner'][2]
            self.assertEqual(node.goal, dict(x=x, y=y, yaw=heading, kind='corner'))
            node.sending = None
            goal, node.goal = node.goal, None
            if event:
                node.finish_semantic_goal(goal)
                node.navigate_mapped_corner()
                self.assertIsNone(node.goal)
                self.assertEqual(node.mode, 'hold')
                self.assertEqual(node.waiting_corner_station, event)
                node.completed.append(event)
                node.navigate_mapped_corner()
                self.assertEqual(node.goal, goal)
                node.goal = node.sending = None
            node.finish_semantic_goal(goal)
            self.assertEqual(node.corners[-1], dict(id=name, pose=[x, y, heading]))
            if name == 'southwest_corner':
                self.assertTrue(node.place_turn_pending())
                self.assertIsNone(node.expected_station())
                node.station_view_turned.add('place')
                self.assertEqual(node.expected_station(), 'place')
                node.waiting_corner_station = None
            node.step()
        self.assertEqual(node.goal, dict(kind='return', x=.1, y=-5., yaw=2.9))
        node.grid.boundary.assert_not_called()
        node.grid.mapped_outer_corners.assert_not_called()

    def test_pick_dock_changes_ros_timer_until_settle(self):
        route = Path(__file__).resolve().parents[1] / 'config/field_topological_route.yaml'
        rclpy.init(args=['--ros-args', '-p', f'route_file:={route}'])
        self.addCleanup(rclpy.shutdown)
        node = self.mission()()
        self.addCleanup(node.destroy_node)
        self.assertEqual(node.docking['pick_lookahead'], .10)
        self.assertEqual(node.docking['place_lookahead'], .10)
        self.assertEqual(node.docking['pick_straight_distance'], .05)
        node.operation = 'pick'
        node.transition('dock')
        self.assertEqual(node.mission_timer.timer_period_ns, 150_000_000)
        node.transition('settle')
        self.assertEqual(node.mission_timer.timer_period_ns, 250_000_000)
        node.operation = 'place'
        node.transition('dock')
        self.assertEqual(node.mission_timer.timer_period_ns, 250_000_000)

    def test_pick_tag_starts_without_square_and_pick_square_is_not_reused_for_place(self):
        route = Path(__file__).resolve().parents[1] / 'config/field_topological_route.yaml'
        rclpy.init(args=['--ros-args', '-p', f'route_file:={route}'])
        self.addCleanup(rclpy.shutdown)
        node = self.mission()()
        self.addCleanup(node.destroy_node)
        node.active = True
        node.tf.lookup_transform = Mock(return_value=TransformStamped())
        node.pose = lambda: (np.zeros(2), 0.)
        pick = {'position':[.8,.1,0.]}
        def observe(tapes, stamp=1., **objects):
            node.observed(String(data=json.dumps(dict(frame='odom', stamp=stamp,
                observing_base=[0.,0.], objects=dict(tapes=tapes, **objects)))))
        def select_face(kind, target):
            node.operation = kind
            return True
        node.select_field_face = Mock(side_effect=select_face)
        node.keepout.update = Mock()
        node.direct_goal = Mock()
        observe([], bowl=dict(position=[.8,.1,.056], radius=.0775))
        self.assertFalse(node.begin_field_station())
        piece = dict(position=[.8,.1,.08], yaw=0.)
        node.tag_observed(String(data=json.dumps(dict(frame='odom', stamp=2., workpiece=piece))))
        self.assertTrue(node.begin_field_station())
        self.assertEqual((node.operation, node.course_stage), ('pick', 'drain_navigation'))
        node.select_field_face.assert_called_once_with('pick', piece)
        self.assertIsNone(node.field_inspection)
        self.assertEqual(node.field_target()[1], piece)
        node.completed = ['pick']
        node.corners = [{}, {}]
        node.transition('outer')
        observe([pick])
        self.assertFalse(node.begin_field_station())
        place = {'position':[.5,-.3,0.]}
        observe([pick, place])
        self.assertTrue(node.begin_field_station())
        self.assertEqual(node.operation, 'place')
        self.assertIsNone(node.field_target()[1])
        node.keepout.update = Mock()
        bowl = dict(position=[.53,-.3,.056], radius=.0775)
        observe([], stamp=3., bowl=bowl)
        measured = node.field_target()[1]
        np.testing.assert_allclose(measured['position'], [.5, -.3, .056])
        node.keepout.update.assert_called_with(measured, 3., 'place', node.grid)
        from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
        from std_msgs.msg import Header
        header = Header(frame_id='odom')
        header.stamp.sec = 4
        transform = TransformStamped()
        transform.transform.rotation.w = 1.
        node.tf.lookup_transform.return_value = transform
        cloud = create_cloud_xyz32(header, [[.62,-.3,.01]]*25 + [[.53,-.3,.066]]*25)
        node.place_surface(cloud)
        np.testing.assert_allclose(node.field_target()[1]['position'], [.5,-.3,.066])
        node.keepout.update.assert_called_with(node.field_target()[1], 4., 'place', node.grid)
        node.transition('outer')
        self.assertTrue(node.begin_field_station())
        self.assertIsNone(node.field_inspection)
        node.field_dock = Mock()
        node.speed = 0.
        node.odom_time = node.get_clock().now().nanoseconds / 1e9
        node.arm_time = node.odom_time
        node.traffic = {'stop_required': False}
        node.step()
        self.assertEqual(node.course_stage, 'dock')
        node.field_dock.assert_called_once()
        node.direct_goal.assert_not_called()
        node.place_surface(create_cloud_xyz32(header, [[.62,-.3,.01]]*25))
        np.testing.assert_allclose(node.field_target()[1]['position'], [.5,-.3,.066])

    def test_course_yaw_pid_integrates_and_damps_measured_turn(self):
        pid = self.mission().field_dock.__globals__['YawPID']([.8, .3, .1])
        self.assertAlmostEqual(pid.command(.1, .2, 10., .2), .06)
        self.assertAlmostEqual(pid.command(.1, .2, 11., .2), .09)
        pid.reset()
        self.assertAlmostEqual(pid.command(.1, .2, 20., .2), .06)

    def insertion_node(self, pose, *, real=False):
        node = SimpleNamespace(tf=Mock(), insert_done=Mock(), finished_insert=None, arm_state={},
                               real=real, gyro_bias=.012, gyro_time=None, insert_heading=None,
                               MISSION_PERIOD=.25, set_mission_period=Mock(),
                               measured_yaw_rate=0., odom_time=1., get_clock=Mock(),
                               local_grid=Mock(), speed=.02, grasp_tcp_offset=.01, gimbal_observation_timeout=.4,
                               docking={'insert_speed': .02, 'insert_yaw_limit': .10, 'insert_deadband_deg': .2})
        node.get_clock.return_value.now.return_value.nanoseconds = 1_000_000_000
        node.tf.lookup_transform.return_value = pose
        node.gyro_steering_ready = self.mission().gyro_steering_ready.__get__(node)
        return node

    def test_forward_insert_holds_correction_until_new_gyro_sample(self):
        cls = self.mission()
        pose = TransformStamped()
        pose.transform.rotation.w = 1.
        node = self.insertion_node(pose, real=True)
        request = dict(goal=[.07, 0.], axis=[1., 0.], token='pick')
        def sample(nanos, rate):
            msg = Imu()
            msg.header.stamp.nanosec = nanos
            msg.angular_velocity.z = rate + node.gyro_bias
            cls.observe_gyro(node, msg)
        with patch.dict(cls.insert_with_base.__globals__, swept_free=Mock(return_value=True)):
            cls.insert_with_base(node, request)
            self.assertEqual(node.mode, 'hold')
            sample(1, 0.)
            cls.insert_with_base(node, request)
            self.assertEqual(node.dock_command.linear.x, 0.)
            sample(10_000_000, 0.)
            cls.insert_with_base(node, request)
            self.assertEqual(node.dock_command.angular.z, 0.)
            sample(110_000_000, .2)
            sample(210_000_000, 0.)
            cls.insert_with_base(node, request)
            self.assertAlmostEqual(node.dock_command.angular.z, -.02)
            self.assertEqual(node.dock_command.linear.x, .02)
            previous = node.dock_command
            for nanos in [50_000_000, 250_000_000, 650_000_000]:
                node.get_clock.return_value.now.return_value.nanoseconds = 1_000_000_000 + nanos
                node.odom_time = 1. + nanos * 1.e-9
                cls.insert_with_base(node, request)
                self.assertEqual(node.mode, 'dock')
                self.assertEqual(node.dock_command, previous)
                self.assertEqual(node.insert_heading.pid.integral, 0.)
            sample(210_000_000, -1.)  # Duplicate stamp must not change the command.
            sample(220_000_000, math.nan)
            cls.insert_with_base(node, request)
            self.assertEqual(node.dock_command, previous)
            sample(260_000_000, .1)
            cls.insert_with_base(node, request)
            self.assertAlmostEqual(node.dock_command.angular.z, -.0225 - .051*.1)
            # Each move gets a fresh integration origin, including placement.
            request['token'] = 'place'
            cls.insert_with_base(node, request)
            self.assertEqual(node.mode, 'hold')
            sample(310_000_000, -1.)
            sample(410_000_000, -1.)
            cls.insert_with_base(node, request)
            self.assertAlmostEqual(node.dock_command.angular.z, .10)
            sample(400_000_000, 0.)  # Out-of-order IMU.
            cls.insert_with_base(node, request)
            self.assertEqual(node.mode, 'dock')
            self.assertAlmostEqual(node.dock_command.angular.z, .10)
            # Re-anchor to the current pose after a gap, not the missing rates.
            pose.transform.rotation.z = math.sin(.015)
            pose.transform.rotation.w = math.cos(.015)
            sample(910_000_000, 0.)
            cls.insert_with_base(node, request)
            self.assertAlmostEqual(node.dock_command.angular.z, -.03)
            node.gyro_time = None
            pose.transform.translation.x = .063
            cls.insert_with_base(node, request)
            self.assertEqual(node.mode, 'dock')
            self.assertAlmostEqual(node.dock_command.angular.z, -.03)
            self.assertAlmostEqual(node.dock_command.linear.x, .007)
            pose.transform.translation.x = .071
            cls.insert_with_base(node, request)
            self.assertEqual(node.dock_command, Twist())
            node.insert_done.publish.assert_not_called()

    def test_place_insert_deadband_and_distance_feedback_timeout(self):
        cls = self.mission()
        pose = TransformStamped()
        pose.transform.rotation.w = 1.
        node = self.insertion_node(pose, real=True)
        angle = math.radians(.01)
        request = dict(goal=[.05, 0.], axis=[math.cos(angle), math.sin(angle)], token='pick')
        msg = Imu()
        msg.angular_velocity.z = node.gyro_bias
        with patch.dict(cls.insert_with_base.__globals__, swept_free=Mock(return_value=True)):
            for stamp in (1, 50_000_000):
                msg.header.stamp.nanosec = stamp
                cls.observe_gyro(node, msg)
                cls.insert_with_base(node, request)
            self.assertEqual(node.dock_command.angular.z, 0.)
            node.get_clock.return_value.now.return_value.nanoseconds = 1_510_000_000
            cls.insert_with_base(node, request)
            self.assertEqual(node.dock_command, Twist())
            self.assertIsNone(node.insert_heading)
            node.odom_time = 1.51
            cls.insert_with_base(node, request)
            self.assertEqual(node.mode, 'hold')
            node.insert_done.publish.assert_not_called()

    @staticmethod
    def jaw_frame(stamp, angle, yaw=0., lateral=0., gap=.05, source='rgbd'):
        axis = np.array([math.cos(yaw), math.sin(yaw), 0.])
        side = np.array([-axis[1], axis[0], 0.])
        jaw = np.array([.32, .01, .1])
        tcp = jaw - .01 * axis
        center = jaw + gap*(axis + math.tan(math.radians(angle))*side)
        fingers = []
        for name, sign in [('left', 1.), ('right', -1.)]:
            frame = np.eye(4)
            frame[:3, 3] = tcp + .02 * sign * side
            point = jaw + (.02 * sign + lateral) * side
            fingers.append(dict(link=f'px100/{name}_finger_link', transform=frame.tolist(),
                                points=[point.tolist()]))
        return String(data=json.dumps(dict(frame='base_link', stamp=stamp, finger_source=source,
                                           center=center.tolist(), fingers=fingers,
                                           tcp_origin=tcp.tolist(), tcp_axis=axis.tolist())))

    def test_pick_insert_centres_stem_during_forward_motion(self):
        cls = self.mission()
        pose = TransformStamped()
        pose.transform.rotation.w = 1.
        node = self.insertion_node(pose, real=True)
        node.arm_state = {'phase': 'base_insert'}
        node.local_grid = None
        request = dict(goal=[.05, 0.], axis=[1., 0.], token='pick')
        def tick(stamp, angle, **kw):
            node.get_clock.return_value.now.return_value.nanoseconds = int((stamp+.005)*1.e9)
            cls.insert_observation(node, self.jaw_frame(stamp, angle, yaw=.20, **kw))
            cls.insert_with_base(node, request)
            return node.dock_command.angular.z
        with patch.dict(cls.insert_with_base.__globals__, swept_free=Mock(return_value=True)):
            cls.insert_with_base(node, request)
            self.assertEqual(node.mode, 'hold')
            tick(1.01, 1., source='tf')
            self.assertEqual(node.mode, 'hold')
            # A rotated waist can be aligned even with a nonzero body-frame Y offset.
            for angle, stamp in [(.2, 1.02), (-.2, 1.04), (0., 1.06)]:
                self.assertEqual(tick(stamp, angle), 0.)
                self.assertEqual(node.dock_command.linear.x, .02)
            left = tick(1.08, .21)
            self.assertGreater(left, 0.)
            self.assertEqual(node.dock_command.linear.x, .02)
            self.assertAlmostEqual(math.degrees(node.insert_heading.bearing), .21)
            self.assertEqual(tick(1.08, -2.), left)
            self.assertTrue(node.insert_heading.holding)
            self.assertLess(tick(1.12, -1.), 0.)
            self.assertEqual(node.dock_command.linear.x, .02)
            self.assertEqual(tick(1.15, 0.), 0.)
            self.assertEqual(node.insert_heading.pid.integral, 0.)
            self.assertLess(tick(1.20, 0., lateral=.003), 0.)
            # A millimetre of lateral error near closure must not cause a large spin.
            near = tick(1.25, 45., gap=.001)
            self.assertGreater(near, 0.)
            self.assertLess(near, .005)
            self.assertEqual(tick(1.30, 5., gap=-.001), 0.)
            request['token'] = 'next'
            cls.insert_with_base(node, request)
            self.assertEqual(node.dock_command, Twist())
            cls.insert_observation(node, self.jaw_frame(1.30, 5.))
            cls.insert_with_base(node, request)
            self.assertEqual(node.mode, 'hold')

    def test_place_insert_steers_without_costmap_and_requires_fresh_stop(self):
        advance = self.mission().insert_with_base
        pose = TransformStamped()
        pose.transform.rotation.w = 1.
        node = self.insertion_node(pose)
        node.fail = Mock()
        request = dict(goal=[.04, .002], axis=[math.cos(.05), math.sin(.05)], token='place')
        node.arm_state = {'phase': 'place_insert'}
        sweep = Mock(return_value=False)
        with patch.dict(advance.__globals__, swept_free=sweep):
            advance(node, request)
            sweep.assert_not_called()
            node.fail.assert_not_called()
            self.assertGreater(node.dock_command.angular.z, 0.)
            self.assertGreater(node.dock_command.linear.x, 0.)
            node.speed = node.odom_time = 0.
            pose.transform.translation.x = .05
            advance(node, request)
            node.insert_done.publish.assert_not_called()

    def test_base_insertion_finishes_once_at_fixed_odom_endpoint(self):
        advance = self.mission().insert_with_base
        pose = TransformStamped()
        pose.transform.rotation.w = 1.
        node = self.insertion_node(pose)
        request = dict(goal=[.04, 0.], axis=[1., 0.], token='pick1')
        with patch.dict(advance.__globals__, swept_free=Mock(return_value=True)):
            advance(node, request)
            self.assertEqual((node.mode, node.dock_command.linear.x), ('dock', .02))
            node.set_mission_period.assert_called_with(.05)
            pose.transform.translation.x = .041
            advance(node, request)
            node.set_mission_period.assert_called_with(.25)
            self.assertEqual((node.mode, node.dock_command.linear.x), ('hold', 0.))
            node.insert_done.publish.assert_not_called()
            pose.transform.translation.x = .039
            node.speed = 0.
            advance(node, request)
            self.assertEqual(node.insert_done.publish.call_args.args[0].data, 'pick1')
            self.assertEqual(node.dock_command.linear.x, 0.)

    def test_bowl_updates_until_place_docking_finishes(self):
        node = Mock(operation='place', course_stage='dock', bowl_stamp=9.)
        node.field_targets = {'bowl': {'position': [.31, .02, .054]}}
        bowl = {'position': [.32, .03, .059]}
        update = self.mission().update_bowl
        update(node, bowl, 10.)
        for stage in ('settle', 'manipulate'):
            node.course_stage = stage
            update(node, {'position':[.31, .02, .052]}, 11.)
        self.assertEqual(node.field_targets['bowl'], bowl)
        self.assertEqual(node.bowl_stamp, 10.)
        node.target_pub.publish.assert_not_called()

    def test_reverse_replays_each_joint_sample_with_reversed_timing(self):
        from builtin_interfaces.msg import Duration
        from moveit_msgs.msg import RobotTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint
        reverse = run_path(str(Path(__file__).resolve().parents[1] /
                               'scripts/course_manipulation.py'))['reverse_arm_trajectory']
        path = RobotTrajectory()
        path.joint_trajectory.joint_names = ['waist', 'elbow']
        path.joint_trajectory.header.stamp.sec = 80
        for i, stamp in enumerate((Duration(), Duration(nanosec=400000000), Duration(sec=2))):
            path.joint_trajectory.points.append(JointTrajectoryPoint(
                positions=[float(i), -float(i)], velocities=[.1, -.3],
                accelerations=[.4, -.2], time_from_start=stamp))
        replay = reverse(path).joint_trajectory
        self.assertEqual(replay.joint_names, path.joint_trajectory.joint_names)
        self.assertEqual(replay.header.stamp.sec, 0)
        self.assertEqual([p.time_from_start for p in replay.points],
                         [Duration(), Duration(sec=1, nanosec=600000000), Duration(sec=2)])
        for sample, original in zip(replay.points, reversed(path.joint_trajectory.points)):
            self.assertEqual(list(sample.positions), list(original.positions))
            self.assertEqual(list(sample.velocities), [-.1, .3])
            self.assertEqual(list(sample.accelerations), [.4, -.2])
        self.assertEqual(path.joint_trajectory.points[0].positions[0], 0.)

    def test_retreat_still_requires_clear_costmap(self):
        advance = self.mission().insert_with_base
        pose = TransformStamped()
        pose.transform.rotation.w = 1.
        request = dict(goal=[-.05, 0.], axis=[1., 0.], direction=-1, token='reverse')
        for phase in ('release_retreat', 'pregrasp_retreat'):
            node = self.insertion_node(pose)
            node.arm_state = {'phase': phase}
            node.footprint = Mock()
            node.fail = Mock()
            with patch.dict(advance.__globals__, swept_free=Mock(return_value=False)):
                advance(node, request)
                node.fail.assert_called_once()
                self.assertEqual(node.dock_command, Twist())
                node.local_grid = None
                advance(node, request)
                self.assertEqual(node.dock_command, Twist())

    def test_release_retreat_uses_signed_sweep_and_stopped_ack(self):
        advance = self.mission().insert_with_base
        pose = TransformStamped()
        pose.transform.rotation.w = 1.
        node = self.insertion_node(pose)
        request = dict(goal=[-.15, 0.], axis=[1., 0.], direction=-1, token='release')
        with patch.dict(advance.__globals__, swept_free=Mock(return_value=True)) as env:
            advance(node, request)
            self.assertEqual(node.dock_command.linear.x, -.02)
            self.assertEqual(node.dock_command.angular.z, 0.)
            self.assertEqual(env['swept_free'].call_args.kwargs['travel'], -.15)
            pose.transform.translation.x = -.151
            advance(node, request)
            node.insert_done.publish.assert_not_called()
            node.speed = 0.
            advance(node, request)
            self.assertEqual(node.insert_done.publish.call_args.args[0].data, 'release')

    def test_dock_uses_latest_map_regardless_of_age_and_checks_obstacles(self):
        tf = TransformStamped()
        tf.transform.rotation.w = 1.
        node = SimpleNamespace(local_grid=None, tf=Mock(),
                               footprint=np.array([[-.1,-.1],[.1,-.1],[.1,.1],[-.1,.1]]))
        node.tf.lookup_transform.return_value = tf
        safe = self.mission().dock_safe
        self.assertFalse(safe(node, Twist()))
        grid = np.zeros((40,40), dtype=int)
        node.local_grid = ObservedGrid(grid, .05, [-1.,-1.], 0.)
        self.assertTrue(safe(node, Twist()))
        grid[20,20] = 100
        node.local_grid = ObservedGrid(grid, .05, [-1.,-1.], 0.)
        self.assertFalse(safe(node, Twist()))

    def test_first_dock_after_tag_inspection_starts_without_realigning(self):
        route = Path(__file__).resolve().parents[1] / 'config/field_topological_route.yaml'
        rclpy.init(args=['--ros-args', '-p', f'route_file:={route}'])
        self.addCleanup(rclpy.shutdown)
        node = self.mission()()
        self.addCleanup(node.destroy_node)
        node.operation = 'pick'
        node.field_targets['workpiece'] = {'yaw': 0.}
        node.select_field_face = Mock(return_value=True)
        node.field_face = 0
        tf = TransformStamped()
        tf.transform.rotation.w = 1.
        node.tf.lookup_transform = Mock(return_value=tf)
        node.docking_error = Mock(return_value=(.08, 0., 0.))
        node.dock_safe = Mock(return_value=True)
        node.field_step('field_identify')
        self.assertEqual(node.course_stage,'dock')
        self.assertFalse(node.field_realign)
        self.assertGreater(node.dock_command.linear.x, 0.)

    def test_no_observation_keeps_docking_pending(self):
        mission = SimpleNamespace(operation='pick', field_target=lambda: ('workpiece', None))
        mission.yaw_pid = self.mission().field_dock.__globals__['YawPID']([.8,.3,.1])
        mission.measured_yaw_rate = 0.
        self.mission().field_dock(mission)
        self.assertEqual(mission.dock_command, Twist())
        self.assertEqual(mission.mode, 'dock')

    def test_pick_stops_at_parking_plane_without_switching_heading(self):
        tf = TransformStamped()
        tf.transform.rotation.w = 1.
        mission = SimpleNamespace(operation='pick', field_target=lambda: ('workpiece', {'yaw':0.}),
                                  cfg={'docking_tolerance':.008},pick_side_room=.018,field_face=0,pick_straight=False,fail=Mock(),
                                  pick_turn_done=False,
                                  get_logger=Mock(),get_clock=Mock(),tag_stamp=42,
                                  tf=Mock(),
                                  docking={'pick_distance':.344,'pick_lookahead':.05,'pick_straight_distance':.05,'pick_max_speed':.035,'position_tolerance':.05},
                                  field_realign=False, align_point=None, dock_safe=lambda cmd:True,
                                  transition=Mock())
        mission.tf.lookup_transform.return_value = tf
        mission.yaw_pid = self.mission().field_dock.__globals__['YawPID']([.8,.3,.1])
        mission.measured_yaw_rate = 0.
        mission.get_clock.return_value.now.return_value.nanoseconds = 0
        # The last sighting has no time expiry. A pose outside the spatial goal still commands travel.
        mission.docking_error = lambda *args:(.14,.003,.62)
        self.mission().field_dock(mission)
        self.assertGreater(mission.dock_command.linear.x,0.)
        mission.docking_error = lambda *args:(.004,.003,.012)
        self.mission().field_dock(mission)
        self.assertEqual(mission.dock_command, Twist())
        mission.transition.assert_called_once_with('settle')
        self.assertEqual(mission.mode, 'hold')

        for dx in (0., -.015):
            with self.subTest(dx=dx):
                mission.transition.reset_mock()
                mission.docking_error = lambda *_: (dx, .001, .012)
                self.mission().field_dock(mission)
                mission.transition.assert_called_once_with('settle')
                self.assertEqual(mission.mode, 'hold')
                self.assertEqual(mission.dock_command, Twist())

        # At a non-aligned parking plane, stop and recompute with settled odometry.
        mission.transition.reset_mock()
        mission.docking_error = lambda *_: (.007366, .335716, -1.289756)
        self.mission().field_dock(mission)
        mission.transition.assert_called_once_with('settle')
        mission.fail.assert_not_called()
        self.assertEqual(mission.dock_command, Twist())

        # The prior Gazebo run stopped just short of the plane with this error.
        mission.transition.reset_mock()
        mission.docking_error = lambda *_: (.047, .005, math.radians(-3.4))
        self.mission().field_dock(mission)
        mission.transition.assert_called_once_with('settle')
        mission.fail.assert_not_called()
        self.assertEqual(mission.dock_command, Twist())

        # Once aligned on the rolling approach, drive straight through small
        # changes in tag yaw, then stop without an angular correction.
        mission.transition.reset_mock()
        for dx, heading in ((.05, .01), (.03, -.01), (.005, .01)):
            mission.docking_error = lambda *_: (dx, .001, heading)
            self.mission().field_dock(mission)
            self.assertEqual(mission.dock_command.angular.z, 0.)
            self.assertEqual(mission.dock_command.linear.x > 0., dx > .008)
        mission.transition.assert_called_once_with('settle')

    def test_real_pick_hands_off_despite_lateral_and_yaw_error(self):
        tf = TransformStamped()
        tf.transform.rotation.w = 1.
        node = SimpleNamespace(real=True, surveyed_field=True, operation='pick',
                               gyro_steering_ready=lambda: True, tf=Mock(), tag_stamp=1., measured_yaw_rate=0.,
                               field_target=lambda: ('workpiece', {'yaw': 0.}),
                               cfg={'docking_tolerance': .008}, pick_side_room=.018,
                               pick_straight=False, pick_turn_done=True, field_face=2,
                               docking={'pick_distance': .344, 'pick_lookahead': .05, 'pick_straight_distance': .05, 'pick_max_speed': .035},
                               dock_safe=lambda _: True, transition=Mock(), fail=Mock(),
                               get_clock=Mock(), get_logger=Mock())
        node.tf.lookup_transform.return_value = tf
        node.get_clock.return_value.now.return_value.nanoseconds = 0
        node.docking_error = lambda *_: (.019, .008, math.radians(-1.8))
        self.mission().field_dock(node)
        self.assertGreater(node.dock_command.linear.x, 0.)
        self.assertEqual(node.dock_command.angular.z, 0.)
        node.docking_error = lambda *_: (-.006, .008, math.radians(-1.8))
        self.mission().field_dock(node)
        self.assertEqual(node.dock_command, Twist())
        node.fail.assert_not_called()
        node.transition.assert_called_once_with('settle')

    def test_surveyed_place_search_starts_only_after_marked_corner(self):
        mission = self.mission()
        node = SimpleNamespace(
            legs=[{'events': ['pick']}, {'events': []}, {'events': ['place']}],
            completed=['pick'], corners=[{'id': 'northwest_corner'}],
            placement_view={'after_corner': 'southwest_corner', 'xy': [-.36, -9.22]})
        self.assertIsNone(mission.expected_station(node))
        node.corners.append({'id': 'southwest_corner'})
        self.assertEqual(mission.expected_station(node), 'place')

    def test_sideways_tag_sighting_routes_to_face_before_visual_docking(self):
        mission = self.mission()
        node = object.__new__(mission)
        node.operation = 'pick'
        node.field_targets = {'workpiece': {'yaw': .2, 'position': [1., .6, 0.]}}
        node.field_face = 1
        node.docking = {'approach_distance': .66, 'pick_distance': .344, 'pick_lookahead': .05, 'pick_straight_distance': .05}
        node.pick_side_room = .0195
        node.cancel_owned_goal, node.transition, node.heartbeat, node.get_logger = (Mock() for _ in range(4))
        node.direct_handle = node.direct_future = None
        node.direct_goal, node.field_dock = Mock(), Mock()
        node.tf = Mock()
        tf = TransformStamped()
        tf.transform.rotation.w = 1.
        node.tf.lookup_transform.return_value = tf
        node.docking_error = Mock(return_value=(.069, .6252, -1.0445))
        node.start_pick_dock()
        xy, yaw = node.direct_goal.call_args.args
        np.testing.assert_allclose(xy + .66*np.array([math.cos(yaw), math.sin(yaw)]), [1., .6])
        node.field_dock.assert_not_called()

    def test_pick_nav_goal_is_five_centimetres_before_vision_parking_pose(self):
        mission = self.mission()
        node = object.__new__(mission)
        node.operation, node.field_normal = 'pick', math.pi
        node.field_targets = {'workpiece': {'yaw': .3, 'position': [1., .6, 0.]}}
        node.docking = {'pick_distance': .344, 'pick_straight_distance': .05}
        tf = TransformStamped()
        tf.transform.rotation.w = 1.
        node.tf = Mock()
        node.tf.lookup_transform.return_value = tf
        node.direct_goal = Mock(return_value=True)
        node.direct_nominal = node.handoff_goal_odom = None
        node.course_stage = "pick_handoff"
        node.get_logger = Mock()
        node.send_pick_handoff()
        xy, yaw = node.direct_goal.call_args.args
        axis = np.array([math.cos(yaw), math.sin(yaw)])
        np.testing.assert_allclose(xy + .394 * axis, [1., .6])
        np.testing.assert_allclose(xy + .05 * axis,
                                   np.array([1. - .344, .6]))
        node.field_targets['workpiece']['yaw'] += 2.
        updated_xy, updated_yaw = node.pick_handoff_pose_odom()
        np.testing.assert_allclose(updated_xy, xy)
        self.assertAlmostEqual(updated_yaw, yaw)
        node.field_targets['workpiece']['position'][1] += .03
        updated_xy, updated_yaw = node.pick_handoff_pose_odom()
        np.testing.assert_allclose(updated_xy, xy + [0., .03])
        self.assertAlmostEqual(updated_yaw, yaw)

    def test_center_approach_does_not_require_tag_yaw_and_keeps_legal_parking_point(self):
        node = object.__new__(self.mission())
        node.pickup_handoff_tree = 'pick.xml'
        node.docking = dict(pick_distance=.344, pick_straight_distance=.05)
        node.pose = Mock(return_value=(np.zeros(2), 0.))
        node.cfg = {'station_search_range': 2.}
        tf = TransformStamped()
        tf.transform.rotation.w = 1.
        node.tf = Mock()
        node.tf.lookup_transform.return_value = tf
        target = {'position': [1., .3, .08]}
        node.field_targets = {'workpiece': target}
        node.center_costmap = Mock()
        node.center_costmap.free.side_effect = [[False], [True], [False], [True]]
        self.assertTrue(node.select_field_face('pick', target))
        self.assertIsNone(node.field_face)
        xy, yaw = node.pick_handoff_pose_odom()
        radial = np.asarray(target['position'][:2]) - xy
        np.testing.assert_allclose(radial, .394 * np.array([math.cos(yaw), math.sin(yaw)]))
        self.assertTrue(any(np.allclose(call.args[0], xy) for call in node.center_costmap.free.call_args_list))

    def test_pick_handoff_uses_exact_nav2_goal_even_inside_generic_tolerance(self):
        mission = self.mission()
        node = object.__new__(mission)
        node.course_stage = 'pick_handoff'
        node.pickup_handoff_tree = '/tmp/pickup_handoff.xml'
        node.tag_stamp = 12.
        node.docking = dict(pick_handoff_refresh_period=2.)
        node.pose = Mock(return_value=(np.zeros(2), 0.))
        node.start_blocked = Mock(return_value=False)
        node.check_center_goal = Mock()
        node.nearby_destination = Mock()
        node.get_clock = Mock()
        node.get_clock.return_value.now.return_value.nanoseconds = 0
        node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
        node.get_logger = Mock()
        node.nav = Mock()
        target = np.array([.05, .03])
        node.direct_goal(target, .4)
        request = node.nav.send_goal_async.call_args.args[0]
        self.assertEqual(request.behavior_tree, node.pickup_handoff_tree)
        self.assertEqual((request.pose.pose.position.x, request.pose.pose.position.y), tuple(target))
        self.assertEqual(node.mode, 'nav')
        node.nearby_destination.assert_not_called()
        node.nav.send_goal_async.reset_mock()
        node.check_center_goal.side_effect = ValueError('blocked')
        node.direct_goal(target, .4)
        self.assertEqual(node.mode, 'hold')
        np.testing.assert_equal(node.pending_direct_goal[0], target)
        node.nav.send_goal_async.assert_not_called()

    def test_pick_handoff_waits_for_nav2_and_standstill_then_hands_off_without_driving(self):
        mission = self.mission()
        node = object.__new__(mission)
        node.pick_handoff_arrived = False
        node.course_stage = 'pick_handoff'
        node.pick_handoff_retarget = None
        node.pick_handoff_next_check_ns = None
        node.tag_stamp = None
        node.pending_direct_goal = None
        node.direct_nominal = node.handoff_goal_odom = (np.zeros(2), 0.)
        node.pose = Mock(return_value=(np.array([-.004, 0.]), 0.))
        node.direct_done = Mock(side_effect=[False, True])
        node.stopped_on_odometry = Mock(side_effect=[False, True])
        node.docking = {'pick_straight_distance': .05, 'pick_max_speed': .035,
                        'pick_handoff_position_tolerance': .02,
                        'pick_handoff_yaw_tolerance': math.radians(1.2)}
        node.cfg = {'docking_tolerance': .008}
        node.dock_safe = Mock(return_value=True)
        node.transition = Mock()
        node.get_logger = Mock()
        node.tf = Mock()
        tf = TransformStamped()
        tf.transform.rotation.w = 1.
        node.tf.lookup_transform.return_value = tf
        node.pick_handoff_step()
        self.assertEqual(node.mode, 'nav')
        node.pick_handoff_step()
        self.assertEqual(node.mode, 'hold')
        node.pick_handoff_step()
        node.transition.assert_not_called()
        node.pick_handoff_step()
        node.transition.assert_called_once_with('settle')
        self.assertTrue(node.station_handoff_complete)
        self.assertEqual(node.dock_command, Twist())
        self.assertEqual(node.mode, 'hold')
        node.dock_safe.assert_not_called()

    def test_real_pick_and_place_handoff_defer_yaw_to_gyro_before_driving_straight(self):
        mission = self.mission()
        for operation in ('pick', 'place'):
            with self.subTest(operation=operation):
                node = object.__new__(mission)
                node.operation, node.course_stage = operation, operation + '_handoff'
                node.active = node.real = node.pick_handoff_arrived = True
                node.pick_handoff_retarget = node.pending_direct_goal = None
                node.handoff_turn_request = None
                node.station_handoff_complete = False
                node.handoff_turn_done = False
                node.handoff_goal_odom = (np.array([.01, 0.]), math.radians(-179.))
                node.refresh_pick_handoff = Mock(return_value=False)
                node.stopped_on_odometry = Mock(return_value=True)
                node.station_turn_clear = Mock(return_value=True)
                node.gyro_bias = .01
                node.gyro_steering_ready = Mock(return_value=True)
                node.arm_state = {'pick_record': {'distance': .299}}
                node.field_targets = {}
                node.get_logger = Mock()
                node.docking = {'pick_straight_distance': .05, 'place_straight_distance': .10, 'pick_handoff_position_tolerance': .02,
                                'pick_handoff_yaw_tolerance': math.radians(1.2)}
                node.transition = lambda stage: setattr(node, 'course_stage', stage)
                node.tf = Mock()
                node.tf.lookup_transform.return_value = self.map_odom_tf(
                    x=.01, heading=math.radians(174.))

                node.pick_handoff_step()
                self.assertEqual(node.course_stage, 'handoff_align')
                node.handoff_align_step()
                req = node.handoff_turn_request
                self.assertEqual(req['kind'], 'handoff_align')
                self.assertAlmostEqual(req['turn_deg'], 7.)
                self.assertEqual(node.mode, 'dock')
                self.assertEqual(node.dock_command, Twist())
                node.pick_turn_result(String(data=json.dumps(dict(token='stale', final_deg=7.))))
                node.handoff_align_step()
                self.assertFalse(node.station_handoff_complete)
                self.assertIs(node.handoff_turn_request, req)

                final_deg = 7.18 if operation == 'place' else 7.
                final_heading = math.radians(math.remainder(174. + final_deg, 360.))
                node.tf.lookup_transform.return_value = self.map_odom_tf(x=.01, heading=final_heading)
                result = dict(token=req['token'], final_deg=final_deg)
                if operation == 'place':
                    result.update(timed_out=True, timeout_seconds=8.)
                node.pick_turn_result(String(data=json.dumps(result)))
                self.assertEqual(node.mode, 'hold')
                if operation == 'place':
                    node.get_logger().warning.assert_called_once_with('工位精对准超时，按实测车头继续末段')
                node.handoff_align_step()
                self.assertEqual(node.course_stage, 'settle')
                self.assertIsNone(node.handoff_turn_request)
                self.assertTrue(node.station_handoff_complete)
                self.assertEqual(node.mode, 'hold')
                self.assertEqual(node.dock_command, Twist())

    def test_real_place_aims_at_bowl_from_actual_stop_before_extending_arm(self):
        node = object.__new__(self.mission())
        node.operation, node.course_stage = 'place', 'place_handoff'
        node.active = node.real = node.pick_handoff_arrived = True
        node.pick_handoff_retarget = node.pending_direct_goal = None
        node.handoff_turn_request = node.station = None
        node.station_handoff_complete = False
        node.handoff_turn_done = False
        node.refresh_pick_handoff = Mock(return_value=False)
        node.stopped_on_odometry = Mock(return_value=True)
        node.station_turn_clear = node.gyro_steering_ready = Mock(return_value=True)
        node.gyro_bias = 0.
        node.handoff_goal_odom = (np.zeros(2), 0.)
        node.docking = {'pick_straight_distance': .05, 'place_straight_distance': .10, 'pick_max_speed': .035,
                        'pick_handoff_position_tolerance': .02,
                        'pick_handoff_yaw_tolerance': math.radians(1.2)}
        node.cfg = {'docking_tolerance': .008}
        node.dock_safe = Mock(return_value=True)
        node.arm_state = {'pick_record': {'distance': .299}, 'busy': False}
        bowl = {'position': [.399, 0., .056]}
        node.field_targets = {'place_bowl': bowl}
        node.bowl_stamp = 1.
        node.get_logger, node.get_clock, node.tf, node.target_pub = Mock(), Mock(), Mock(), Mock()
        node.get_clock.return_value.now.return_value.nanoseconds = 200
        client = Mock()
        node.arm_clients = {'place': client}
        node.transition = lambda stage: setattr(node, 'course_stage', stage)
        node.tf.lookup_transform.return_value = self.map_odom_tf(x=.006, y=.018, heading=.1)

        node.pick_handoff_step()
        self.assertEqual(node.course_stage, 'handoff_align')
        node.handoff_align_step()
        heading = math.atan2(-.018, .399 - .006)
        req = node.handoff_turn_request
        self.assertEqual(req['kind'], 'handoff_align')
        self.assertAlmostEqual(req['turn_deg'], math.degrees(heading - .1))
        client.call_async.assert_not_called()

        node.pick_turn_result(String(data=json.dumps(dict(token=req['token'], final_deg=req['turn_deg']))))
        node.tf.lookup_transform.return_value = self.map_odom_tf(x=.006, y=.018, heading=heading)
        node.handoff_align_step()
        self.assertEqual(node.course_stage, 'settle')
        self.assertEqual(node.dock_command, Twist())
        client.call_async.assert_not_called()

        self.assertTrue(node.station_handoff_complete)
        node.stopped_on_odometry.return_value = False
        node.field_step('settle')
        node.target_pub.publish.assert_not_called()
        node.stopped_on_odometry.return_value = True
        node.field_step('settle')
        client.call_async.assert_not_called()
        node.arm_state['target_stamp'] = node.station['stamp']
        node.field_step('settle')
        client.call_async.assert_called_once()
        self.assertEqual(node.course_stage, 'manipulate')

    def test_verified_upright_bowl_starts_place_without_a_tape_match(self):
        cls = self.mission()
        node = SimpleNamespace(expected_station=Mock(return_value='place'), field_targets={},
                               waiting_corner_station='place', station_view_turned={'place'},
                               field_inspection=object(), pause_outer=Mock())
        self.assertFalse(cls.begin_field_station(node))
        bowl = {'position': [.8, .1, .056], 'radius': .0775}
        node.field_targets['place_bowl'] = bowl
        self.assertFalse(cls.begin_field_station(node))
        node.field_targets['place_bowl'] = dict(bowl, source='upright_rgbd')
        self.assertTrue(cls.begin_field_station(node))
        self.assertEqual(node.operation, 'place')
        self.assertIsNone(node.field_inspection)
        node.pause_outer.assert_called_once()

    def test_real_place_starts_without_tape_and_never_uses_tape_coordinates(self):
        node = object.__new__(self.mission())
        node.real = node.field = node.active = True
        node.operation, node.course_stage = 'place', 'outer'
        node.field_targets, node.bowl_stamp = {}, -1.
        node.square_side = .15
        node.grid = None
        node.expected_station = Mock(return_value='place')
        node.record_handoff_sample, node.keepout = Mock(), Mock()
        node.get_logger, node.pause_outer = Mock(), Mock()
        node.station_view_turned = {'place'}

        def observe(stamp, **objects):
            with patch.dict(node.observed.__globals__, ros_seconds=lambda _: stamp):
                node.observed(String(data=json.dumps(dict(frame='odom', stamp=stamp,
                    observing_base=[0., 0.], objects=objects))))

        bowl = {'position': [.54, -.28, .18], 'radius': .08, 'source': 'upright_rgbd'}
        observe(1., bowl=bowl)
        self.assertTrue(node.begin_field_station())
        self.assertEqual(node.field_target()[1], bowl)
        observe(2., tapes=[{'position': [.51, -.30, .12]}])
        self.assertEqual(node.field_target()[1], bowl)
        observed_bowl = dict(bowl, position=[.52, -.29, .181])
        observe(3., bowl=observed_bowl, tapes=[{'position': [.51, -.30, .12]}])
        self.assertEqual(node.field_target()[1], observed_bowl)
        node.keepout.update.assert_called_with(observed_bowl, 3., 'place', None)
        node.place_surface(None)
        self.assertEqual(node.field_target()[1], observed_bowl)
        node.course_stage = 'place_handoff'
        node.field_normal = math.pi
        node.arm_state = {'pick_record': {'distance': .30}}
        node.docking = {'pick_straight_distance': .05, 'place_straight_distance': .10}
        point, _ = node.station_handoff_pose_odom()
        np.testing.assert_allclose(point, [.12, -.29])
        node.handoff_goal_odom = (point, 0.)
        _, heading = node.station_final_reference(np.array([.17, -.30]))
        self.assertAlmostEqual(heading, math.atan2(.01, .35))

    def test_bowl_approach_stands_off_and_tag_preempts_without_grasping_the_bowl(self):
        mission = self.mission()
        node = object.__new__(mission)
        node.real = True
        node.pickup_detect_after = 11.
        node.pickup_bowl_view_done = False
        node.gimbal_observation_timeout = .4
        node.docking = {'pick_bowl_view_distance': .50}
        node.get_logger = Mock()
        node.direct_goal = Mock()
        node.begin_field_station = Mock(return_value=False)
        node.field_targets = {}
        node.observation = {'stamp': 12., 'frame': 'odom', 'objects': {'bowl': {'position': [1., 0., .056]}}}
        node.tf = Mock()
        node.tf.lookup_transform.return_value = self.map_odom_tf()
        node.transition = lambda stage: setattr(node, 'course_stage', stage)
        node.course_stage = 'pickup_view_search'
        ns = mission.pickup_view_step.__globals__
        with patch.dict(ns, ros_seconds=lambda _: 12.1):
            node.pickup_view_step(node.course_stage)
        self.assertEqual(node.course_stage, 'pickup_bowl_view')
        point, direction = node.direct_goal.call_args.args
        np.testing.assert_allclose(point, [.50, 0.], atol=1.e-9)
        self.assertAlmostEqual(direction, 0.)
        node.direct_done = Mock(return_value=True)
        node.select_field_face = Mock(return_value=True)
        node.start_pick_dock = Mock()
        node.pickup_view_step(node.course_stage)
        self.assertEqual(node.course_stage, 'pickup_view_search')
        self.assertEqual(node.mode, 'hold')
        self.assertTrue(node.pickup_bowl_view_done)
        with patch.dict(ns, ros_seconds=lambda _: 12.1):
            node.pickup_view_step(node.course_stage)
        node.direct_goal.assert_called_once()
        node.start_pick_dock.assert_not_called()

        node.field_targets['workpiece'] = {'position': [1., .015, .081]}
        node.direct_done.reset_mock()
        node.pickup_view_step('pickup_bowl_view')
        node.select_field_face.assert_called_once_with('pick', node.field_targets['workpiece'])
        node.start_pick_dock.assert_called_once()
        node.direct_done.assert_not_called()

    def test_station_pose_gate_rejects_excess_translation_or_yaw_for_both_operations(self):
        cls = self.mission()
        for operation in ('pick', 'place'):
            node = SimpleNamespace(operation=operation, mode='dock', docking={
                'pick_handoff_position_tolerance': .02, 'pick_handoff_yaw_tolerance': math.radians(1.2)})
            for xy, degrees, accepted in ((.019, 1.19, True), (.021, 0., False), (0., 1.21, False)):
                with self.subTest(operation=operation, xy=xy, degrees=degrees):
                    pose = np.eye(4)
                    yaw = math.radians(degrees)
                    pose[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
                    pose[1, 3] = xy
                    self.assertEqual(cls.station_pose_accepted(node, np.zeros(2), 0., pose, '工位'), accepted)
                    if not accepted:
                        self.assertEqual(node.mode, 'hold')
                        self.assertEqual(node.dock_command, Twist())

    def test_final_heading_retries_for_pick_and_place_without_repeating_translation(self):
        for operation in ('pick', 'place'):
            with self.subTest(operation=operation):
                node = object.__new__(self.mission())
                node.operation, node.course_stage = operation, 'settle'
                node.active = node.real = True
                node.docking = {'pick_handoff_position_tolerance': .02,
                                'pick_handoff_yaw_tolerance': math.radians(1.2),
                                'pick_final_center_yaw_tolerance': math.radians(.25)}
                node.field_targets = {'workpiece': {'position': [.5, 0., .1]}}
                node.tf, node.get_logger = Mock(), Mock()
                node.station_final_reference = Mock(return_value=(
                    np.zeros(2), math.radians(15.) if operation == 'pick' else 0.))
                node.station_turn_clear = node.gyro_steering_ready = Mock(return_value=True)
                node.stopped_on_odometry = Mock(return_value=True)
                node.gyro_bias = 0.
                node.transition = lambda stage: setattr(node, 'course_stage', stage)
                node.finish_station_handoff = Mock()
                corrections = ((.28, False), (-.4, True), (.26, False)) if operation == 'pick' else (
                    (1.9, False), (-1.6, True), (1.4, False))
                for correction, timed_out in corrections:
                    node.tf.lookup_transform.return_value = self.map_odom_tf(heading=math.radians(-correction))
                    pose = node.handoff_align_step.__globals__['matrix'](node.tf.lookup_transform.return_value)
                    self.assertFalse(node.check_final_station_pose(pose, local_pick_realign=operation == 'pick'))
                    self.assertEqual(node.course_stage, 'handoff_align')
                    node.stopped_on_odometry.return_value = False
                    node.handoff_align_step()
                    self.assertIsNone(node.handoff_turn_request)
                    node.stopped_on_odometry.return_value = True
                    node.handoff_align_step()
                    req = node.handoff_turn_request
                    self.assertAlmostEqual(req['turn_deg'], correction)
                    node.pick_turn_result(String(data=json.dumps(dict(token=req['token'], timed_out=timed_out))))
                    node.handoff_align_step()
                    self.assertEqual(node.course_stage, 'settle')
                pose = node.handoff_align_step.__globals__['matrix'](
                    self.map_odom_tf(x=.035, heading=math.radians(.24 if operation == 'pick' else 1.19)))
                self.assertTrue(node.check_final_station_pose(pose, local_pick_realign=operation == 'pick'))
                node.finish_station_handoff.assert_not_called()

    def test_real_handoff_accepts_nav2_arrival_without_rechecking_odom_position(self):
        cls = self.mission()
        node = SimpleNamespace(real=True, pick_handoff_retarget=None, pending_direct_goal=None,
                               pick_handoff_arrived=True, stopped_on_odometry=Mock(return_value=True),
                               refresh_pick_handoff=Mock(), station_pose_accepted=Mock(return_value=False),
                               transition=Mock())
        cls.pick_handoff_step(node)
        node.transition.assert_called_once_with('handoff_align')
        node.refresh_pick_handoff.assert_not_called()
        node.station_pose_accepted.assert_not_called()

    @staticmethod
    def map_odom_tf(x=0., y=0., heading=0.):
        tf = TransformStamped(header=Header(frame_id='map', stamp=Time(sec=11)), child_frame_id='odom')
        tf.transform.translation.x, tf.transform.translation.y = x, y
        tf.transform.rotation.z = math.sin(heading / 2)
        tf.transform.rotation.w = math.cos(heading / 2)
        return tf

    def pickup_refresh_node(self):
        node = object.__new__(self.mission())
        node.course_stage = 'pick_handoff'
        node.pick_handoff_arrived = False
        node.pick_handoff_retarget = None
        node.pick_handoff_checked_tag = 10.
        node.pick_handoff_next_check_ns = 12_000_000_000
        node.handoff_samples = deque()
        node.handoff_shift = None
        node.pending_direct_goal = None
        node.canceling_direct_goal = False
        node.direct_nominal = node.handoff_goal_odom = (np.zeros(2), 0.)
        node.direct_handle = Mock()
        node.direct_result = Mock()
        node.direct_result.done.return_value = False
        node.tag_stamp = 11.4
        field_config = Path(__file__).resolve().parents[1] / 'config/field_task.yaml'
        node.docking = yaml.safe_load(field_config.read_text())['docking']
        node.get_clock, node.get_logger, node.pick_handoff_pose_odom = Mock(), Mock(), Mock()
        node.get_clock.return_value.now.return_value.nanoseconds = 12_000_000_000
        node.direct_done, node.direct_goal, node.fail = Mock(), Mock(return_value=True), Mock()
        node.tf = Mock()
        node.tf.lookup_transform.return_value = self.map_odom_tf()
        node.handoff_sent_tf = (0, np.eye(4))
        return node

    def handoff_window(self, node, time_s, point, heading=0., stamp_attr='tag_stamp'):
        clock = node.get_clock.return_value.now.return_value
        clock.nanoseconds = round(time_s * 1e9)
        stamp = time_s - .10
        setattr(node, stamp_attr, stamp)
        node.handoff_samples.extend((round((stamp - dt) * 1e9), np.asarray(point), heading)
                                    for dt in (.5, .25, 0.))

    def test_pick_handoff_checks_only_new_frames_at_two_second_intervals(self):
        node = self.pickup_refresh_node()
        clock = node.get_clock.return_value.now.return_value
        node.pick_handoff_pose_odom.return_value = (np.array([.02, 0.]), math.radians(1.2))
        clock.nanoseconds = 11_999_999_999
        self.assertFalse(node.refresh_pick_handoff())
        self.assertEqual(node.pick_handoff_next_check_ns, 12_000_000_000)
        self.handoff_window(node, 12., [.02, 0.], math.radians(1.2))
        self.assertFalse(node.refresh_pick_handoff())
        node.direct_handle.cancel_goal_async.assert_not_called()
        node.pick_handoff_pose_odom.reset_mock()
        clock.nanoseconds += 1_999_999_999
        self.assertFalse(node.refresh_pick_handoff())
        node.pick_handoff_pose_odom.assert_not_called()
        # Compare against the sent goal, so a series of small drifts can add up.
        node.pick_handoff_pose_odom.return_value = (np.array([.022, 0.]), 0.)
        self.handoff_window(node, 14., [.022, 0.])
        self.assertFalse(node.refresh_pick_handoff())
        self.handoff_window(node, 16., [.022, 0.])
        self.assertTrue(node.refresh_pick_handoff())
        node.direct_handle.cancel_goal_async.assert_called_once()

    def test_pick_handoff_does_not_replace_a_yaw_only_goal(self):
        node = self.pickup_refresh_node()
        node.handoff_goal_odom = (np.zeros(2), math.radians(179.6))
        node.pick_handoff_pose_odom.return_value = (np.zeros(2), math.radians(-160.))
        self.handoff_window(node, 12., [0., 0.], math.radians(-160.))
        self.assertFalse(node.refresh_pick_handoff())
        node.direct_handle.cancel_goal_async.assert_not_called()

    def test_amcl_correction_is_logged_but_does_not_retarget_a_stationary_object(self):
        for stage, stamp_attr in (('pick_handoff', 'tag_stamp'), ('place_handoff', 'bowl_stamp')):
            with self.subTest(stage=stage):
                node = self.pickup_refresh_node()
                node.course_stage = stage
                node.direct_nominal = node.handoff_goal_odom = (np.array([1., 0.]), 0.)
                node.tf.lookup_transform.return_value = self.map_odom_tf(.08, -.03, math.radians(10))
                node.station_handoff_pose_odom = Mock(return_value=node.handoff_goal_odom)
                clock = node.get_clock.return_value.now.return_value
                for end in (12., 14.):
                    clock.nanoseconds = round(end * 1e9)
                    setattr(node, stamp_attr, end - .1)
                    node.record_handoff_sample(stage, end - .1)
                    self.assertFalse(node.refresh_pick_handoff())
                node.direct_handle.cancel_goal_async.assert_not_called()
                node.direct_goal.assert_not_called()
                lines = [c.args[0] for c in node.get_logger.return_value.info.call_args_list]
                self.assertTrue(any('NAV_LOCALIZATION' in line and 'origin_dx=0.0800' in line
                                    and 'yaw_delta_deg=10.00' in line for line in lines))
                self.assertTrue(any('NAV_CHECK frame=odom' in line and 'xy_delta=0.0000' in line
                                    and 'decision=keep' in line for line in lines))

    def test_visual_replacement_uses_the_latest_amcl_transform_after_cancellation(self):
        node = self.pickup_refresh_node()
        node.tf.lookup_transform.return_value = self.map_odom_tf(.20, 0., 0.)
        self.handoff_window(node, 12., [.06, 0.])
        self.assertFalse(node.refresh_pick_handoff())
        self.handoff_window(node, 14., [.06, 0.])
        self.assertTrue(node.refresh_pick_handoff())
        node.tf.lookup_transform.return_value = self.map_odom_tf(1., 2., math.pi / 2)
        node.direct_result.done.return_value = True
        node.direct_result.result.return_value = SimpleNamespace(status=5)
        node.pick_handoff_step()
        np.testing.assert_allclose(node.direct_goal.call_args.args[0], [1., 2.06])
        self.assertAlmostEqual(node.direct_goal.call_args.args[1], math.pi / 2)
        np.testing.assert_allclose(node.handoff_goal_odom[0], [.06, 0.])

    def test_missing_map_tf_keeps_the_confirmed_odom_goal_for_later_submission(self):
        node = self.pickup_refresh_node()
        node.tf.lookup_transform.side_effect = TransformException('missing TF')
        goal = (np.array([.06, 0.]), 0.)
        node.send_pick_handoff(goal)
        self.assertEqual(node.mode, 'hold')
        node.direct_goal.assert_not_called()
        self.assertIsNone(node.direct_nominal)
        node.tf.lookup_transform.side_effect = None
        node.tf.lookup_transform.return_value = self.map_odom_tf(.20)
        node.send_pick_handoff()
        np.testing.assert_allclose(node.direct_goal.call_args.args[0], [.26, 0.])

    def test_place_uses_recorded_radius_and_same_nav2_retarget_loop(self):
        node = self.pickup_refresh_node()
        node.course_stage, node.operation, node.field_normal = 'place_handoff', 'place', math.pi
        node.arm_state = {'pick_record': {'distance': .299}}
        node.field_targets = {'place_bowl': {'position': [.399, 0., .056]}}
        node.docking['place_straight_distance'] = .10
        node.bowl_stamp = 12.
        node.tf = Mock()
        transform = TransformStamped()
        transform.transform.rotation.w = 1.
        node.tf.lookup_transform.return_value = transform
        xy, yaw = node.station_handoff_pose_odom()
        np.testing.assert_allclose(xy, [0., 0.], atol=1e-12)
        self.assertAlmostEqual(yaw, 0.)
        self.handoff_window(node, 12., [0., 0.], stamp_attr='bowl_stamp')
        self.assertFalse(node.refresh_pick_handoff())
        node.field_targets['place_bowl']['position'][1] += .025
        node.bowl_stamp = 12.5
        clock = node.get_clock.return_value.now.return_value
        clock.nanoseconds += 1_999_999_999
        self.assertFalse(node.refresh_pick_handoff())
        self.handoff_window(node, 14., [0., .025], stamp_attr='bowl_stamp')
        self.assertFalse(node.refresh_pick_handoff())
        self.handoff_window(node, 16., [0., .025], stamp_attr='bowl_stamp')
        self.assertTrue(node.refresh_pick_handoff())
        goal, stamp, _ = node.pick_handoff_retarget
        np.testing.assert_allclose(goal[0], [0., .025], atol=1e-12)
        self.assertEqual(stamp, 15.9)
        node.direct_handle.cancel_goal_async.assert_called_once()

    def test_field_return_skips_corners_but_distinguishes_start_and_destination(self):
        node = object.__new__(self.mission())
        node.active, node.field, node.course_stage = True, True, 'field_return'
        node.abort_check = node.recovery = node.sending = node.result = None
        node.arm_state, node.arm_time = {'phase': 'released'}, 1.
        node.traffic = {'stop_required': False}
        node.get_clock = Mock()
        node.get_clock.return_value.now.return_value.nanoseconds = 10**9
        node.corners = []
        node.start_pose, node.return_tree = [.365, -4.89, -3.108], 'return.xml'
        node.navigate = Mock()
        node.start_blocked, node.endpoint_invalid = Mock(return_value=False), Mock(return_value=True)
        node.begin_recovery, node.ready = Mock(), Mock(return_value=True)
        node.step()
        self.assertEqual((node.mode, node.phase), ('hold', 'waiting_geometry'))
        node.begin_recovery.assert_not_called()
        node.navigate.assert_not_called()
        node.endpoint_invalid.return_value = False
        node.step()
        node.navigate.assert_called_once_with(node.start_pose[:2], node.start_pose[2], 'return')
        node.start_blocked.return_value = True
        node.step()
        node.begin_recovery.assert_called_once_with('outer')

    def test_pick_handoff_does_not_replace_the_previous_runs_1_01_degree_jitter(self):
        node = self.pickup_refresh_node()
        node.pick_handoff_pose_odom.return_value = (np.array([.0043, 0.]), math.radians(1.01))
        self.handoff_window(node, 12., [.0043, 0.], math.radians(1.01))
        self.assertFalse(node.refresh_pick_handoff())
        node.direct_handle.cancel_goal_async.assert_not_called()

    def test_pick_handoff_replacement_ignores_old_success_or_cancellation(self):
        for old_status in (4, 5):
            with self.subTest(old_status=old_status):
                node = self.pickup_refresh_node()
                new_goal = (np.array([.06, 0.]), 0.)
                node.pick_handoff_pose_odom.return_value = new_goal
                self.handoff_window(node, 12., new_goal[0])
                node.handoff_shift = new_goal[0]
                cancel = node.direct_handle.cancel_goal_async.return_value
                cancel.done.return_value = False
                node.pick_handoff_step()
                self.assertEqual(node.mode, 'hold')
                node.pick_handoff_step()
                node.direct_goal.assert_not_called()
                node.direct_result.done.return_value = True
                node.direct_result.result.return_value = SimpleNamespace(status=old_status)
                node.pick_handoff_step()
                node.direct_goal.assert_called_once()
                np.testing.assert_allclose(node.direct_goal.call_args.args[0], new_goal[0])
                self.assertEqual(node.direct_goal.call_args.args[1], new_goal[1])
                node.direct_done.assert_not_called()
                self.assertFalse(node.pick_handoff_arrived)
                self.assertIsNone(node.pick_handoff_retarget)

    def test_pick_handoff_rechecks_visible_goal_while_waiting_for_standstill(self):
        node = self.pickup_refresh_node()
        node.pick_handoff_arrived = True
        node.direct_handle = node.direct_result = None
        node.stopped_on_odometry = Mock(return_value=True)
        new_goal = (np.array([.06, 0.]), 0.)
        node.pick_handoff_pose_odom.return_value = new_goal
        self.handoff_window(node, 12., new_goal[0])
        node.handoff_shift = new_goal[0]
        node.pick_handoff_step()
        node.direct_goal.assert_called_once()
        np.testing.assert_allclose(node.direct_goal.call_args.args[0], new_goal[0])
        node.stopped_on_odometry.assert_not_called()
        self.assertFalse(node.pick_handoff_arrived)

    def test_pick_handoff_replacement_does_not_hide_a_nav2_failure(self):
        node = self.pickup_refresh_node()
        node.pick_handoff_pose_odom.return_value = (np.array([.08, 0.]), 0.)
        self.handoff_window(node, 12., [.08, 0.])
        node.handoff_shift = np.array([.08, 0.])
        node.refresh_pick_handoff()
        node.direct_result.done.return_value = True
        node.direct_result.result.return_value = SimpleNamespace(status=6)
        node.pick_handoff_step()
        node.direct_done.assert_called_once()
        node.direct_goal.assert_not_called()

    def test_handoff_keeps_goal_for_outlier_and_alternating_shifts(self):
        node = self.pickup_refresh_node()
        for t, stable, latest in ((12., [0.,0.], [.05,0.]), (14., [.03,0.], [.03,0.]),
                                  (16., [-.03,0.], [-.03,0.]), (18., [.03,0.], [.03,0.])):
            self.handoff_window(node, t, stable)
            stamp, _, heading = node.handoff_samples.pop()
            node.handoff_samples.append((stamp, np.array(latest), heading))
            self.assertFalse(node.refresh_pick_handoff())
        node.direct_handle.cancel_goal_async.assert_not_called()

    def test_handoff_averages_all_frames_in_the_closed_two_second_window(self):
        node = self.pickup_refresh_node()
        clock = node.get_clock.return_value.now.return_value
        for stamp, point in ((9.99, [.80, 0.]), (10.02, [.04, .0]), (10.2, [.02, 0.]),
                             (10.4, [.02, 0.]), (10.6, [.02, 0.]), (10.8, [.02, 0.]),
                             (11.0, [.02, 0.]), (11.8, [.05, 0.]), (12.05, [.8, 0.])):
            clock.nanoseconds = round((stamp + .1) * 1e9)
            node.pick_handoff_pose_odom.return_value = (np.array(point), .1)
            node.record_handoff_sample('pick_handoff', stamp)
            node.record_handoff_sample('pick_handoff', stamp)  # duplicates do not count
        clock.nanoseconds = 12_250_000_000
        self.assertFalse(node.refresh_pick_handoff())
        np.testing.assert_allclose(node.handoff_shift, [.19 / 7, 0.], atol=1e-12)
        self.assertEqual(len(node.handoff_samples), 1)
        self.assertEqual(node.handoff_samples[0][0], 12_050_000_000)
        self.assertEqual(node.pick_handoff_next_check_ns, 14_000_000_000)
        node.direct_handle.cancel_goal_async.assert_not_called()

    def station_view_node(self):
        node = object.__new__(self.mission())
        node.real = node.active = True
        node.gimbal_state = {'ready': True, 'visible': False}
        node.station_view_turn, node.station_view_turned = None, set()
        node.station_view_retry = None
        node.turn_retry_at = 0.
        node.placement_view = {'xy': [-.36, -9.22]}
        node.sending = node.result = None
        node.arm_state = {'busy': False}
        node.speed, node.odom_time, node.gyro_bias = 0., 10., 0.
        node.mode = 'hold'
        node.get_clock, node.get_logger, node.tf, node.fail = Mock(), Mock(), Mock(), Mock()
        node.get_clock.return_value.now.return_value.nanoseconds = 10**10
        o = TransformStamped()
        o.transform.rotation.w = 1.
        node.tf.lookup_transform.return_value = o
        node.pose = Mock(return_value=(np.array([-1.614, -8.848]), math.radians(-119.754)))
        node.docking = {'station_view_turn_trigger': math.radians(45.)}
        node.station_turn_clear = Mock(return_value=True)
        return node

    def test_station_view_turns_once_and_keeps_looking_after_measured_stop(self):
        node = self.station_view_node()
        node.face_station_view('place')
        self.assertAlmostEqual(node.station_view_turn['request']['turn_deg'], 103.23, places=1)
        self.assertEqual(node.mode, 'dock')
        token = node.station_view_turn['request']['token']
        node.pick_turn_result(String(data=json.dumps({'token': token, 'final_deg': 103.1})))
        self.assertIsNone(node.station_view_turn)
        self.assertEqual(node.mode, 'hold')
        node.face_station_view('place')
        self.assertIsNone(node.station_view_turn)

    def test_southwest_trims_to_map_down_then_turns_left_75_after_stopping(self):
        node = self.station_view_node()
        node.placement_view['after_corner'] = 'southwest_corner'
        node.waiting_corner_station = 'place'
        node.corners = [{'id': 'southwest_corner'}]
        node.place_turn_heading = None
        node.heading = -math.pi / 2
        node.docking.update(place_corner_turn_deg=75., place_corner_down_tolerance_deg=5.)
        node.gimbal_state['visible'] = True
        node.stopped_on_odometry = Mock(return_value=True)
        node.gyro_steering_ready = Mock(return_value=True)
        node.face_station_view('place')
        first = node.station_view_turn['request']
        self.assertEqual(first['kind'], 'handoff_align')
        self.assertAlmostEqual(first['turn_deg'], 29.754)
        self.assertTrue(node.place_turn_pending())
        node.pick_turn_result(String(data=json.dumps(dict(token=first['token'], timed_out=True))))
        self.assertTrue(node.place_turn_pending())
        node.stopped_on_odometry.return_value = False
        node.face_station_view('place')
        self.assertIsNone(node.station_view_turn)
        node.stopped_on_odometry.return_value = True
        node.pose.return_value = (np.zeros(2), math.radians(-96.))
        node.face_station_view('place')
        retry = node.station_view_turn['request']
        self.assertEqual(retry['kind'], 'handoff_align')
        self.assertAlmostEqual(retry['turn_deg'], 6.)
        node.pick_turn_result(String(data=json.dumps(dict(token=retry['token']))))
        node.pose.return_value = (np.zeros(2), math.radians(-86.))
        node.face_station_view('place')
        turn = node.station_view_turn['request']
        self.assertAlmostEqual(turn['turn_deg'], 75.)
        self.assertTrue(node.place_turn_pending())
        node.pick_turn_result(String(data=json.dumps(dict(token=turn['token'], final_deg=75.))))
        self.assertFalse(node.place_turn_pending())
        self.assertAlmostEqual(node.heading, math.radians(-11.))

    def test_station_view_never_turns_when_visible_busy_or_blocked(self):
        for gate in ('visible', 'busy', 'blocked', 'no_gyro', 'already_facing'):
            with self.subTest(gate=gate):
                node = self.station_view_node()
                if gate == 'visible': node.gimbal_state['visible'] = True
                if gate == 'busy': node.arm_state['busy'] = True
                if gate == 'blocked': node.station_turn_clear.return_value = False
                if gate == 'no_gyro': node.gyro_bias = None
                if gate == 'already_facing':
                    node.pose.return_value = (np.array([-1.614, -8.848]), -.3)
                node.face_station_view('place')
                self.assertIsNone(node.station_view_turn)
                self.assertEqual(node.mode, 'hold')

    def test_pickup_search_does_not_turn_chassis_toward_any_map_prior(self):
        node = self.station_view_node()
        node.face_station_view('pick')
        self.assertIsNone(node.station_view_turn)
        node.pose.assert_not_called()

    def test_pickup_corner_search_waits_and_repeats_until_tag_found(self):
        node = self.station_view_node()
        node.field_targets = {}
        node.stopped_on_odometry = Mock(return_value=True)
        node.pick_corner_search_since_ns = node.pick_corner_turn_heading = None
        node.docking['pick_corner_search_seconds'] = 5.
        for t, turning in ((10., False), (14.9, False), (15., True),
                           (15.5, False), (20.4, False), (20.5, True)):
            node.get_clock.return_value.now.return_value.nanoseconds = round(t * 1e9)
            node.search_pick_from_corner()
            self.assertEqual(node.station_view_turn is not None, turning)
            if turning:
                req = node.station_view_turn['request']
                self.assertAlmostEqual(req['turn_deg'], -90.)
                node.pick_turn_result(String(data=json.dumps({'token': req['token'], 'final_deg': -90.})))
        node.field_targets['workpiece'] = {'position': [1., 0., .1]}
        node.get_clock.return_value.now.return_value.nanoseconds = 30_000_000_000
        node.search_pick_from_corner()
        self.assertIsNone(node.station_view_turn)

    def test_station_view_feedback_loss_stops_then_uses_measured_heading(self):
        node = self.station_view_node()
        node.face_station_view('place')
        token = node.station_view_turn['request']['token']
        node.pick_turn_result(String(data=json.dumps(dict(
            token=token, error='No fresh hazard', retryable_feedback=True))))
        node.fail.assert_not_called()
        self.assertIsNone(node.station_view_turn)
        self.assertEqual(node.mode, 'hold')
        node.face_station_view('place')
        self.assertIsNone(node.station_view_turn)
        node.get_clock.return_value.now.return_value.nanoseconds = 10_600_000_000
        node.odom_time = 10.6
        node.pose.return_value = (np.array([-1.614, -8.848]), math.radians(-49.754))
        node.face_station_view('place')
        self.assertAlmostEqual(node.station_view_turn['request']['turn_deg'], 33.23, places=1)
        self.assertNotEqual(node.station_view_turn['request']['token'], token)

    def test_first_pick_command_steers_toward_selected_normal(self):
        tf = TransformStamped()
        tf.transform.rotation.w = 1.
        node = SimpleNamespace(operation='pick', align_point=None, tag_stamp=1.,
                               cfg={'docking_tolerance':.008},pick_side_room=.0195,pick_straight=False,
                               pick_turn_done=False,
                               field_target=lambda:('workpiece',{'yaw':0}),tf=Mock(),dock_safe=lambda _:True,
                               get_logger=Mock(),
                               docking={'position_tolerance':.05,'pick_distance':.344,'pick_lookahead':.05,'pick_straight_distance':.05,
                               'pick_max_speed':.035})
        node.tf.lookup_transform.return_value = tf
        node.yaw_pid = self.mission().field_dock.__globals__['YawPID']([.8,.3,.1])
        node.measured_yaw_rate = 0.
        node.get_clock = Mock()
        node.get_clock.return_value.now.return_value.nanoseconds = 0
        for dy in (.08,-.08,0.):
            with self.subTest(dy=dy):
                node.docking_error = lambda *_:(.3,dy,0.)
                self.mission().field_dock(node)
                np.testing.assert_allclose(node.pick_lookahead_odom,[.05,dy])
                self.assertGreater(node.dock_command.linear.x,0.)
                bearing = math.atan2(dy, .05)
                self.assertAlmostEqual(node.dock_command.linear.x, .035 * math.cos(bearing)**4)
                self.assertEqual(np.sign(node.dock_command.angular.z), np.sign(dy))

    def test_measured_pick_turn_matches_signed_error_once(self):
        mission = self.mission()
        for degrees in (-7.6, 7.6):
            node = object.__new__(mission)
            node.cfg = {'docking_tolerance': .008}
            node.docking = {'pick_distance': .344}
            node.active, node.pick_turn_done = True, False
            node.pick_side_room = .0195
            node.transition, node.get_logger, node.fail = Mock(), Mock(), Mock()
            self.assertTrue(node.align_stopped_pick(.004, .003, math.radians(degrees)))
            token = node.pick_turn_request['token']
            self.assertAlmostEqual(node.pick_turn_request['turn_deg'], degrees)
            node.course_stage = 'pick_turn'
            node.pick_turn_result(String(data=json.dumps(dict(token='previous', final_deg=0.))))
            self.assertFalse(node.pick_turn_done)
            result = String(data=json.dumps(dict(token=token, final_deg=degrees)))
            node.pick_turn_result(result)
            node.pick_turn_result(result)
            self.assertTrue(node.pick_turn_done)
            self.assertIsNone(node.pick_turn_request)
            self.assertFalse(node.align_stopped_pick(.004, .003, math.radians(1.4)))
            self.assertEqual([c.args for c in node.transition.call_args_list], [('pick_turn',), ('settle',)])

    def test_stopped_pick_within_one_degree_does_not_order_a_turn(self):
        node = SimpleNamespace(pick_turn_done=False, pick_side_room=.0195,
                               cfg={'docking_tolerance': .008}, transition=Mock())
        self.assertFalse(self.mission().align_stopped_pick(node, .004, .003, math.radians(1.)))
        node.transition.assert_not_called()

    def test_native_turn_reports_failure_before_arm_handoff(self):
        node = SimpleNamespace(active=True, course_stage='pick_turn', pick_turn_done=False,
                               pick_turn_request={'token':'current'}, get_logger=Mock(),
                               transition=Mock(), fail=Mock())
        self.mission().pick_turn_result(node, String(data='{"token":"current","error":"Active hazard"}'))
        self.assertEqual(node.mode, 'hold')
        node.fail.assert_called_once()
        node.transition.assert_not_called()
        self.assertFalse(node.pick_turn_done)

    def test_forward_alignment_converges_before_parking(self):
        mission = self.mission()
        for side in (-1, 1):
            with self.subTest(side=side):
                node = object.__new__(mission)
                node.real = True
                node.pick_turn_done = False
                node.operation, node.field_face, node.tag_stamp = 'pick', 0, 1.
                node.field_targets = {'workpiece': {'yaw': math.pi, 'position': [0., 0., .10]}}
                node.docking = dict(pick_distance=.344, pick_lookahead=.05, pick_straight_distance=.05, pick_max_speed=.035,
                                    position_tolerance=.05)
                node.cfg, node.pick_side_room = {'docking_tolerance': .008}, .0195
                node.pick_straight, node.measured_yaw_rate = False, 0.
                node.yaw_pid = mission.field_dock.__globals__['YawPID']([.8,.3,.1])
                node.transition, node.fail, node.get_logger, node.get_clock = (Mock() for _ in range(4))
                node.get_clock.return_value.now.return_value.nanoseconds = 0
                tf = TransformStamped()
                node.tf = Mock()
                node.tf.lookup_transform.return_value = tf
                node.dock_safe = lambda _: True
                x, y, yaw, dt = -.66, side*.045, side*.14, .15
                for step in range(160):
                    node.get_clock.return_value.now.return_value.nanoseconds = int(step*dt*1e9)
                    node.gyro_time = step * dt
                    tf.transform.translation.x, tf.transform.translation.y = x, y
                    tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw/2), math.cos(yaw/2)
                    node.field_dock()
                    node.fail.assert_not_called()
                    if node.mode == 'hold':
                        dx, dy, error = node.docking_error(node.field_targets['workpiece'],
                                                          mission.field_dock.__globals__['matrix'](tf))
                        if not node.align_stopped_pick(dx, dy, error):
                            break
                        if not node.pick_turn_done:
                            request = node.pick_turn_request.copy()
                            self.assertAlmostEqual(request['turn_deg'], -math.degrees(yaw))
                            yaw += math.radians(request['turn_deg'])
                            node.active, node.course_stage = True, 'pick_turn'
                            result = String(data=json.dumps(dict(token=request['token'], final_deg=request['turn_deg'])))
                            node.pick_turn_result(result)
                            node.pick_turn_result(result)
                            self.assertTrue(node.pick_turn_done)
                        continue
                    v, w = node.dock_command.linear.x, node.dock_command.angular.z
                    self.assertGreater(v, 0.)
                    if node.pick_straight:
                        self.assertEqual(w, 0.)
                    x += dt*v*math.cos(yaw+w*dt/2)
                    y += dt*v*math.sin(yaw+w*dt/2)
                    yaw += dt*w
                    node.measured_yaw_rate = w
                self.assertTrue(node.pick_straight)
                self.assertEqual([c.args for c in node.transition.call_args_list].count(('pick_turn',)), 1)
                self.assertLessEqual(dx, node.cfg['docking_tolerance'])
                self.assertLess(abs(y) + .344*abs(math.tan(yaw)), node.pick_side_room)

    def test_station_dispatches_on_ack_without_dwell_or_another_observation(self):
        client, target_pub = Mock(), Mock()
        target = {'yaw':0., 'position':[.34,0.,.08]}
        mission = SimpleNamespace(real=False, operation='pick', field_targets={'pickup_bowl':{'position':[.34,0.,.056]}}, station=None, speed=0., odom_time=1234e-9,
                                  arm_state={}, field_target=Mock(return_value=('workpiece',target)),
                                  target_pub=target_pub, arm_clients={'pick':client}, transition=Mock(),
                                  get_clock=Mock())
        mission.stopped_on_odometry = Mock(return_value=True)
        mission.uses_local_pick_realign = Mock(return_value=False)
        mission.tf = Mock()
        mission.tf.lookup_transform.return_value = TransformStamped()
        mission.tf.lookup_transform.return_value.transform.rotation.w = 1.
        mission.docking = {'position_tolerance': .05, 'pick_distance': .344}
        mission.pick_side_room = .0195
        mission.docking_error = Mock(return_value=(.003, -.002, math.radians(.7)))
        mission.align_stopped_pick = lambda *args: self.mission().align_stopped_pick(mission, *args)
        mission.pick_turn_done = False
        mission.cfg = {'docking_tolerance': .008}
        mission.get_logger = Mock()
        mission.get_clock.return_value.now.return_value.nanoseconds = 1234
        self.mission().field_step(mission,'settle')
        client.call_async.assert_not_called()
        self.assertNotIn('axis_heading', mission.station)
        mission.arm_state['target_stamp'] = 1234
        self.mission().field_step(mission,'settle')
        mission.field_target.assert_called_once()
        client.call_async.assert_called_once()
        mission.transition.assert_called_once_with('manipulate')

    def test_pending_field_step_does_not_expire_after_120_seconds(self):
        mission = SimpleNamespace(active=True, field=True, recovery=None, mode='hold', completed=['pick'],
                                  arm_time=3600., arm_state={}, traffic={'stop_required':False},
                                  course_stage='dock', stage_time=1., get_clock=Mock(), field_step=Mock(return_value=True),
                                  fail=Mock())
        mission.get_clock.return_value.now.return_value.nanoseconds = 3600 * 10**9
        mission.abort_check = None
        self.mission().step(mission)
        mission.fail.assert_not_called()
        mission.field_step.assert_called_once_with('dock')


class FieldApproachTests(unittest.TestCase):
    @staticmethod
    def manipulation():
        script = Path(__file__).resolve().parents[1] / 'scripts/course_manipulation.py'
        return run_path(str(script))['Manipulation']

    def test_cancel_only_own_pick_then_allow_manual_stow(self):
        from concurrent.futures import Future
        mission = run_path(str(Path(__file__).resolve().parents[1] /
                               'scripts/full_course_mission.py'))['CourseMission']
        node = object.__new__(mission)
        node.yaw_pid = node.mission_timer = Mock()
        node.clear_workstations()
        node.active = True
        node.cancel_owned_goal = node.get_logger = Mock()
        node.cancel_arm_goal = Mock()
        arm = object.__new__(self.manipulation())
        arm.real, arm.motion, arm.field = True, True, {'arm': {'travel': [0.] * 4}}
        arm.real_squeeze = .01
        arm.busy, arm.request, arm.payload = False, None, None
        arm.joints, arm.target = JointState(), {}
        arm.publish, arm.stop_pub, arm.get_logger, arm.arm = Mock(), Mock(), Mock(), Mock()
        pending = node.owned_arm_request = Future()
        pick = arm.start('pick', Trigger.Response())
        node.fail('base blocked')
        self.assertEqual(node.phase, 'failed')
        node.cancel_arm_goal.call_async.assert_not_called()
        pending.set_result(pick)
        cancel = node.cancel_arm_goal.call_async.call_args.args[0]
        self.assertEqual(arm.cancel_goal(cancel, CancelGoal.Response()).return_code,
                         CancelGoal.Response.ERROR_NONE)
        arm.request = None
        arm.run('pick')
        self.assertEqual((arm.phase, arm.error, arm.busy), ('canceled', '', False))
        self.assertEqual(arm.cancel_goal(cancel, CancelGoal.Response()).return_code,
                         CancelGoal.Response.ERROR_GOAL_TERMINATED)
        arm.target = None
        stow = arm.start('stow', Trigger.Response())
        self.assertTrue(stow.success)
        self.assertEqual(arm.cancel_goal(cancel, CancelGoal.Response()).return_code,
                         CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID)
        self.assertFalse(arm.aborted)
        arm.request = None
        arm.run('stow')
        self.assertEqual((arm.phase, node.phase), ('stowed', 'failed'))
        arm.arm.assert_called_once()
        arm.stop_pub.publish.assert_not_called()
        arm.arm.side_effect = RuntimeError('planning failed')
        arm.run('stow')
        self.assertEqual(arm.phase, 'failed')
        self.assertIn('planning failed', arm.error)
        arm.stop_pub.publish.assert_not_called()

    def test_field_travel_pose_fits_bumper_and_clears_front_camera(self):
        import yaml
        from tony_slam_arm.description import ARM_JOINTS
        from tony_slam_arm.geometry import CHASSIS_RADIUS

        root = Path(__file__).resolve().parents[1]
        task = yaml.safe_load((root / 'config/field_task.yaml').read_text())
        front = ET.parse(root / 'gazebo/front_camera.sdf').find('.//sensor')
        eye = np.fromstring(front.findtext('pose'), sep=' ')[:3]
        fov = float(front.findtext('camera/horizontal_fov'))
        aspect = int(front.findtext('camera/image/height')) / int(front.findtext('camera/image/width'))
        lower_slope = math.tan(fov / 2) * aspect
        model = CollisionModel(root, moving_gimbal=True)
        for opening in (.037, task['arm']['squeeze']):
            joints = dict(zip(ARM_JOINTS, task['arm']['travel']))
            joints.update(left_finger=opening, right_finger=-opening)
            frames = model.transforms(joints)
            solids = []
            for name, offset, _, _, corners in model.shapes:
                if name.startswith('px100/'):
                    transform = frames[name] @ offset
                    solids.append(corners @ transform[:3, :3].T + transform[:3, 3])
            if opening == task['arm']['squeeze']:
                # Both 50 mm plates, with margin for the grip offset at the stem.
                box = np.array(list(product((-.035, .035), repeat=3))) + [.008, 0., 0.]
                tcp = frames['px100/ee_gripper_link']
                solids.append(box @ tcp[:3, :3].T + tcp[:3, 3])
            points = np.concatenate(solids)
            self.assertLess(np.linalg.norm(points[:, :2], axis=1).max(), CHASSIS_RADIUS)
            delta = points - eye
            self.assertLess((delta[:, 2] + lower_slope * delta[:, 0]).max(), 0.)

            # In the tilting camera, keep the station centre visible during the approach.
            top = task['bowl']['height'] + (task['marker']['workpiece_height'] if opening == .037 else 0.)
            for bearing in np.deg2rad([-60, -30, 0, 30, 60]):
                for distance in (.30, task['docking']['pick_distance'], task['docking']['approach_distance']):
                    goal = np.array([distance * math.cos(bearing), distance * math.sin(bearing), top])
                    pitch = math.atan2(eye[2] - top, distance - eye[0])
                    frames = model.transforms(dict(joints, pan_tilt_yaw_joint=bearing, pan_tilt_pitch_joint=pitch))
                    camera = frames['camera_color_optical_frame'][:3, 3]
                    for corners in solids:
                        # The corners form an oriented box in meshgrid order. Intersect
                        # the finite sight segment with its three pairs of planes.
                        axes = corners[[4, 2, 1]] - corners[0]
                        axes /= np.linalg.norm(axes, axis=1)[:, None]
                        projected = corners @ axes.T
                        start = camera @ axes.T
                        direction = (goal - camera) @ axes.T
                        parallel = np.abs(direction) < 1e-10
                        lo, hi = projected.min(0) - start, projected.max(0) - start
                        if np.any(parallel & ((lo > 0.) | (hi < 0.))):
                            continue
                        a, b = lo[~parallel] / direction[~parallel], hi[~parallel] / direction[~parallel]
                        self.assertGreater(max(0., np.minimum(a,b).max()), min(1., np.maximum(a,b).min()))


    def test_pregrasp_and_grasp_are_level_with_a_tilted_base(self):
        arm = SimpleNamespace(joints=JointState(), finger_reach=.016, fk=Mock(
            return_value=Pose(position=Point(x=.065))))
        center = np.array([.344, .006, .084])
        recipe = {'grasp_tcp_offset': .017, 'grasp_height_offset': .005,
                  'pregrasp_plane_clearance': .003}
        up = Rotation.from_euler('y', .02).apply([0., 0., 1.])
        _, approach, grasp, normal, front = self.manipulation().grasp_poses(
            arm, center, recipe, up, Rotation.from_euler('z', np.pi / 4))

        self.assertEqual(approach.orientation, grasp.orientation)
        step = np.array([grasp.position.x - approach.position.x,
                         grasp.position.y - approach.position.y,
                         grasp.position.z - approach.position.z])
        q = approach.orientation
        axis = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply([1., 0., 0.])
        self.assertAlmostEqual(axis @ up, 0.)
        np.testing.assert_allclose(step, (step @ axis) * axis)
        p = np.array([approach.position.x, approach.position.y, approach.position.z])
        self.assertAlmostEqual(front - p @ normal - arm.finger_reach, .005)
        self.assertGreater(center @ normal - front, .034)

    def test_pregrasp_search_tries_both_pitch_limits_and_previews_leveling(self):
        mod = run_path(str(Path(__file__).resolve().parents[1]/'scripts/course_manipulation.py'))
        names = mod['JOINTS']
        level = Pose(position=Point(x=.3), orientation=Quaternion(w=1.))
        tested = []
        def ik(pose, yaw, seed):
            q = pose.orientation
            tested.append(round(Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz', degrees=True)[1]))
            if tested[-1] != -10:
                raise RuntimeError('infeasible')
            return [.1]*4
        js = JointState(name=names,position=[0.]*4)
        arm = SimpleNamespace(field={'arm':{'pregrasp_pitch_limit_deg':10.}},
                              joints=js,field_pregrasp_joints=ik,aborted=False,pregrasp_violation=None,
                              cfg={'velocity_scaling':.12},call=Mock())
        res = arm.call.return_value
        res.error_code.val, res.fraction = 1, 1.
        res.solution.joint_trajectory.joint_names = names
        res.solution.joint_trajectory.points = [SimpleNamespace(positions=[.2]*4)]
        candidates = list(mod['Manipulation'].pregrasp_candidates(arm, level, 0., [0.]*4, []))
        self.assertEqual(tested,[0,5,-5,10,-10])
        self.assertEqual(candidates,[([.1]*4,[.2]*4,-10.)])
        _, service, request = arm.call.call_args.args
        self.assertEqual(service,'/compute_cartesian_path')
        self.assertEqual(request.waypoints,[level])
        self.assertTrue(request.avoid_collisions)

    def test_visual_pregrasp_with_clear_sweep_inserts_without_another_motion(self):
        center = np.array([.34, 0., .08])
        rotation = Rotation.identity()
        recipe = {'alignment_clearance': .0015, 'pregrasp_plane_clearance': .003}
        metrics = dict(stem_left=.02, stem_right=.01, upper=.003, lower=.006,
                       height=.003, front=.01, travel=.04)
        arm = Mock(real=False, surveyed_field=False)
        arm.field_up.return_value = np.array([0., 0., 1.])
        arm.pick_candidate.return_value = recipe, [0.]*4
        arm.measured_alignment.return_value = center, rotation, metrics
        support = object()
        self.manipulation().visual_pickup(arm, center, rotation, recipe, support)
        arm.measured_alignment.assert_called_once()
        arm.base_insert.assert_called_once_with(center, rotation, .04, support)
        arm.arm.assert_called_once_with([0.]*4, 'pregrasp')
        arm.level_at_pregrasp.assert_not_called()

    def test_real_pregrasp_plans_waist_for_raised_straight_insertion(self):
        arm = Mock()
        arm.get_clock.return_value.now.return_value.nanoseconds = 10**9
        center = np.array([.34,.035,.095])
        rot = Rotation.identity()
        support = object()
        tcp = np.eye(4)
        tcp[:3,3] = [.28,0.,.08]
        base = np.eye(4)
        base[0,3] = .06
        fingers = []
        for sign,link in zip((1,-1), ('px100/left_finger_link','px100/right_finger_link')):
            frame = tcp.copy()
            frame[1,3] = sign*.025
            hull = frame[:3,3] + [[.007, 0., -.002], [.013, 0., .002]]
            fingers.append(dict(link=link, transform=frame, points=hull))
        arm.fresh_jaw_observation.return_value = dict(
            center=center, yaw=0., tcp_origin=tcp[:3,3], tcp_axis=tcp[:3,0], fingers=fingers)
        arm.joints = JointState(name=['waist','shoulder','elbow','wrist_angle'],position=[0.]*4)
        arm.waist_limits = (-math.pi, math.pi)
        arm.latest_transform.return_value = base
        def transforms(q):
            change = np.eye(4)
            change[:3,:3] = Rotation.from_euler('z', q['waist']).as_matrix()
            change[:3,3] = base[:3,3] - change[:3,:3] @ base[:3,3]
            return {'px100/ee_gripper_link':change@tcp,
                    **{f['link']:change@f['transform'] for f in fingers}}
        arm.arm_model.transforms.side_effect = transforms
        config = Path(__file__).resolve().parents[1] / "config/field_task.yaml"
        recipe = dict(pregrasp_seed=[0,1.69,-.42,-1.25], grasp_tcp_offset=.01,
                      grasp_rise=yaml.safe_load(config.read_text())["arm"]["grasp_rise"])
        def move(values, label, **kwargs):
            arm.joints.position = list(values) if label == 'pregrasp' else [*values, *arm.joints.position[1:]]
        arm.arm.side_effect = move
        self.manipulation().preset_visual_pickup(arm, center, rot, recipe, support, False)
        self.assertEqual(arm.arm.call_args_list[0].args, (recipe['pregrasp_seed'], 'pregrasp'))
        aligned = arm.arm.call_args_list[1]
        delta = aligned.args[0][0]
        self.assertGreater(delta, 0.)
        self.assertEqual(aligned.kwargs,dict(waist_only=True))
        arm.gimbal_move.assert_not_called()
        arm.fresh_jaw_observation.assert_called_once()
        travel = arm.base_insert.call_args.args[2]
        direction = np.array([math.cos(delta), math.sin(delta), 0.])
        lateral = np.array([-math.sin(delta), math.cos(delta), 0.])
        future_jaw = base[:3,3] + .23*direction + [travel, 0., .105]
        np.testing.assert_allclose(future_jaw[:2], center[:2])
        self.assertLess(abs((center-future_jaw) @ lateral), .025 - .005*np.abs(lateral).sum())
        self.assertEqual(arm.base_insert.call_args.kwargs, {'rise': .016})

    def test_straight_grasp_plan_uses_measured_waist_angle_and_aperture(self):
        ns = self.manipulation().preset_visual_pickup.__globals__
        alpha = math.radians(20.)
        axis = np.array([math.cos(alpha), math.sin(alpha), 0.])
        lateral = np.array([-math.sin(alpha), math.cos(alpha), 0.])
        jaw = np.array([.28, .02, .08])
        obs = {'tcp_axis': axis, 'fingers': [
            {'points': [jaw + s*.024*lateral + r*.003*axis for r in (1, -1)]} for s in (1, -1)]}
        center = jaw + [.050, .010, 0.]
        travel, angle, clearance = ns['straight_grasp_plan'](center, Rotation.identity(), jaw, obs)
        self.assertAlmostEqual(travel, .05 + .01*math.tan(alpha))
        self.assertAlmostEqual(angle, alpha)
        self.assertGreater(clearance, 0.)
        self.assertAlmostEqual((center - jaw - [travel,0.,0.]) @ axis, 0.)
        for unreachable in (jaw + [.05,.04,0.], jaw - [.01,0.,0.]):
            with self.assertRaises(ns['ArmPlanUnavailable']):
                ns['straight_grasp_plan'](unreachable, Rotation.identity(), jaw, obs)

    def test_preinsert_waist_servo_corrects_and_requires_a_second_camera_frame(self):
        cls = self.manipulation()
        recipe = dict(grasp_tcp_offset=.01, visual_waist_center_tolerance=.003)
        def observation(stamp, target_y):
            fingers = []
            for side in (1, -1):
                frame = np.eye(4)
                frame[:3,3] = [.28, side*.025, .10]
                points = frame[:3,3] + [[.006, 0., -.003], [.014, 0., .003]]
                fingers.append(dict(transform=frame, points=points))
            return dict(stamp=stamp, center=[.39, target_y, .10], yaw=0., fingers=fingers,
                        finger_source='rgbd', tcp_origin=[.28, 0., .10], tcp_axis=[1., 0., 0.])
        arm = Mock()
        arm.joints = JointState(name=['waist'], position=[0.])
        arm.waist_limits = (-1., 1.)
        arm.latest_transform.return_value = np.eye(4)
        arm.get_clock.return_value.now.return_value.nanoseconds = 1_000_000_000
        arm.fresh_jaw_observation.side_effect = [observation(1., .012), observation(2., .001)]
        center, _, travel = cls.visual_waist_servo(arm, recipe)
        self.assertAlmostEqual(center[1], .001)
        self.assertAlmostEqual(travel, .10)
        arm.arm.assert_called_once_with([math.radians(2.)], 'vision_correct', waist_only=True)
        self.assertEqual(arm.fresh_jaw_observation.call_args_list,
                         [call(source='rgbd'), call(source='rgbd')])

    def test_real_pick_uses_only_preinsert_camera_feedback(self):
        cls = self.manipulation()
        arm = Mock(real=True)
        recipe = dict(pregrasp_seed=[0., 1., 0., 0.], grasp_rise=.025)
        arm.joints = JointState(name=['waist','shoulder','elbow','wrist_angle'], position=recipe['pregrasp_seed'])
        arm.visual_waist_servo.side_effect = [('before','rot1',.10)]
        arm.base_insert.return_value = ('predicted','rot1')
        self.assertEqual(cls.preset_visual_pickup(arm, None, None, recipe, 'support', True), ('predicted','rot1'))
        assert [c for c in arm.mock_calls if c[0] in ('visual_waist_servo','base_insert')] == [
            call.visual_waist_servo(recipe), call.base_insert('before','rot1',.10,'support',rise=.025)]

    def test_grasp_centers_even_when_unchanged_waist_has_enough_clearance(self):
        ns = self.manipulation().preset_visual_pickup.__globals__
        tcp = np.array([.28, 0., .08])
        fingers = []
        for side in (1, -1):
            frame = np.eye(4)
            frame[:3,3] = tcp + [0., side*.025, 0.]
            fingers.append(dict(transform=frame, points=frame[:3,3] + [[.007,0.,-.005], [.013,0.,.005]]))
        obs = dict(tcp_origin=tcp, tcp_axis=[1.,0.,0.], fingers=fingers)
        pivot = np.array([.06,0.,0.])
        limits = (-1., 1.)
        center = np.array([.34,.013,.112])
        rotation = Rotation.identity()
        solve = ns['plan_waist_insertion']
        goal, (travel, yaw, clearance) = solve(center, rotation, obs, pivot, 0., limits, offset=.01, rise=.025)
        self.assertAlmostEqual(goal, math.asin(.013 / .23))
        self.assertAlmostEqual(yaw, goal)
        end = pivot[:2] + .23*np.array([math.cos(goal), math.sin(goal)]) + [travel, 0.]
        np.testing.assert_allclose(end, center[:2])
        self.assertGreater(clearance, .007)
        centered = center.copy()
        centered[1] = 0.
        self.assertEqual(solve(centered, rotation, obs, pivot, 0., limits, offset=.01, rise=.025)[0], 0.)
        with self.assertRaisesRegex(ns['ArmPlanUnavailable'], '高度重叠'):
            solve(center, rotation, obs, pivot, 0., limits, offset=.01, rise=0.)
        too_low = center - [0., 0., .04]
        with self.assertRaisesRegex(ns['ArmPlanUnavailable'], '高度重叠'):
            solve(too_low, rotation, obs, pivot, 0., limits, offset=.01, rise=.025)
        too_far_left = center + [0., .06, 0.]
        with self.assertRaisesRegex(ns['ArmPlanUnavailable'], '限位内无对中解'):
            solve(too_far_left, rotation, obs, pivot, 0., (-.01, .01), offset=.01, rise=.025)
        for finger in fingers:
            finger['points'][:, 0] -= .02
        with self.assertRaisesRegex(ns['ArmPlanUnavailable'], '进深重叠'):
            solve(center, rotation, obs, pivot, 0., limits, offset=.01, rise=.025)

    def test_raised_insertion_with_the_course_model_and_finger_meshes(self):
        from scipy.spatial import ConvexHull
        from tony_slam_arm.finger_vision import FINGER_LINKS, finger_surfaces
        ns = self.manipulation().preset_visual_pickup.__globals__
        root = Path(__file__).resolve().parents[1]
        spec = yaml.safe_load((root / 'config/field_task.yaml').read_text())
        recipe = spec['arm']
        opened = yaml.safe_load((root / 'config/full_course.yaml').read_text())['manipulation']['open']
        model = CollisionModel(root, moving_gimbal=True)
        q = dict(zip(ns['JOINTS'], recipe['pregrasp_seed']), left_finger=opened, right_finger=-opened)
        frames = model.transforms(q)
        fingers = []
        for link, points in zip(FINGER_LINKS, finger_surfaces(root)):
            distal = points[points[:, 0] >= 0.]
            hull = distal[ConvexHull(distal).vertices]
            frame = frames[link]
            fingers.append(dict(transform=frame, points=hull @ frame[:3,:3].T + frame[:3,3]))
        tcp = frames[ns['TCP']]
        obs = dict(tcp_origin=tcp[:3,3], tcp_axis=tcp[:3,0], fingers=fingers)
        pivot = frames['px100/shoulder_link'][:3,3]
        height = spec['bowl']['height'] + spec['marker']['workpiece_height']/2
        goals = []
        for side in (1, -1):
            stem = np.array([.364, side*.05, height])
            goal, (advance, _, clearance) = ns['plan_waist_insertion'](
                stem, Rotation.identity(), obs, pivot, q['waist'], (-math.pi, math.pi),
                offset=recipe['grasp_tcp_offset'], rise=recipe['grasp_rise'])
            self.assertGreater(side*goal, 0.)
            self.assertGreater(advance, 0.)
            self.assertGreater(clearance, 0.)
            goals.append(goal)
        self.assertAlmostEqual(goals[0], -goals[1])

    def test_pickup_unreachable_returns_attempt_only_after_stow(self):
        cls = self.manipulation()
        ns = cls.preset_visual_pickup.__globals__
        arm = Mock(target={'local_pick_realign': True, 'stamp': 123})
        arm.arm.side_effect = [ns['ArmPlanUnavailable']('暂无法收臂'), None]
        with self.assertRaisesRegex(ns['RedockRequired'], '目标不可达'):
            cls.handoff_unreachable_pick(arm, ns['ArmPlanUnavailable']('超出夹指'), {'travel':[0.]*4})
        self.assertEqual(arm.pick_realign_stamp, 123)
        self.assertEqual(arm.arm.call_count, 2)

    def test_cartesian_rise_succeeds_before_base_request_and_uses_static_objects(self):
        cls = self.manipulation()
        msg = cls.base_insert.__globals__
        support = msg['CollisionObject'](id='field_support')
        support.primitives.append(msg['SolidPrimitive'](type=3, dimensions=[.01, .0775]))
        support.primitive_poses.append(Pose(position=Point(x=.34, z=.03), orientation=Quaternion(w=1.)))
        cfg_dir = Path(__file__).resolve().parents[1] / 'config'
        field = yaml.safe_load((cfg_dir / 'field_task.yaml').read_text())
        cfg = yaml.safe_load((cfg_dir / 'full_course.yaml').read_text())['manipulation']
        sample = JointState(name=msg['JOINTS'], position=[0.]*4)
        arm = Mock(joints=sample, sdk_joints=sample, real=True, cfg=cfg, field=field,
                   insert_request=None, insert_ack=None)
        arm.cartesian_arm.side_effect = lambda *args, **kwargs: cls.cartesian_arm(arm, *args, **kwargs)
        arm.resumable_arm.side_effect = lambda *args: cls.resumable_arm(arm, *args)
        arm.grasp_joint_sample.side_effect = lambda: cls.grasp_joint_sample(arm)
        arm.confirm_grasp_height.side_effect = lambda z: cls.confirm_grasp_height(arm, z)
        arm.feedback_available.return_value = True
        start = Pose(position=Point(x=.27, y=.02, z=.08), orientation=Quaternion(w=1.))
        def fk(state, *, sdk):
            self.assertTrue(sdk)
            result = deepcopy(start)
            result.position.z += state.position[1]
            return result
        arm.fk.side_effect = fk
        workpiece = msg['CollisionObject'](id='field_workpiece')
        walls = msg['CollisionObject'](id='observed_walls')
        arm.field_object.return_value = workpiece
        arm.surrounding_walls.return_value = walls
        arm.call.return_value.error_code.val = 1
        arm.call.return_value.fraction = 1.
        travel = np.eye(4)
        travel[0, 3] = -.08
        arm.latest_transform.side_effect = [np.eye(4), travel]
        arm.get_clock.return_value.now.return_value.nanoseconds = 42
        arm.station_translation.side_effect = lambda *args: cls.station_translation(arm, *args)
        events = []
        def execute(trajectory, label):
            self.assertEqual(arm.phase, 'grasp_rise')
            self.assertEqual(label, 'grasp_rise')
            self.assertIs(trajectory, arm.call.return_value.solution)
            self.assertIsNone(arm.insert_request)
            arm.station_translation.assert_not_called()
            events.append('action success')
        new_measurements = iter([.014, .017])
        arm.stable_grasp_sample.side_effect = lambda: arm.sdk_joints
        def until(done):
            if arm.phase == 'grasp_rise_readback':
                self.assertFalse(done())
                self.assertIsNone(arm.insert_request)
                arm.station_translation.assert_not_called()
                dz = next(new_measurements)
                arm.sdk_joints = JointState(header=Header(stamp=Time(sec=len(events))),
                                            name=msg['JOINTS'], position=[0., dz, 0., 0.])
                events.append(('measured rise', dz))
                self.assertTrue(done())
                return
            self.assertEqual(arm.phase, 'base_insert')
            self.assertEqual(arm.insert_request['goal'], [.08, 0.])
            events.append('base requested')
            self.assertFalse(done())
            arm.insert_ack = '42'
            self.assertTrue(done())
        arm.execute_arm.side_effect = execute
        arm.until.side_effect = until
        arm.gimbal_move.side_effect = lambda op: events.append(op)
        scenes = []
        arm.apply.side_effect = lambda objects: scenes.append(deepcopy(objects))
        cls.base_insert(arm, np.array([.35, .02, .08]), Rotation.identity(), .08, support,
                        rise=field['arm']['grasp_rise'])
        _, service, req = arm.call.call_args.args
        self.assertEqual(service, '/compute_cartesian_path')
        expected = deepcopy(start)
        expected.position.z += .016
        self.assertEqual(req.waypoints, [expected])
        self.assertTrue(req.avoid_collisions)
        arm.require_stationary.assert_called_once()
        arm.station_translation.assert_called_once_with(.08, 'base_insert')
        arm.correct_grasp_wrist.assert_called_once()
        arm.stable_grasp_sample.assert_called_once()
        self.assertAlmostEqual(arm.correct_grasp_wrist.call_args.args[1], .096)
        self.assertEqual(events, ['action success', ('measured rise', .014),
                                  ('measured rise', .017), 'base requested'])
        self.assertIsNone(arm.insert_request)
        self.assertEqual(len(scenes), 2)
        self.assertEqual(req.max_velocity_scaling_factor, .90)
        self.assertEqual(req.max_acceleration_scaling_factor, .90)
        cls.base_insert.__globals__['plan_field_cartesian'](arm, JointState(), start, 'lifting')
        normal_req = arm.call.call_args.args[2]
        self.assertEqual(normal_req.max_velocity_scaling_factor, .45)
        self.assertEqual(normal_req.max_acceleration_scaling_factor, .45)
        self.assertEqual([o.id for o in scenes[0]], ['field_support', 'field_workpiece', 'observed_walls'])
        self.assertAlmostEqual(scenes[0][0].primitive_poses[0].position.x, .34)
        self.assertEqual(list(scenes[0][0].primitives[0].dimensions), [.01, .0775])
        self.assertAlmostEqual(scenes[1][0].primitive_poses[0].position.x, .26)

    def test_failed_or_canceled_rise_never_requests_base_translation(self):
        cls = self.manipulation()
        trajectory = object()
        for error in ('path incomplete', 'execution aborted', 'canceled after acceptance'):
            with self.subTest(error=error):
                arm = Mock(joints=JointState(), field={'arm': {'grasp_rise_scaling': .90}},
                           cfg={'velocity_scaling': .45}, insert_request=None)
                arm.fk.return_value = Pose(orientation=Quaternion(w=1.))
                arm.cartesian_arm.side_effect = lambda *a, **kw: cls.cartesian_arm(arm, *a, **kw)
                arm.resumable_arm.side_effect = lambda *a: cls.resumable_arm(arm, *a)
                arm.execute_arm.side_effect = RuntimeError(error)
                arm.call.return_value.fraction = .5 if error == 'path incomplete' else 1.
                arm.call.return_value.error_code.val = 1
                arm.call.return_value.solution = trajectory
                with self.assertRaisesRegex(RuntimeError, error):
                    cls.base_insert(arm, np.zeros(3), Rotation.identity(), .05, Mock(), rise=.025)
                if error == 'path incomplete':
                    arm.execute_arm.assert_not_called()
                else:
                    arm.execute_arm.assert_called_once_with(trajectory, 'grasp_rise')
                arm.station_translation.assert_not_called()
                self.assertIsNone(arm.insert_request)

    def test_accepted_cartesian_action_waits_for_successful_terminal_result(self):
        from action_msgs.msg import GoalStatus
        from moveit_msgs.msg import RobotTrajectory
        cls = self.manipulation()
        for status, code in ((GoalStatus.STATUS_SUCCEEDED, 1),
                             (GoalStatus.STATUS_CANCELED, 1),
                             (GoalStatus.STATUS_ABORTED, -4)):
            with self.subTest(status=status, code=code):
                arm = Mock(field=True, real=True, insert_request=None)
                from trajectory_msgs.msg import JointTrajectoryPoint
                path = RobotTrajectory()
                path.joint_trajectory.joint_names = ['waist', 'shoulder', 'elbow', 'wrist_angle']
                path.joint_trajectory.points = [JointTrajectoryPoint(positions=[0., 1., 0., -1.])]
                arm.send_arm_trajectory.side_effect = lambda *a: cls.send_arm_trajectory(arm, *a)
                arm.feedback_available.return_value = True
                arm.execute.server_is_ready.return_value = True
                handle = arm.wait.return_value
                handle.accepted = True
                pending = handle.get_result_async.return_value
                pending.done.return_value = False
                pending.result.return_value.status = status
                pending.result.return_value.result.error_code.val = code
                def until(done, **kwargs):
                    if not done():
                        self.assertIsNone(arm.insert_request)
                        self.assertTrue(handle.accepted)
                        pending.done.return_value = True
                        self.assertTrue(done())
                arm.until.side_effect = until
                if status == GoalStatus.STATUS_SUCCEEDED:
                    cls.execute_arm(arm, path, 'grasp_rise')
                else:
                    with self.assertRaisesRegex(RuntimeError, 'grasp_rise: execution failed'):
                        cls.execute_arm(arm, path, 'grasp_rise')
                self.assertIsNone(arm.rise_endpoint)
                pending.result.assert_called_once()

    def test_height_readback_recovers_with_unchanged_encoders_after_fk_interrupt(self):
        cls = self.manipulation()
        names = cls.base_insert.__globals__['JOINTS']
        for real, source in ((True, 'sdk_joints'), (False, 'joints')):
            with self.subTest(real=real):
                arm = Mock(real=real, field={'arm': {'grasp_rise_tolerance': .002}},
                           insert_request=None)
                arm.get_clock.return_value.now.return_value.nanoseconds = 1
                setattr(arm, source, JointState(name=names, position=[0.]*4))
                arm.grasp_joint_sample.side_effect = lambda: cls.grasp_joint_sample(arm)
                arm.feedback_available.return_value = True
                def new_measurement(done):
                    self.assertFalse(done())
                    setattr(arm, source, JointState(header=Header(stamp=Time(sec=1)), name=names, position=[.1]*4))
                    self.assertTrue(done())
                def lost_while_computing(state, *, sdk):
                    self.assertEqual(sdk, real)
                    arm.feedback_available.return_value = False
                    return Pose(position=Point(z=.105))
                def recover(_):
                    self.assertIsNone(arm.insert_request)
                    arm.feedback_available.return_value = True
                arm.fk.side_effect = lost_while_computing
                arm.await_arm_feedback.side_effect = recover
                arm.until.side_effect = new_measurement
                cls.confirm_grasp_height(arm, .105)
                self.assertEqual(arm.until.call_count, 2)
                arm.fk.assert_called_once()

    def test_wrist_needs_three_continuous_seconds_after_motion_or_feedback_gap(self):
        cls = self.manipulation()
        names = cls.stable_grasp_sample.__globals__['JOINTS']
        recipe = yaml.safe_load((Path(__file__).resolve().parents[1]/'config/field_task.yaml').read_text())
        for reason, expected in [('steady', 30), ('motion', 46), ('gap', 50),
                                 ('restart', 45), ('backlog', 45)]:
            with self.subTest(reason=reason), patch('time.monotonic_ns') as mono:
                arm = Mock(real=True, field=recipe, hardware_epoch=0)
                arm.feedback_available.return_value = True
                arm.grasp_joint_sample.return_value = None
                ticks = iter(i for i in range(51) if not (reason=='gap' and 15<=i<20))
                def step(done):
                    i = next(ticks)
                    sec, ns = divmod(1000000000+i*100000000, 10**9)
                    q = .004 if reason=='motion' and i==15 else 0.
                    if reason=='restart' and i==15:
                        arm.hardware_epoch += 1
                    arm.grasp_joint_sample.return_value = JointState(
                        header=Header(stamp=Time(sec=sec,nanosec=ns)), name=names, position=[0.,q,0.,0.])
                    arm.get_clock.return_value.now.return_value.nanoseconds = 1000000000+i*100000000
                    mono.return_value = (max(i-15,0) if reason=='backlog' else i)*100000000
                    self.assertTrue(done())
                arm.until.side_effect = step
                stamp = cls.stable_grasp_sample(arm).header.stamp
                self.assertEqual(stamp.sec*10**9 + stamp.nanosec, 1000000000+expected*100000000)

    def test_recheck_settled_height_before_each_wrist_command(self):
        cls = self.manipulation()
        names = cls.confirm_grasp_height.__globals__['JOINTS']
        def sample(z):
            return JointState(name=names, position=[0.,0.,0.,z])
        for heights, targets in [([.016], []), ([.013,.019,.016], [.013,.019])]:
            arm = Mock(real=False, field={'arm': {'grasp_rise_tolerance': .002, 'grasp_wrist_attempts': 3}})
            arm.grasp_joint_sample.side_effect = lambda: sample(.010)
            arm.feedback_available.return_value = True
            arm.stable_grasp_sample.side_effect = [sample(z) for z in heights]
            arm.fk.side_effect = lambda state, sdk: Pose(position=Point(z=state.position[-1]))
            cls.confirm_grasp_height(arm, .016)
            self.assertEqual(arm.stable_grasp_sample.call_count, len(heights))
            self.assertEqual([c.args[0]['wrist_angle'] for c in arm.correct_grasp_wrist.call_args_list], targets)

    def test_wrist_only_height_correction_both_signs_and_reach_limit(self):
        from moveit_msgs.msg import RobotTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint
        cls = self.manipulation()
        ns = cls.plan_arm.__globals__
        model = CollisionModel(Path(__file__).resolve().parents[1], moving_gimbal=True)
        positions = dict(waist=.03, shoulder=1.57, elbow=-.4, wrist_angle=-1.17)
        height = model.transforms(positions)[ns['TCP']][2, 3]
        for dz in (-.005, -.002, .002, .005):
            target = ns['wrist_height_target'](model, positions, height+dz, -1.17, math.radians(10))
            self.assertLess((target+1.17)*dz, 0.)
            measured = model.transforms(dict(positions, wrist_angle=target))[ns['TCP']][2, 3]
            self.assertAlmostEqual(measured, height+dz)
            arm = Mock(arm_model=model, field={'arm': {'grasp_wrist_limit_deg': 10.}},
                       joints=JointState(name=list(positions), position=list(positions.values())),
                       cfg={'velocity_scaling': .45})
            arm.plan_arm.side_effect = lambda *a, **kw: cls.plan_arm(arm,*a,**kw)
            plan = arm.call.return_value.motion_plan_response
            plan.error_code.val = 1
            plan.trajectory = RobotTrajectory()
            path = plan.trajectory.joint_trajectory
            path.joint_names = ['wrist_angle']
            path.points = [JointTrajectoryPoint(positions=[target], velocities=[.03])]
            cls.correct_grasp_wrist(arm, positions, height+dz, -1.17)
            req = arm.call.call_args.args[2].motion_plan_request
            self.assertEqual(req.group_name, 'pick_wrist')
            self.assertAlmostEqual(req.goal_constraints[0].joint_constraints[0].position, target)
            self.assertEqual(list(path.points[0].positions), [.03, 1.57, -.4, target])
            self.assertEqual(list(path.points[0].velocities), [0., 0., 0., .03])
            arm.execute_arm.assert_called_once_with(plan.trajectory, 'grasp_wrist')
        with self.assertRaises(ns['ArmPlanUnavailable']):
            ns['wrist_height_target'](model, positions, height+.1, -1.17, math.radians(10))

    def test_sdk_fk_uses_only_model_arm_joints(self):
        cls = self.manipulation()
        arm = Mock()
        arm.call.return_value.error_code.val = 1
        arm.call.return_value.pose_stamped = [SimpleNamespace(pose=Pose())]
        sample = JointState(name=['gripper', 'elbow', 'waist', 'wrist_angle', 'shoulder'],
                            position=[9., 3., 1., 4., 2.])
        cls.fk(arm, sample, sdk=True)
        state = arm.call.call_args.args[2].robot_state.joint_state
        self.assertEqual(state.name, ['waist', 'shoulder', 'elbow', 'wrist_angle'])
        self.assertEqual(list(state.position), [1., 2., 3., 4.])
        self.assertIn('gripper', sample.name)

    def test_interrupted_rise_resumes_to_original_height_at_rise_scaling(self):
        cls = self.manipulation()
        ns = cls.base_insert.__globals__
        arm = Mock(joints=JointState(name=ns['JOINTS'], position=[0.]*4),
                   cfg={'velocity_scaling': .45}, field={'arm': {'grasp_rise_scaling': .90}},
                   insert_request=None)
        arm.fk.return_value = Pose(position=Point(z=.08), orientation=Quaternion(w=1.))
        support = ns['CollisionObject'](primitive_poses=[Pose()])
        arm.station_translation.return_value = np.eye(4)
        arm.cartesian_arm.side_effect = lambda *a, **kw: cls.cartesian_arm(arm, *a, **kw)
        arm.resumable_arm.side_effect = lambda *a: cls.resumable_arm(arm, *a)
        def feedback_recovered(_):
            self.assertIsNone(arm.insert_request)
            arm.station_translation.assert_not_called()
            if arm.execute_arm.call_count:
                arm.joints = JointState(name=ns['JOINTS'], position=[.1]*4)
        arm.await_arm_feedback.side_effect = feedback_recovered
        arm.execute_arm.side_effect = [ns['ArmFeedbackInterrupted']('expired'), None]
        arm.call.return_value.error_code.val = 1
        arm.call.return_value.fraction = 1.
        cls.base_insert(arm, np.zeros(3), Rotation.identity(), .05, support, rise=.025)
        first, retry = [c.args[2] for c in arm.call.call_args_list]
        self.assertAlmostEqual(first.waypoints[0].position.z, .105)
        self.assertEqual(retry.waypoints, first.waypoints)
        self.assertEqual(list(retry.start_state.joint_state.position), [.1]*4)
        self.assertEqual(retry.max_velocity_scaling_factor, .90)
        self.assertEqual(retry.max_acceleration_scaling_factor, .90)
        arm.station_translation.assert_called_once_with(.05, 'base_insert')

    def test_sdk_interruption_replans_from_latest_joints_without_advancing_stage(self):
        cls = self.manipulation()
        interrupt = cls.arm.__globals__['ArmFeedbackInterrupted']
        arm = Mock(joints='original encoders')
        plans = []
        def wait(_):
            if plans:
                arm.joints = 'restored encoders'
        def plan():
            plans.append(arm.joints)
            return arm.joints
        arm.await_arm_feedback.side_effect = wait
        arm.execute_arm.side_effect = [interrupt('feedback expired'), None]
        self.assertEqual(cls.resumable_arm(arm, 'pregrasp', plan), 'restored encoders')
        self.assertEqual(plans, ['original encoders', 'restored encoders'])
        self.assertEqual([c.args for c in arm.execute_arm.call_args_list],
                         [('original encoders', 'pregrasp'), ('restored encoders', 'pregrasp')])

    def test_sdk_validity_rejects_duplicate_and_incomplete_feedback(self):
        cls = self.manipulation()
        namespace = cls.on_sdk_joints.__globals__
        arm = SimpleNamespace(sdk_receipt=0., sdk_stamp=-1)
        valid = JointState(name=namespace['JOINTS'], position=[0.]*4)
        valid.header.stamp.sec = 9
        with patch.object(namespace['time'], 'monotonic', return_value=1.):
            cls.on_sdk_joints(arm, valid)
        with patch.object(namespace['time'], 'monotonic', return_value=1.2):
            cls.on_sdk_joints(arm, valid)
            invalid = JointState(name=['waist'], position=[0.])
            invalid.header.stamp.sec = 10
            cls.on_sdk_joints(arm, invalid)
        self.assertEqual(arm.sdk_receipt, 1.)
        self.assertEqual(arm.sdk_stamp, 9_000_000_000)
        self.assertIs(arm.sdk_joints, valid)

    def test_hardware_claim_readiness_needs_all_four_available_position_interfaces(self):
        cls = self.manipulation()
        fn = cls.poll_arm_claim.__globals__['four_position_interfaces_claimed']
        interfaces = [SimpleNamespace(name=f'{joint}/position', is_available=True, is_claimed=True)
                      for joint in cls.arm.__globals__['JOINTS']]
        row = SimpleNamespace(name='InterbotixArm', state=SimpleNamespace(label='active'),
                              command_interfaces=interfaces)
        self.assertTrue(fn([row]))
        interfaces[1].is_claimed = False
        self.assertFalse(fn([row]))
        interfaces[1].is_claimed = True
        row.state.label = 'unconfigured'
        self.assertFalse(fn([row]))

    def test_idle_feedback_recovery_waits_for_fresh_sdk_and_stationary_odom(self):
        cls = self.manipulation()
        arm = Mock(hardware_ready=False, sdk_receipt=9., feedback_recovery_pending=None,
                   feedback_retry_at=0., velocity=.03, odom_time=10.)
        arm.get_clock.return_value.now.return_value.nanoseconds = 10_000_000_000
        with patch.object(cls.poll_feedback_recovery.__globals__['time'], 'monotonic', return_value=10.):
            cls.poll_feedback_recovery(arm)
            arm.feedback_recovery.call_async.assert_not_called()
            arm.sdk_receipt = 9.9
            cls.poll_feedback_recovery(arm)
            arm.feedback_recovery.call_async.assert_not_called()
            arm.velocity = 0.
            cls.poll_feedback_recovery(arm)
        arm.feedback_recovery.call_async.assert_called_once()
        self.assertEqual(arm.feedback_recovery_pending, (arm.feedback_recovery.call_async.return_value, 10.))

    def test_waist_solution_holds_other_three_axes_at_every_jtc_point(self):
        from moveit_msgs.msg import RobotTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint
        module = self.manipulation().arm.__globals__
        traj = RobotTrajectory()
        traj.joint_trajectory.joint_names = ['waist']
        traj.joint_trajectory.points = [JointTrajectoryPoint(positions=[q], velocities=[.02])
                                        for q in (0.,-.03,-.06)]
        state = JointState(name=['elbow','waist','wrist_angle','shoulder'],
                           position=[-.42,0.,-1.25,1.69])
        module['hold_other_arm_axes'](traj,state)
        for point, q in zip(traj.joint_trajectory.points,(0.,-.03,-.06)):
            self.assertEqual(list(point.positions),[q,1.69,-.42,-1.25])
            self.assertEqual(list(point.velocities),[.02,0.,0.,0.])

    def test_tilted_gripper_levels_in_place_under_front_boundary(self):
        q = Rotation.from_euler('y', .33).as_quat()
        position = Point(x=.26,y=.001,z=.08)
        arm = SimpleNamespace(joints=JointState(), cfg={'velocity_scaling':.12}, publish=Mock(),
                              field_up=lambda:np.array([0., 0., 1.]), execute_arm=Mock(),
                              fk=lambda _:Pose(position=position,orientation=Quaternion(
                                  x=q[0],y=q[1],z=q[2],w=q[3])), call=Mock())
        result = arm.call.return_value
        result.error_code.val, result.fraction = 1, 1.
        cls = self.manipulation()
        arm.await_arm_feedback = Mock()
        arm.resumable_arm = cls.resumable_arm.__get__(arm)
        arm.cartesian_arm = cls.cartesian_arm.__get__(arm)
        cls.level_at_pregrasp(arm)
        request = arm.call.call_args.args[-1]
        self.assertTrue(request.avoid_collisions)
        self.assertEqual(request.waypoints[0].position, position)
        self.assertEqual(request.waypoints[0].orientation, Quaternion(w=1.))
        arm.execute_arm.assert_called_once_with(result.solution,'leveling')

    def test_field_action_wait_has_no_deadline_and_returns_actual_result(self):
        arm = SimpleNamespace(field=True, until=Mock())
        future = Mock()
        result = self.manipulation().wait(arm,future,timeout=.001)
        arm.until.assert_called_once_with(future.done,abortable=True,deadline=None)
        self.assertIs(result,future.result.return_value)

    def test_alignment_requires_post_motion_tag_with_ordered_tf_fingers(self):
        module = run_path(str(Path(__file__).resolve().parents[1]/'scripts/course_manipulation.py'))
        arm = SimpleNamespace(require_stationary=Mock(),get_clock=Mock(),grasp_observation=None)
        arm.get_clock.return_value.now.return_value.nanoseconds = 10**9
        class Observed(Exception):
            pass
        def check(predicate):
            left,right = [{'link':name} for name in module['FINGER_LINKS']]
            obs = dict(stamp=2., frame='base_link', fingers=[left, right], finger_source='tf',
                       tcp_origin=[.2, 0., .1], tcp_axis=[1., 0., 0.])
            for change in [dict(stamp=1.), dict(frame='odom'), dict(finger_source='image'),
                           dict(fingers=[right]), dict(fingers=[right, left])]:
                arm.grasp_observation = {**obs, **change}
                self.assertFalse(predicate(), change)
            arm.grasp_observation = obs
            self.assertTrue(predicate())
            raise Observed
        arm.until = check
        with self.assertRaises(Observed):
            module['Manipulation'].measured_alignment(arm,None,None)

    def test_arm_feedback_near_front_plane_updates_state_without_stopping(self):
        arm = SimpleNamespace(field=True, pregrasp_boundary=(np.array([1., 0., 0.]), .30),
                              pregrasp_violation=None, arm_links={'finger'},
                              arm_model=Mock(), stop_pub=Mock(), get_clock=Mock())
        arm.get_clock.return_value.now.return_value.nanoseconds = 2_000_000_000
        joints = JointState(name=['waist', 'shoulder', 'elbow', 'wrist_angle',
                                  'left_finger', 'right_finger'], position=[0.] * 6)
        arm.arm_model.forward_extent.return_value = .2995
        self.manipulation().on_joints(arm, joints)
        self.assertIs(arm.joints, joints)
        arm.stop_pub.publish.assert_not_called()

    def test_partial_straight_insertion_is_never_executed(self):
        settled = Pose(position=Point(x=.267, y=.002, z=.081),
                       orientation=Quaternion(w=1.))
        arm = SimpleNamespace(joints=JointState(), cfg={'velocity_scaling': .12},
                              require_stationary=Mock(), publish=Mock(), execute_arm=Mock(),
                              field_up=lambda: np.array([0., 0., 1.]), get_logger=Mock(),
                              fk=Mock(return_value=settled))
        arm.call = Mock(return_value=SimpleNamespace(
            error_code=SimpleNamespace(val=1), fraction=.75))
        cls = self.manipulation()
        arm.await_arm_feedback = Mock()
        arm.resumable_arm = cls.resumable_arm.__get__(arm)
        arm.cartesian_arm = cls.cartesian_arm.__get__(arm)

        with self.assertRaisesRegex(RuntimeError, '75.0%'):
            cls.field_insert(arm, Pose(position=Point(x=.307, y=.001, z=.08)))

        _, service, request = arm.call.call_args.args
        self.assertEqual(service, '/compute_cartesian_path')
        self.assertTrue(request.avoid_collisions)
        self.assertEqual(request.waypoints[0],
                         Pose(position=Point(x=.307, y=.002, z=.081), orientation=settled.orientation))
        arm.execute_arm.assert_not_called()


class FieldGimbalTrackingTests(unittest.TestCase):
    def test_insert_view_points_down_even_if_tag_projection_is_level(self):
        gimbal = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/course_gimbal.py'))['CourseGimbal']
        node = SimpleNamespace(real=True, angles=np.zeros(2), cfg={'angle_limit':1., 'search_pitch':.28},
                               pick_tag_odom=np.ones(3), aim_at_odom=Mock(return_value=np.array([.1, 0.])),
                               point_to=AsyncMock(return_value=SimpleNamespace(success=True)),
                               insertion_view=False, station_goal=np.zeros(2))
        asyncio.run(gimbal.observe_insert(node, None, SimpleNamespace()))
        np.testing.assert_allclose(node.point_to.call_args.args[0], [.1, .28])
        np.testing.assert_allclose(node.command, [.1, .28])
        self.assertTrue(node.insertion_view)
        self.assertIsNone(node.station_goal)
        asyncio.run(gimbal.look_up(node, None, SimpleNamespace()))
        self.assertFalse(node.insertion_view)
        np.testing.assert_allclose(node.point_to.call_args.args[0], [0., 0.])

    def test_station_scan_stays_within_gimbal_travel(self):
        cls = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/course_gimbal.py'))['CourseGimbal']
        node = SimpleNamespace(scan_started=None, scan_station='place',
                               cfg={'angle_limit': 1., 'rate_limit': .4, 'search_pitch': .28})
        commands = [cls.scan_direction(node, now) for now in (5., 7.5, 12.5, 15., 1.)]
        np.testing.assert_allclose(commands, [[0., .28], [-1., .28], [1., .28], [0., .28], [0., .28]])

    def test_alignment_uses_tag_stamp_tf_independently_of_debug_image(self):
        module = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/course_gimbal.py'))
        inspect = module['CourseGimbal'].inspect_grasp
        links, tcp = module['FINGER_LINKS'], 'px100/ee_gripper_link'
        stamp = rclpy.time.Time(seconds=2)
        frames = {}
        for index, link in enumerate((*links, tcp)):
            frame = TransformStamped().transform
            frame.translation.x = .2
            frame.translation.y = .025 * index
            frame.translation.z = .1
            # Rotate +X to +Y; ignoring rotation would misplace the hull and TCP axis.
            frame.rotation.z = frame.rotation.w = np.sqrt(.5)
            frames[link] = frame

        def lookup(base, link, when):
            self.assertEqual((base, when), ('base_link', stamp))
            if link not in frames:
                raise module['TransformException'](link)
            return frames[link]

        hull = np.array([[.01, .002, 0.]])
        node = SimpleNamespace(tf=SimpleNamespace(lookup_transform=lookup), hulls=[hull, hull],
                               surfaces=[hull, hull], overlay=Mock(), grasp_obs=Mock(), metrics={},
                               marker={'workpiece_height':.05})
        camera, top, rotation = np.eye(4), np.array([.35, 0., .125]), np.eye(3)
        node.overlay.get_subscription_count.return_value = 0
        match = Mock()
        with patch.dict(inspect.__globals__, match_finger=match):
            inspect(node, stamp, None, None, None, None, camera, top, rotation, None)
            match.assert_not_called()
            observation = json.loads(node.grasp_obs.publish.call_args.args[0].data)
            self.assertEqual((observation['stamp'], observation['frame'], observation['finger_source']),
                             (2., 'base_link', 'tf'))
            np.testing.assert_allclose(observation['center'], [.35, 0., .1])
            np.testing.assert_allclose(observation['tcp_origin'], [.2, .05, .1])
            np.testing.assert_allclose(observation['tcp_axis'], [0., 1., 0.], atol=1e-12)
            self.assertEqual([f['link'] for f in observation['fingers']], list(links))
            for index, finger in enumerate(observation['fingers']):
                np.testing.assert_allclose(finger['points'], [[.198, .01+.025*index, .1]])

            node.overlay.get_subscription_count.return_value = 1
            gray = np.zeros((50, 50), np.uint8)
            quad = np.array([[2, 2], [8, 2], [8, 8], [2, 8]])
            # Even a large optical registration offset can only affect the display.
            optical_match = (np.full(3, .05), np.array([[10, 10]]), 1.)
            for detected in ([], [optical_match], [optical_match, optical_match]):
                node.grasp_obs.publish.reset_mock()
                match.reset_mock()
                match.side_effect = [*detected, *([None] * (2-len(detected)))]
                inspect(node, stamp, None, gray, np.ones_like(gray, dtype=float),
                        np.eye(3), camera, top, rotation, quad)
                self.assertEqual(match.call_count, 2)
                node.grasp_obs.publish.assert_called_once()
                payload = json.loads(node.grasp_obs.publish.call_args.args[0].data)
                self.assertEqual(payload['fingers'], observation['fingers'])

            node.overlay.get_subscription_count.return_value = 0
            node.real, node.arm_phase = True, 'vision_align'
            for fits, expected in (([optical_match, None], ['tf']),
                                   ([optical_match]*2, ['tf','rgbd'])):
                node.grasp_obs.publish.reset_mock()
                match.side_effect = fits
                inspect(node, stamp, None, gray, np.ones_like(gray, dtype=float),
                        np.eye(3), camera, top, rotation, quad)
                observations = [json.loads(c.args[0].data) for c in node.grasp_obs.publish.call_args_list]
                self.assertEqual([o['finger_source'] for o in observations], expected)
                if expected[-1] == 'rgbd':
                    np.testing.assert_allclose(observations[-1]['fingers'][0]['points'], [[.248,.06,.15]])
            node.arm_phase = 'base_insert'
            node.finger_model = Mock()
            node.info = SimpleNamespace(d=[])
            node.grasp_obs.publish.reset_mock()
            match.reset_mock()
            model_match = (np.array([1.,0.,0.]), (.198,.180),
                           [np.array([[10,10]]),np.array([[20,20]])])
            with patch.dict(inspect.__globals__, trained_finger_edges=Mock(return_value=model_match)):
                inspect(node, stamp, None, gray, np.ones_like(gray, dtype=float),
                        np.eye(3), camera, top, rotation, quad, bgr=np.zeros((50,50,3),np.uint8))
            match.assert_not_called()
            obs = json.loads(node.grasp_obs.publish.call_args.args[0].data)
            self.assertEqual((obs['finger_source'],obs['finger_method']), ('rgbd','trained'))
            np.testing.assert_allclose([f['points'][0][0] for f in obs['fingers']], [.198,.180])
            node.grasp_obs.publish.reset_mock()
            with patch.dict(inspect.__globals__, trained_finger_edges=Mock(return_value=None),
                            fingertip_edges=Mock(return_value=model_match)):
                inspect(node, stamp, None, gray, np.ones_like(gray, dtype=float),
                        np.eye(3), camera, top, rotation, quad, bgr=np.zeros((50,50,3),np.uint8))
            match.assert_not_called()
            obs = json.loads(node.grasp_obs.publish.call_args.args[0].data)
            self.assertEqual((obs['finger_source'], obs['finger_method']), ('rgbd', 'tips'))
            for link in (*links, tcp):
                saved = frames.pop(link)
                node.grasp_obs.publish.reset_mock()
                inspect(node, stamp, None, None, None, None, camera, top, rotation, None)
                node.grasp_obs.publish.assert_not_called()
                frames[link] = saved

    def test_gimbal_aims_at_cached_square_even_with_an_old_tag(self):
        cls = run_path(str(Path(__file__).resolve().parents[1]/'scripts/course_gimbal.py'))['CourseGimbal']
        transform = TransformStamped()
        transform.transform.rotation.w = 1.
        node = SimpleNamespace(find_square=True, square_hint=[-.2,.3,1.], place=False,
                               bowl_hint=None, samples=[(0., np.ones(3), None)], angles=np.zeros(2), tf=Mock())
        node.tf.lookup_transform.return_value = transform
        np.testing.assert_allclose(cls.remembered_direction(node), [np.arctan(.2), np.arctan(.3)])
        node.bowl_hint = [.1,.2,1.]
        np.testing.assert_allclose(cls.remembered_direction(node), [-np.arctan(.1), np.arctan(.2)])
        node.bowl_hint = None
        node.square_hint = None
        self.assertIsNone(cls.remembered_direction(node))

    def test_pickup_search_uses_only_fresh_frame_even_when_cache_has_targets(self):
        cls = FieldDockingTests.mission()
        node = SimpleNamespace(run_id='test', active=False, phase='idle', course_stage='outer',
            arm_state={}, worksite_view_odom=Mock(), gimbal_observation_timeout=.4,
            observation=None, field_targets={'pickup_bowl': {'position': [9., 9., 9.]},
                                             'pick_tape': {'position': [8., 8., 8.]}})
        ns = cls.pickup_camera_view.__globals__
        with patch.dict(ns, ros_seconds=lambda _: 10.):
            state = cls.pickup_camera_view(node, False)
            self.assertTrue(state['gimbal_home'])
            self.assertIsNone(state['gimbal_scan_station'])
            self.assertFalse(state['gimbal_track'])
            node.active, node.phase, node.course_stage = True, 'running', 'pick_handoff'
            node.observation = dict(stamp=9.8, frame='odom', observing_base=[-.5, .0], objects={
                'bowl': {'position': [.1, .2, 1.]},
                'tapes': [{'position': [5., 5., 1.]}, {'position': [-.1, .1, 1.]}],
                'workpiece': {'position': [.1, .2, 1.1]}})
            state = cls.pickup_camera_view(node, True)
            self.assertEqual(state['gimbal_bowl'], [.1, .2, 1.])
            self.assertEqual(state['gimbal_square'], [-.1, .1, 1.])
            self.assertEqual(state['gimbal_pick_tag'], [.1, .2, 1.1])
            for observation in (dict(stamp=9.4, frame='odom', objects=node.observation['objects']),
                                dict(stamp=10., frame='odom', objects={})):
                node.observation = observation
                state = cls.pickup_camera_view(node, True)
                self.assertIsNone(state['gimbal_bowl'])
                self.assertIsNone(state['gimbal_square'])
                self.assertIsNone(state['gimbal_pick_tag'])
                self.assertEqual(state['gimbal_scan_station'], 'pick')
            node.worksite_view_odom.assert_not_called()
            node.course_stage = 'manipulate'
            self.assertIsNone(cls.pickup_camera_view(node, True)['gimbal_scan_station'])
            node.course_stage = 'place_handoff'
            self.assertEqual(cls.pickup_camera_view(node, False), {})

    def test_gimbal_live_pickup_chooses_tag_bowl_or_tape_but_not_old_positions(self):
        cls = run_path(str(Path(__file__).resolve().parents[1]/'scripts/course_gimbal.py'))['CourseGimbal']
        tf = Mock()
        pose = TransformStamped()
        pose.transform.rotation.w = 1.
        def lookup(target, source, stamp):
            if target == 'map':
                raise TransformException('No map transform')
            return pose
        tf.lookup_transform.side_effect = lookup
        goal = np.array([.2, .1])
        node = SimpleNamespace(tf=tf, angles=np.zeros(2), pick_since=0., cfg={'observation_timeout': .4},
                               marker={'workpiece_height': .05}, last_image_stamp=9.9, image_goal=goal,
                               live_pick_stamp=10.2, live_pick_tag=[.2, .0, .975], bowl_hint=[.3, .1, 1.],
                               square_hint=[.23, .09, 1.], pick_square=np.array([.23, .09, 1.]),
                               samples=[(9.9, [.2, 0., .975], None)], pick_hint={'position': [9., 9., 1.]})
        name, angle = cls.live_pickup_direction(node, 10.)
        self.assertEqual(name, 'tag')
        np.testing.assert_array_equal(angle, goal)
        name, angle = cls.live_pickup_direction(node, 10.4)
        self.assertEqual(name, 'tag')  # Fresh RGB-D tag beats an old RGB frame.
        np.testing.assert_allclose(angle, [-np.arctan(.2), 0.])
        np.testing.assert_allclose(node.pick_tag_odom, [.2, 0., 1.])
        node.live_pick_tag = None
        # With no fresh tag we reproject its recorded odom point, rather
        # than letting the current bowl replace the pick target.
        self.assertEqual(cls.live_pickup_direction(node, 10.4), (None, None))
        node.aim_at_odom = lambda p, **kw: cls.aim_at_odom(node, p, **kw)
        np.testing.assert_allclose(cls.pickup_focus_direction(node), [-np.arctan(.2), 0.])
        node.pick_tag_odom = None  # A new run with no tag can follow bowl or tape.
        for field, label, x, y in (('live_pick_tag', 'bowl', .3, .1),
                                   ('bowl_hint', 'tape', .23, .09)):
            setattr(node, field, None)
            name, angle = cls.live_pickup_direction(node, 10.4)
            self.assertEqual(name, label)
            np.testing.assert_allclose(angle, [-np.arctan(x), np.arctan2(y, np.hypot(1., x))])
        self.assertEqual(cls.live_pickup_direction(node, 10.7), (None, None))
        node.square_hint = None
        self.assertEqual(cls.live_pickup_direction(node, 10.4), (None, None))

    def test_visible_tag_controls_gimbal_without_square_or_matching_depth(self):
        cls = run_path(str(Path(__file__).resolve().parents[1]/'scripts/course_gimbal.py'))['CourseGimbal']
        goal = np.array([.35, .42])
        node = SimpleNamespace(cfg={'observation_timeout': .4}, pick_since=9.,
                               image_goal=goal, last_image_stamp=10., live_pick_stamp=9.7,
                               square_hint=None, pick_square=None, live_pick_tag=None,
                               bowl_hint=None, samples=[], tf=Mock())
        for square in (None, np.zeros(3)):
            node.pick_square = square
            kind, command = cls.live_pickup_direction(node, 10.1)
            self.assertEqual(kind, 'tag')
            np.testing.assert_array_equal(command, goal)
        node.tf.lookup_transform.assert_not_called()
        self.assertEqual(cls.live_pickup_direction(node, 10.5), (None, None))

    def test_visible_bowl_controls_gimbal_before_tape_or_tag(self):
        cls = run_path(str(Path(__file__).resolve().parents[1]/'scripts/course_gimbal.py'))['CourseGimbal']
        tf = TransformStamped()
        tf.transform.rotation.w = 1.
        node = SimpleNamespace(cfg={'observation_timeout': .4}, pick_since=9.,
                               image_goal=None, last_image_stamp=10., live_pick_stamp=10.,
                               square_hint=None, pick_square=None, live_pick_tag=None,
                               bowl_hint=[.2, .1, 1.], samples=[], tf=Mock(), angles=np.zeros(2))
        node.tf.lookup_transform.return_value = tf
        kind, command = cls.live_pickup_direction(node, 10.1)
        self.assertEqual(kind, 'bowl')
        np.testing.assert_allclose(command, [-np.arctan(.2), np.arctan2(.1, np.hypot(1., .2))])
        node.image_goal = np.array([.1, .2])
        kind, command = cls.live_pickup_direction(node, 10.1)
        self.assertEqual(kind, 'tag')
        np.testing.assert_allclose(command, [.1, .2])

    def test_lost_pickup_tag_is_reprojected_from_map_after_turn(self):
        cls = run_path(str(Path(__file__).resolve().parents[1]/'scripts/course_gimbal.py'))['CourseGimbal']
        map_from_odom = TransformStamped()
        map_from_odom.transform.rotation.w = 1.
        map_from_odom.transform.translation.x = 2.
        camera_from_map = TransformStamped()
        camera_from_map.transform.rotation.w = 1.
        camera_from_map.transform.translation.x = -2.2
        node = SimpleNamespace(tf=Mock(), angles=np.zeros(2), pick_since=0.,
                               cfg={'observation_timeout': .4}, marker={'workpiece_height': .05},
                               live_pick_stamp=10., live_pick_tag=[.2, 0., .975], bowl_hint=None,
                               square_hint=None, pick_square=None, image_goal=None, samples=[])
        node.tf.lookup_transform.side_effect = [map_from_odom, camera_from_map, camera_from_map]
        node.aim_at_odom = lambda p, **kw: cls.aim_at_odom(node, p, **kw)
        name, _ = cls.live_pickup_direction(node, 10.)
        self.assertEqual(name, 'tag')
        self.assertIsNone(node.pick_square)
        np.testing.assert_allclose(node.pick_tag_map, [2.2, 0., 1.])
        self.assertEqual(cls.live_pickup_direction(node, 11.), (None, None))
        rotation = camera_from_map.transform.rotation
        rotation.y, rotation.w = np.sin(.25), np.cos(.25)
        camera_from_map.transform.translation.x = -2.2 * np.cos(.5)
        camera_from_map.transform.translation.z = 2.2 * np.sin(.5)
        np.testing.assert_allclose(cls.pickup_focus_direction(node), [-.5, 0.], atol=1.e-9)
        self.assertEqual(node.tf.lookup_transform.call_args.args[1], 'map')

    def test_real_gimbal_never_sends_upward_pitch_even_for_legacy_arm_preset(self):
        gimbal = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/course_gimbal.py'))['CourseGimbal']
        node = SimpleNamespace(real=True, cfg={'angle_limit': np.pi/3, 'rate_limit': .4},
                               commands=Mock(), command_type=SimpleNamespace, get_logger=Mock(),
                               home_real=AsyncMock(return_value=SimpleNamespace(success=True)))
        request = SimpleNamespace(success=False)
        node.point_to = lambda target, response: gimbal.point_to(node, target, response)
        asyncio.run(gimbal.look_up(node, None, request))
        np.testing.assert_allclose(node.home_real.await_args.args[1], [0., 0.])
        asyncio.run(gimbal.point_to(node, np.array([.25, -.45]), request))
        np.testing.assert_allclose(node.home_real.await_args.args[1], [.25, 0.])
        gimbal.aim_real(node, np.array([.25, -.45]))
        self.assertEqual(node.commands.publish.call_args.args[0].pitch, 0.)
        gimbal.aim_real(node, np.array([0., .4]))
        self.assertAlmostEqual(node.commands.publish.call_args.args[0].pitch, math.degrees(.4))

    def test_real_pickup_camera_points_down_when_searching_and_clamps_negative_tag_goal(self):
        gimbal = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/course_gimbal.py'))['CourseGimbal']
        node = SimpleNamespace(real=True, motion=True, pick_epoch=None, live_pickup=False, samples=[],
                               images=[], observe=Mock(), angles=np.array([.1, -.25]), command=None,
                               velocities=np.zeros(2), image_goal=None, last_image_stamp=None,
                               homing=False, status=Mock(), info=None, joint_time=10., scan_station=None,
                               scan_started=None, aim_stamp=None, last_real_command=None, aim_real=Mock(),
                               cfg={'angle_limit': 1., 'search_pitch': .28, 'rate_limit': .4,
                                    'observation_timeout': .4})
        state = dict(stage='pickup_view_search', gimbal_live_pickup=True, gimbal_track=True,
                     gimbal_pick_run='test', gimbal_scan_disabled=True)
        with patch.dict(gimbal.update.__globals__, ros_seconds=lambda _: 10.):
            gimbal.mission(node, String(data=json.dumps(state)))
            gimbal.update(node)
            np.testing.assert_allclose(node.aim_real.call_args.args[0], [.1, .28])
            node.image_goal, node.last_image_stamp = np.array([.13, -.36]), 10.
            gimbal.update(node)
        np.testing.assert_allclose(node.aim_real.call_args.args[0], [.13, 0.])
        self.assertIn('requested_pitch=-20.63', node.aim_source)

    def test_pickup_sweep_locks_station_during_dropouts_until_next_run(self):
        gimbal = run_path(str(Path(__file__).resolve().parents[1]/'scripts/course_gimbal.py'))['CourseGimbal']
        clock = Mock()
        transform = TransformStamped()
        transform.transform.rotation.w = 1.
        node = SimpleNamespace(pick_epoch=None, live_pickup=False, samples=[], real=True, motion=True, images=[], observe=Mock(),
            angles=np.array([.4, .28]), command=np.array([.4, .28]), velocities=np.zeros(2),
            image_goal=None, last_image_stamp=None, homing=False, status=Mock(), tf=Mock(), info=None,
            marker={'workpiece_height': .05},
            joint_time=5., get_clock=lambda:clock, scan_station=None,
            cfg={'angle_limit': 1., 'search_pitch': .28, 'rate_limit': .4, 'observation_timeout': .4},
            scan_started=None, aim_stamp=None, last_real_command=None, aim_real=Mock())
        node.tf.lookup_transform.return_value = transform
        node.aim_at_odom = lambda p, **kw: gimbal.aim_at_odom(node, p, **kw)
        node.scan_direction = lambda now: gimbal.scan_direction(node, now)
        pan = np.arctan2(.25, np.cos(.28))
        tilt = np.arctan2(np.sin(.28), np.hypot(.25, np.cos(.28)))
        for t, detection, hints, name, command in (
                (5., None, {}, 'scan', [.4, .28]),
                (5.25, None, {}, 'scan', [.3, .28]),
                (5.30, None, {'gimbal_square': [.25, 0., 1.]}, 'tape', [.4-pan, tilt]),
                (5.35, None, {'gimbal_bowl': [.25, 0., 1.]}, 'bowl', [.4-pan, tilt]),
                (5.40, np.array([.6, .28]), {'gimbal_pick_tag': [.25, 0., .975]}, 'tag', [.6, .28]),
                (5.45, None, {}, 'pickup_hold', [.4-pan, tilt]),
                (7.70, None, {}, 'pickup_hold', [.4-pan, tilt]),
                (8., None, {}, 'scan', [.4, .28])):
            clock.now.return_value.nanoseconds = round(t*1e9)
            node.joint_time = node.last_image_stamp = t
            node.image_goal = detection
            gimbal.mission(node, String(data=json.dumps(
                dict(gimbal_live_pickup=True, gimbal_track=True, gimbal_scan_station='pick',
                     gimbal_pick_run='first' if t < 8. else 'second', gimbal_pick_observation_stamp=t, **hints))))
            gimbal.update(node)
            state = json.loads(node.status.publish.call_args.args[0].data)
            self.assertEqual(state['target'], name)
            self.assertEqual(state['visible'], name not in ('scan', 'pickup_hold'))
            np.testing.assert_allclose(node.aim_real.call_args.args[0], command)
        self.assertEqual(node.aim_real.call_count, 6)
        # A stored map position must give way to a fresh sweep after restore.
        node.pick_reacquire = True
        node.pick_search_pitch = .51
        node.pick_square = np.array([.25, 0., 0.])
        node.last_pick_view = np.array([.8, .3])
        node.pick_tag_map = np.array([.25, 0., 1.])
        node.scan_direction = lambda now, **kw: gimbal.scan_direction(node, now, **kw)
        for t, hints, target in (
                (8.2, {}, 'scan'),
                (8.3, {'gimbal_pick_tag': [.25, 0., .975]}, 'tag')):
            clock.now.return_value.nanoseconds = round(t*1e9)
            node.joint_time = t
            gimbal.mission(node, String(data=json.dumps(dict(
                gimbal_live_pickup=True, gimbal_track=True, gimbal_pick_run='second',
                gimbal_pick_observation_stamp=t, arm={'phase': 'vision_align'}, **hints))))
            gimbal.update(node)
            self.assertEqual(json.loads(node.status.publish.call_args.args[0].data)['target'], target)
            if target == 'scan':
                self.assertAlmostEqual(node.aim_real.call_args.args[0][1], .51)

    def test_restore_observation_from_raised_view_after_base_moves(self):
        gimbal = run_path(str(Path(__file__).resolve().parents[1]/'scripts/course_gimbal.py'))['CourseGimbal']
        pitch = -np.pi / 3
        # Odom X forward, Y left, Z up; optical X right, Y down, Z forward.
        rotation = np.array([[0., -1., 0.], [-np.sin(pitch), 0., -np.cos(pitch)],
                             [np.cos(pitch), 0., -np.sin(pitch)]])
        camera_position = np.array([.12, .06, .45])
        camera = np.eye(4)
        camera[:3, :3] = rotation
        camera[:3, 3] = -rotation @ camera_position
        target = np.array([.46, -.04, .08])
        self.assertLess((camera @ [*target, 1.])[2], 0.)  # Outside the raised camera's FOV.
        node = SimpleNamespace(angles=np.array([0., pitch]), saved_view=np.array([0., .3]),
            pick_focus_odom=target, live_pickup=True, tf=Mock(), cfg={'angle_limit': np.pi/3},
            point_to=AsyncMock(return_value=SimpleNamespace(success=True)))
        node.aim_at_odom = lambda p, **kw: gimbal.aim_at_odom(node, p, **kw)
        with patch.dict(gimbal.restore_view.__globals__, matrix=lambda _: camera, ros_seconds=lambda _: 20.):
            asyncio.run(gimbal.restore_view(node, None, SimpleNamespace()))
        dx, dy, dz = target - camera_position
        expected = [np.arctan2(dy, dx), np.arctan2(-dz, np.hypot(dx, dy))]
        np.testing.assert_allclose(node.point_to.await_args.args[0], expected)
        self.assertIsNone(node.station_goal)
        self.assertEqual(node.pick_since, 20.)
        self.assertTrue(node.pick_reacquire)

    def test_place_aims_at_bowl_top_despite_old_pickup_tag(self):
        cls = run_path(str(Path(__file__).resolve().parents[1]/'scripts/course_gimbal.py'))['CourseGimbal']
        pose = TransformStamped()
        pose.transform.rotation.w = 1.
        node = SimpleNamespace(place=True, bowl_hint=[.1,.2,1.], angles=np.zeros(2),
                               samples=[(0., np.ones(3), None)], tf=Mock())
        node.tf.lookup_transform.return_value = pose
        np.testing.assert_allclose(cls.remembered_direction(node), [-np.arctan(.1), np.arctan(.2)])

    def test_bowl_inspection_status_serializes_before_and_after_alignment(self):
        gimbal = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/course_gimbal.py'))['CourseGimbal']
        clock = Mock()
        clock.now.return_value.nanoseconds = 2_000_000_000
        node = SimpleNamespace(live_pickup=False, pick_epoch=None, real=False, images=[], observe=Mock(), angles=np.zeros(2), command=np.zeros(2),
                               image_goal=np.array([.4, 0.]), homing=False, joint_time=2.,
                               cfg={'angle_limit':1., 'rate_limit':.4, 'deadband_pixels':8},
                               info=SimpleNamespace(k=[500.,0.,0.,0.,500.]), commands=Mock(), status=Mock(),
                               last_image_stamp=2., velocities=np.zeros(2), trajectory=Mock(),
                               aim_stamp=None, scan_station=None, get_clock=lambda:clock)
        gimbal.mission(node, String(data=json.dumps(dict(gimbal_track=True, gimbal_bowl=[.4,0.,.056]))))
        for offset, stamp, expected in [(.4,2.,False), (0.,2.,False), (0.,2.1,True)]:
            node.image_goal = np.array([offset,.015])
            node.angles[1] = .015
            node.last_image_stamp = stamp
            gimbal.update(node)
            state = json.loads(node.status.publish.call_args.args[0].data)
            self.assertIs(state['inspected'], expected)
            self.assertAlmostEqual(node.trajectory.call_args.args[0][0], min(.02,offset))
            self.assertEqual(node.trajectory.call_args.args[0][1], .015)

    def test_hold_view_uses_measured_angles_until_pick_or_place_is_done(self):
        cls = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/course_gimbal.py'))['CourseGimbal']
        for pick, phases in (
                (True, ('pregrasp', 'vision_align', 'vision_correct', 'grasp_rise',
                        'base_insert', 'lifting', 'carry_pose')),
                (False, ('placing', 'place_vision_align', 'place_waist', 'place_insert',
                         'release_retreat', 'retracting', 'stowing'))):
            measured = np.array([-.07, .62])
            node = SimpleNamespace(real=True, motion=True, live_pickup=pick, place=not pick,
                angles=measured.copy(), command=np.zeros(2), station_goal=None, pick_epoch=None,
                homing=False, joint_time=1., velocities=np.zeros(2), images=[], scan_station=None,
                get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=2_000_000_000)),
                cfg={'angle_limit':1.0472, 'rate_limit':.40}, status=Mock(), observe=Mock(),
                last_image_stamp=2., image_goal=np.array([.35,.23]), commands=Mock(), aim_real=Mock(),
                bowl_observation=None, bowl_pixel_error=None, get_logger=Mock())
            self.assertFalse(cls.hold_view(node, None, Trigger.Response()).success)
            self.assertIsNone(node.station_goal)
            node.joint_time = 2.
            self.assertTrue(cls.hold_view(node, None, Trigger.Response()).success)
            node.angles[1] += .001
            for phase in phases:
                cls.mission(node, String(data=json.dumps(dict(stage='manipulate', gimbal_track=True,
                    gimbal_hold=pick, gimbal_place=not pick, gimbal_live_pickup=pick, arm={'phase':phase}))))
                cls.update(node)
                np.testing.assert_allclose(node.command, measured)
                if phase in ('vision_align', 'base_insert'):
                    self.assertTrue(node.inspect)
                    self.assertTrue(json.loads(node.status.publish.call_args.args[0].data)['visible'])
            self.assertEqual(node.observe.call_count, len(phases))
            node.aim_real.assert_called_once()
            np.testing.assert_allclose(node.aim_real.call_args.args[0], measured)
            node.point_to = AsyncMock(return_value=Trigger.Response(success=True))
            asyncio.run(cls.home(node, None, Trigger.Response()))
            np.testing.assert_array_equal(node.point_to.call_args.args[0], np.zeros(2))

    def test_visible_tag_centres_when_view_is_not_latched(self):
        gimbal = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/course_gimbal.py'))['CourseGimbal']
        for phase in ('pregrasp', 'leveling', 'vision_align', 'vision_correct', 'base_insert', 'grasp', 'lifting'):
            with self.subTest(phase=phase):
                measured = np.array([-.72, .66])
                node = SimpleNamespace(live_pickup=False, pick_epoch=None, real=False, images=[], observe=Mock(), angles=measured, command=measured.copy(),
                        image_goal=measured+[.5,.09], homing=False, joint_time=2.,
                        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=2_000_000_000)),
                        cfg={'angle_limit':1.0472, 'rate_limit':.40}, commands=Mock(), status=Mock(),
                        last_image_stamp=1., velocities=np.zeros(2), scan_station=None)
                node.trajectory = lambda angles, duration:gimbal.trajectory(node,angles,duration)
                gimbal.mission(node, String(data=json.dumps({
                    'gimbal_track':True, 'gimbal_hold':True,'arm':{'phase':phase,'pickup_prepared':True}})))
                if phase == 'base_insert':
                    self.assertTrue(node.inspect)
                gimbal.update(node)
                positions = node.commands.publish.call_args.args[0].points[0].positions
                np.testing.assert_allclose(positions, measured if phase in ('grasp','lifting')
                                           else measured+[.02,.02])


class FieldReleaseTests(unittest.TestCase):
    def test_open_loop_close_dispatches_both_targets_without_reading_motion_or_contact(self):
        clients = [Mock(), Mock()]
        arm = SimpleNamespace(real=False, field=True, grippers=clients, cfg={'max_effort': 1.},
                              wait=lambda future: future.result(),
                              until=lambda predicate, **kwargs: self.assertTrue(predicate()))
        FieldApproachTests.manipulation().grip(arm, .009, wait_for_motion=False)
        for client, expected in zip(clients, (.009, -.009)):
            goal, = client.send_goal_async.call_args.args
            self.assertEqual(goal.command.position, expected)
            client.send_goal_async.return_value.result.return_value.get_result_async.assert_not_called()

    def test_pick_holds_observation_angle_until_travel(self):
        arm = Mock(real=True, visual_grasp=True)
        arm.field = {'arm': {'travel': [.1]*4, 'lift_height': .1},
                     'marker': {'workpiece_height': .05}, 'bowl': {'height': .056, 'diameter': .155}}
        arm.cfg = {'open': .037}
        arm.real_squeeze = .015
        arm.target = {'frame': 'odom', 'stage': 'pick', 'stamp': 1,
                      'objects': {'workpiece': {'position': [.34,0.,.08], 'yaw': 0.}}}
        arm.latest_transform.return_value = np.eye(4)
        arm.joints = JointState(name=['waist','shoulder','elbow','wrist_angle'], position=[0.]*4)
        arm.fk.return_value = Pose(orientation=Quaternion(w=1.))
        arm.visual_pickup.side_effect = lambda center, rotation, *args, **kwargs: (center, rotation)
        arm.retreat_for_preset.side_effect = lambda center, rotation, *args: (center, rotation)
        arm.field_object.return_value = FieldApproachTests.manipulation().run_field.__globals__['CollisionObject']()
        FieldApproachTests.manipulation().run_field(arm, 'pick')
        sequence = [(name, args[0] if name == 'gimbal_move' else name)
                    for name, args, _ in arm.method_calls
                    if name in ('gimbal_move', 'visual_pickup', 'field_lift', 'arm')]
        self.assertEqual(sequence, [('gimbal_move','hold_view'), ('visual_pickup','visual_pickup'),
                                    ('field_lift','field_lift'),
                                    ('arm','arm'), ('gimbal_move','home')])
        arm.arm.assert_called_once_with(arm.field['arm']['travel'], 'carry_pose')

    def test_place_lowers_inserts_measured_distance_then_opens_and_retreats(self):
        arm = Mock(real=True)
        arm.visual_grasp = True
        arm.field = {'docking': {'place_straight_distance': .10},
                     'arm': {'release_retreat_distance': .15, 'opening_effort': 2.,
                             'retract': [0.]*4, 'travel': [.1]*4},
                     'marker': {'workpiece_height': .05}, 'bowl': {'height': .056, 'diameter': .155}}
        arm.cfg = {'open': .037}
        arm.target = {'frame': 'odom', 'stage': 'place', 'objects': {'bowl': {'position': [.31, 0., .056]}}}
        from scipy.spatial.transform import Rotation
        arm.latest_transform.return_value = np.eye(4)
        arm.payload = [.29, .02, .08]
        arm.payload_rotation = Rotation.identity()
        change = np.eye(4)
        change[:3, :3] = Rotation.from_euler('z', .1).as_matrix()
        change[:3, 3] = [.15, .01, 0.]
        advance = np.eye(4)
        advance[0,3] = -.073
        arm.align_place_waist.return_value = .073
        arm.station_translation.side_effect = [advance, change]
        FieldApproachTests.manipulation().run_field(arm, 'place')
        calls = [(name, args, kw) for name, args, kw in arm.mock_calls
                 if name in ('lower_placement', 'align_place_waist', 'grip', 'station_translation', 'arm')]
        self.assertEqual([name for name, _, _ in calls],
                         ['lower_placement', 'align_place_waist', 'station_translation', 'grip', 'station_translation', 'arm', 'arm'])
        self.assertEqual(calls[2][1], (.073, 'place_insert'))
        self.assertEqual(calls[3][1], (.037,))
        self.assertEqual(calls[4][1], (-.15, 'release_retreat'))
        self.assertEqual([args[1] for _, args, _ in calls[5:]], ['retracting', 'stowing'])
        center, rotation = arm.field_object.call_args.args
        np.testing.assert_allclose(center, (change @ [.29, .02, .08, 1.])[:3])
        np.testing.assert_allclose(rotation.as_matrix(), change[:3,:3])
        self.assertIn(arm.field_object.return_value, arm.apply.call_args_list[-2].args[0])
        self.assertIsNone(arm.pick_paths)
        sequence = [(c[0], c.args[0] if c[0] == 'gimbal_move' else c.args[1])
                    for c in arm.method_calls if c[0] in ('gimbal_move', 'arm')]
        self.assertEqual(sequence, [('gimbal_move','hold_view'), ('arm','retracting'),
                                    ('arm','stowing'), ('gimbal_move','home')])
        self.assertEqual(arm.phase, 'released')

    def test_place_vision_rechecks_bowl_after_waist_motion(self):
        cls = FieldApproachTests.manipulation()
        ns = cls.align_place_waist.__globals__
        arm = Mock()
        arm.field = {'arm': {'visual_waist_center_tolerance': .003}}
        arm.joints = JointState(name=['waist'], position=[0.])
        arm.payload, arm.waist_limits = [0., 0., 0.], (-1.,1.)
        arm.get_clock.return_value.now.return_value.nanoseconds = 10
        frame = np.eye(4)
        frame[0,3] = .3
        arm.arm_model.transforms.return_value = {ns['TCP']: frame,'px100/shoulder_link':np.eye(4)}
        arm.fresh_place_center.side_effect = [np.array([.4,.02,.055]),np.array([.367,.001,.055])]
        support = ns['CollisionObject'](primitive_poses=[Pose()])
        self.assertAlmostEqual(cls.align_place_waist(arm, support), .067)
        arm.gimbal_move.assert_not_called()
        arm.arm.assert_called_once_with([math.radians(2.)],'place_waist',waist_only=True)
        self.assertEqual(arm.fresh_place_center.call_count,2)
        self.assertAlmostEqual(support.primitive_poses[0].position.y,.001)
        arm.station_translation.assert_not_called()

    def test_place_center_requires_fresh_camera_observation_of_this_bowl(self):
        cls = FieldApproachTests.manipulation()
        arm = Mock(target={'objects': {'bowl': {'position':[1.,2.,.055]}}},
                   field={'bowl': {'diameter': .155}})
        arm.get_clock.return_value.now.return_value.nanoseconds = 2_000_000_000
        arm.latest_transform.return_value = np.eye(4)
        def wait(predicate):
            for stamp, y, want in ((1.5,2.,False),(2.1,2.2,False),(2.2,2.01,True)):
                arm.observation = {'frame':'odom','stamp':stamp,'objects': {'bowl': {'position':[1., y, .055]}}}
                self.assertEqual(bool(predicate()),want)
        arm.until.side_effect = wait
        np.testing.assert_allclose(cls.fresh_place_center(arm),[1.,2.01,.055])

    def test_place_uses_single_joint_plan_to_recorded_grasp(self):
        cls = FieldApproachTests.manipulation()
        arm = Mock()
        arm.pick_record = dict(grasp=[.1, .32, -.1, -.56])
        with patch.dict(cls.lower_placement.__globals__, ros_seconds=lambda _: 1.):
            cls.lower_placement(arm)
        arm.require_stationary.assert_called_once()
        arm.arm.assert_called_once_with(arm.pick_record['grasp'], 'placing')
        arm.cartesian_arm.assert_not_called()
        arm.until.assert_called_once()
        arm.station_translation.assert_not_called()

    def test_place_distance_accounts_for_payload_offset_and_rejects_invalid_advance(self):
        cls = FieldApproachTests.manipulation()
        ns = cls.align_place_waist.__globals__
        arm = Mock()
        arm.field = {'arm': {'visual_waist_center_tolerance': .003}}
        arm.joints = JointState(name=['waist'], position=[0.])
        arm.payload = [.015, 0., 0.]
        frame = np.eye(4)
        frame[0,3] = .3
        arm.arm_model.transforms.return_value = {ns['TCP']: frame}
        support = ns['CollisionObject'](primitive_poses=[Pose()])
        self.assertAlmostEqual(cls.align_place_waist(arm, support, np.array([.36,0.,.06])), .045)
        arm.gimbal_move.assert_not_called()
        for x in [.29, .315, float('nan')]:
            arm.fresh_place_center.return_value = np.array([x, 0., .06])
            with self.assertRaises(ns['ArmPlanUnavailable']):
                cls.align_place_waist(arm, support)
        arm.station_translation.assert_not_called()
        arm.grip.assert_not_called()

    def test_gimbal_handoff_uses_controller_result(self):
        gimbal = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/course_gimbal.py'))['CourseGimbal']
        handle = SimpleNamespace(accepted=True,get_result_async=AsyncMock(return_value=SimpleNamespace(
            status=4,result=SimpleNamespace(error_code=0,error_string=''))))
        node = SimpleNamespace(live_pickup=True, pick_focus_odom=None, real=False, angles=np.array([.1,.3]), cfg={'rate_limit':.4, 'angle_limit':np.pi/3},homing=False,
                               home_action=SimpleNamespace(server_is_ready=lambda:True,
                                                           send_goal_async=AsyncMock(return_value=handle)))
        node.trajectory = lambda angles, duration:gimbal.trajectory(node,angles,duration)
        node.point_to = lambda target, response:gimbal.point_to(node,target,response)
        response = asyncio.run(gimbal.home(node,None,SimpleNamespace(success=False,message='')))
        self.assertTrue(response.success)
        self.assertFalse(node.homing)
        self.assertEqual(list(node.home_action.send_goal_async.call_args.args[0].trajectory.points[0].positions), [0.,0.])
        handle.get_result_async.assert_awaited_once()
        node.joint_time = 10.
        node.cfg['angle_limit'] = math.pi / 3
        node.look_up = lambda req, res:gimbal.look_up(node, req, res)
        with patch.dict(gimbal.park_pick.__globals__, ros_seconds=lambda _: 10.):
            self.assertTrue(asyncio.run(gimbal.park_pick(node,None,response)).success)
        np.testing.assert_allclose(node.station_goal, [0., -math.pi / 3])
        # Retry while still parked looking up. Do not replace the saved view.
        node.angles[:] = [0., -math.pi / 3]
        with patch.dict(gimbal.park_pick.__globals__, ros_seconds=lambda _: 10.):
            self.assertTrue(asyncio.run(gimbal.park_pick(node,None,response)).success)
        node.angles[:] = 0.
        with patch.dict(gimbal.park_pick.__globals__, ros_seconds=lambda _: 11.):
            self.assertTrue(asyncio.run(gimbal.restore_view(node,None,response)).success)
        self.assertEqual(node.pick_since, 11.)
        self.assertIsNone(node.station_goal)
        np.testing.assert_allclose(node.last_pick_view, [.1,.3])

    def test_open_action_completion_does_not_require_a_placement_measurement(self):
        script = Path(__file__).resolve().parents[1] / 'scripts/course_manipulation.py'
        manipulation = run_path(str(script))['Manipulation']
        clients = []
        for position, reached in ((.037, True), (-.027, False)):
            result = SimpleNamespace(
                status=4, result=SimpleNamespace(position=position, reached_goal=reached))
            handle = SimpleNamespace(accepted=True, get_result_async=lambda r=result: r)
            clients.append(SimpleNamespace(
                server_is_ready=lambda: True, send_goal_async=lambda _, h=handle: h))
        arm = SimpleNamespace(real=False, field=False, grippers=clients, cfg={'max_effort': 1.},
                              wait=lambda result, *args: result, get_logger=Mock(), settle=Mock(),
                              until=lambda predicate, **kwargs:self.assertTrue(predicate()), get_clock=Mock())
        arm.get_clock.return_value.now.return_value.nanoseconds = 2_000_000_000
        manipulation.grip(arm, .037, effort=2.)


class FieldKeepoutTests(unittest.TestCase):
    def test_station_work_uses_chassis_outline_and_transit_restores_full_outline(self):
        cls = FieldDockingTests.mission()
        heartbeat = cls.heartbeat
        mission = SimpleNamespace(run_id="test", active=True, controller_timing="", field=True, field_targets={}, arm_state={}, control=Mock(),
                                  dock_pub=Mock(), dock_command=Twist(), course_state=Mock(),
                                  legs=[{'events':['pick']}], corners=[], completed=[], station=None,
                                  bay=None, message='', status_message=lambda: '', surveyed_field=False,
                                  observation=None)
        mission.yaw_pid = Mock()
        mission.expected_station = lambda: FieldDockingTests.mission().expected_station(mission)
        mission.field_normal = None
        mission.pickup_camera_view = lambda tracking: cls.pickup_camera_view(mission, tracking)
        choose_outline = FieldDockingTests.mission().uses_chassis_outline
        mission.uses_chassis_outline = lambda: choose_outline(mission)
        for operation, stage, mode, speed, expected in [
                (None,'outer','nav',.04,False), ('pick','field_identify','hold',0.,True),
                ('pick','manipulate','hold',0.,True), ('pick','dock','dock',.025,True),
                ('pick','manipulate','hold',.03,True), ('place','manipulate','hold',0.,True),
                ('pick','back_from_station','dock',0.,True), ('place','field_approach','nav',.05,True),
                ('place','outer','nav',.05,False)]:
            with self.subTest(operation=operation, stage=stage, speed=speed):
                mission.operation, mission.course_stage, mission.mode, mission.speed = operation,stage,mode,speed
                mission.completed = ['pick'] if operation=='place' or stage=='back_from_station' else []
                heartbeat(mission)
                control = json.loads(mission.control.publish.call_args.args[0].data)
                self.assertEqual(control['mode'], mode)
                self.assertEqual(control['chassis_only'], expected)

    def test_parked_reach_over_bowl_then_restore_full_navigation_outline(self):
        root = Path(__file__).resolve().parents[1]
        module = run_path(str(root/'scripts/course_robot_state.py'))
        state = SimpleNamespace(samples={True:(2.,None)}, model=CollisionModel(root),
                                values={}, payload=None, payload_half_size=.025, chassis_only=False, global_full_footprint=True,
                                chassis=module['polygon_msg'](chassis_footprint()), local_outline=Mock(),
                                global_outline=Mock(), full_outline=Mock(), stamped=Mock(), get_clock=Mock())
        state.get_clock.return_value.now.return_value.nanoseconds = 2_000_000_000
        state.get_clock.return_value.now.return_value.to_msg.return_value = Time()
        z = np.zeros(2)
        axis = (np.arange(200)+.5)*.01-1.
        cells = ((axis[:,None]**2 + (axis-.344)**2) <= .0775**2).astype(np.int8)*100
        grid = ObservedGrid(cells, .01, [-1.,-1.])
        def allowed(publisher, position):
            points = publisher.publish.call_args.args[0].points
            return swept_free(grid, np.array([[p.x,p.y] for p in points]), position, 0., [], padding=.006)
        for mode, pickup in [('nav',True), ('dock',True), ('hold',True), ('nav',False)]:
            module['RobotState'].control(state, String(data=json.dumps(dict(mode=mode,chassis_only=pickup))))
            module['RobotState'].tick(state)
            self.assertFalse(allowed(state.global_outline, z))
            for publisher in (state.full_outline, state.local_outline):
                self.assertEqual(allowed(publisher,z), pickup)
                self.assertFalse(allowed(publisher,np.array([.13,0.])))

    def test_measured_radius_tracks_arm_and_payload_even_during_chassis_only_docking(self):
        from geometry_msgs.msg import Point32, PolygonStamped
        from tony_slam_traffic.footprint import padded_radius
        root = Path(__file__).resolve().parents[1]
        model = CollisionModel(root)
        mission = FieldDockingTests.mission()
        station = SimpleNamespace(footprint_padding=.01, chassis_clearance=padded_radius(chassis_footprint(), .01),
                                  field=True, grid=None, keepout=Mock())
        station.uses_chassis_outline = lambda: False
        radii = []
        for angles, payload in [([-1.31, -.997, 1.23, -1.385], None),
                                ([-.65, .5, 1., -1.5], None),
                                ([-.65, .5, 1., -1.5], [.05, 0., 0.])]:
            joints = dict(zip(('waist', 'shoulder', 'elbow', 'wrist_angle'), angles))
            outline, _ = model.filter_and_footprint(joints, payload=payload)
            msg = PolygonStamped()
            msg.header.frame_id = 'base_link'
            msg.polygon.points = [Point32(x=float(x), y=float(y)) for x, y in outline]
            mission.measured_outline(station, msg)
            radii.append(mission.navigation_clearance.fget(station))
            station.keepout.update_envelope.assert_called_with(radii[-1], None)
        self.assertLess(radii[0], radii[1])
        self.assertLess(radii[1], radii[2])
        station.uses_chassis_outline = lambda: True
        self.assertEqual(mission.navigation_clearance.fget(station), station.chassis_clearance)
        self.assertGreater(station.travel_clearance, station.chassis_clearance)

    def test_global_keepout_tracks_the_full_live_radius_after_vision_is_lost(self):
        node = Mock()
        node.create_publisher.side_effect = lambda *args: Mock()
        node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
        keepout = FieldKeepout(node, {'keepout': {'resolution': .02, 'global_clearance': .05},
                                     'bowl': {'diameter': .155}})
        global_pub = keepout.sources['global'][1]
        local_pub = keepout.sources['local'][1]
        bowl = {'position': [.51, .51, .056], 'radius': .0775}
        keepout.update(bowl, 1., 'place', None)
        self.assertEqual(global_pub.publish.call_count, 1)  # empty startup mask
        local_count = local_pub.publish.call_count

        def row(publisher, distances):
            msg = publisher.publish.call_args.args[0]
            origin = msg.info.origin.position
            costs = np.array(msg.data).reshape(msg.info.height, msg.info.width)
            indices = np.floor((.51 + np.array(distances) - origin.x) / msg.info.resolution).astype(int)
            return list(costs[int((.51-origin.y)/msg.info.resolution), indices])

        for radius, cells in ((.20, [100, -1, -1]), (.32, [100, 100, -1]), (.20, [100, -1, -1])):
            keepout.update_envelope(radius, None)
            self.assertEqual(row(global_pub, [.32, .44, .46]), cells)
        self.assertEqual(local_pub.publish.call_count, local_count)
        self.assertEqual(row(local_pub, [.06, .08]), [100, -1])

    def test_updated_bowl_replaces_its_old_region_and_keeps_the_other_bowl(self):
        def observation(x, radius):
            return {'position': [x, .5, .056], 'radius': radius}

        node = Mock()
        node.get_clock.return_value.now.return_value.to_msg.return_value = Time()
        keepout = FieldKeepout(node, {'keepout': {'resolution': .02, 'global_clearance': .25},
                                     'bowl': {'diameter': .155}})
        keepout.update(observation(.5, .08), 1., 'pick', None)
        keepout.update(observation(2., .08), 2., 'place', None)
        keepout.update(observation(.65, .09), 3., None, None)
        keepout.update(observation(.5, .1), 2., 'pick', None)
        self.assertEqual(keepout.regions['pick'],
                         {'position': [.65, .5, .056], 'radius': .09, 'stamp': 3.})
        self.assertEqual(keepout.regions['place']['stamp'], 2.)
        origin, local = rasterize(keepout.regions.values(), .02, 0., (150, 150))
        for x, expected in ((.5, -1), (.65, 100), (2., 100)):
            i, j = int((x - origin[0]) / .02), int((.5 - origin[1]) / .02)
            self.assertEqual(local[j, i], expected)
        _, global_mask = rasterize(keepout.regions.values(), .02, .25, (150, 150))
        self.assertGreater((global_mask == 100).sum(), (local == 100).sum())

if __name__=='__main__':unittest.main()


def test_legacy_cartesian_request_rescales_time_without_changing_path():
    from builtin_interfaces.msg import Duration
    from trajectory_msgs.msg import JointTrajectoryPoint
    plan = run_path(str(Path(__file__).resolve().parents[1] /
                        'scripts/course_manipulation.py'))['plan_field_cartesian']
    request = SimpleNamespace(header=Header(), start_state=SimpleNamespace())
    service = Mock()
    service.Request.return_value = request
    point = JointTrajectoryPoint(positions=[.25], velocities=[.2], accelerations=[.3],
                                 time_from_start=Duration(nanosec=900000000))
    arm = Mock(cfg={'velocity_scaling': .45})
    result = arm.call.return_value
    result.error_code.val, result.fraction = 1, 1.
    result.solution.joint_trajectory.points = [point]
    with patch.dict(plan.__globals__, GetCartesianPath=service):
        plan(arm, JointState(), Pose(), 'lifting')
    assert service.Request.call_args.kwargs['avoid_collisions']
    assert point.time_from_start == Duration(sec=2)
    np.testing.assert_allclose([point.positions[0], point.velocities[0], point.accelerations[0]],
                               [.25, .09, .3 * .45**2])
