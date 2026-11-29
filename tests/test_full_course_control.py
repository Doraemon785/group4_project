"""Only one velocity owner, with traffic and freshness interlocks in every mode."""
import math
from itertools import product
import xml.etree.ElementTree as ET
import asyncio,json,time,unittest
from pathlib import Path
from runpy import run_path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch
import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, Pose, Quaternion, TransformStamped, Twist
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tony_slam_arm.field_keepout import FieldKeepout, rasterize
from tony_slam_arm.geometry import CollisionModel, chassis_footprint
from tony_slam_traffic.footprint import swept_free
from tony_slam_traffic.topology_geometry import ObservedGrid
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
        self.assertEqual(self.mode('dock'),.045)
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
    @staticmethod
    def mission():
        return run_path(str(Path(__file__).resolve().parents[1] /
                            'scripts/full_course_mission.py'))['CourseMission']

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
        node.arm_clients = {'stow': client}
        node.arm_state = {'phase': 'stowed', 'stow_id': 'previous', 'busy': False}
        self.assertTrue(node.start(None, Trigger.Response()).success)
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

    def test_pick_dock_changes_ros_timer_until_settle(self):
        route = Path(__file__).resolve().parents[1] / 'config/field_topological_route.yaml'
        rclpy.init(args=['--ros-args', '-p', f'route_file:={route}'])
        self.addCleanup(rclpy.shutdown)
        node = self.mission()()
        self.addCleanup(node.destroy_node)
        self.assertEqual(node.docking['pick_lookahead'], .05)
        node.operation = 'pick'
        node.transition('dock')
        self.assertEqual(node.mission_timer.timer_period_ns, 150_000_000)
        node.transition('settle')
        self.assertEqual(node.mission_timer.timer_period_ns, 250_000_000)
        node.operation = 'place'
        node.transition('dock')
        self.assertEqual(node.mission_timer.timer_period_ns, 250_000_000)

    def test_square_alone_starts_station_and_cannot_be_reused_for_place(self):
        route = Path(__file__).resolve().parents[1] / 'config/field_topological_route.yaml'
        rclpy.init(args=['--ros-args', '-p', f'route_file:={route}'])
        self.addCleanup(rclpy.shutdown)
        node = self.mission()()
        self.addCleanup(node.destroy_node)
        node.active = True
        node.tf.lookup_transform = Mock(return_value=TransformStamped())
        node.pose = lambda: (np.zeros(2), 0.)
        pick = {'position':[.8,.1,0.]}
        def observe(tapes, **objects):
            node.observed(String(data=json.dumps(dict(frame='odom', stamp=1.,
                observing_base=[0.,0.], objects=dict(tapes=tapes, **objects)))))
        observe([], workpiece=dict(position=[.8,.1,.08], yaw=0.))
        self.assertFalse(node.begin_field_station())
        observe([pick])
        self.assertTrue(node.begin_field_station())
        self.assertEqual((node.operation, node.course_stage), ('pick', 'drain_navigation'))
        node.direct_goal = Mock()
        node.start_field_view()
        node.direct_goal.assert_called_once()
        self.assertIsNone(node.field_target()[1])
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
        observe([], bowl=bowl)
        measured = node.field_target()[1]
        np.testing.assert_allclose(measured['position'], [.5, -.3, .056])
        node.keepout.update.assert_called_with(measured, 1., 'place', node.grid)
        from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
        from std_msgs.msg import Header
        header = Header(frame_id='odom')
        header.stamp.sec = 2
        transform = TransformStamped()
        transform.transform.rotation.w = 1.
        node.tf.lookup_transform.return_value = transform
        cloud = create_cloud_xyz32(header, [[.62,-.3,.01]]*25 + [[.53,-.3,.066]]*25)
        node.place_surface(cloud)
        np.testing.assert_allclose(node.field_target()[1]['position'], [.5,-.3,.066])
        node.keepout.update.assert_called_with(node.field_target()[1], 2., 'place', node.grid)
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
        # Only the earlier tape-only inspection used a Nav2 point.
        node.direct_goal.assert_called_once()
        node.place_surface(create_cloud_xyz32(header, [[.62,-.3,.01]]*25))
        np.testing.assert_allclose(node.field_target()[1]['position'], [.5,-.3,.066])

    def test_course_yaw_pid_integrates_and_damps_measured_turn(self):
        pid = self.mission().field_dock.__globals__['YawPID']([.8, .3, .1])
        self.assertAlmostEqual(pid.command(.1, .2, 10., .2), .06)
        self.assertAlmostEqual(pid.command(.1, .2, 11., .2), .09)
        pid.reset()
        self.assertAlmostEqual(pid.command(.1, .2, 20., .2), .06)

    def test_base_insertion_finishes_once_at_fixed_odom_endpoint(self):
        advance = self.mission().insert_with_base
        pose = TransformStamped()
        pose.transform.rotation.w = 1.
        node = SimpleNamespace(tf=Mock(), insert_done=Mock(), finished_insert=None, arm_state={},
                               local_grid=Mock(), speed=.02, docking={'insert_speed': .02})
        node.tf.lookup_transform.return_value = pose
        request = dict(goal=[.04, 0.], axis=[1., 0.], token='pick1')
        with patch.dict(advance.__globals__, swept_free=Mock(return_value=True)):
            advance(node, request)
            self.assertEqual((node.mode, node.dock_command.linear.x), ('dock', .02))
            pose.transform.translation.x = .041
            advance(node, request)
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

    def test_release_retreat_uses_signed_sweep_and_stopped_ack(self):
        advance = self.mission().insert_with_base
        pose = TransformStamped()
        pose.transform.rotation.w = 1.
        node = SimpleNamespace(tf=Mock(), insert_done=Mock(), finished_insert=None, arm_state={},
                               local_grid=Mock(), speed=.01, docking={'insert_speed': .02})
        node.tf.lookup_transform.return_value = pose
        request = dict(goal=[-.15, 0.], axis=[1., 0.], direction=-1, token='release')
        with patch.dict(advance.__globals__, swept_free=Mock(return_value=True)) as env:
            advance(node, request)
            self.assertEqual(node.dock_command.linear.x, -.02)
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
                                  get_logger=Mock(),get_clock=Mock(),tag_stamp=42,
                                  tf=Mock(),
                                  docking={'pick_distance':.344,'pick_lookahead':.05,'pick_max_speed':.035,'position_tolerance':.05},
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

        # Recorded generation 7 handoff: only the longitudinal test passed.
        mission.transition.reset_mock()
        mission.docking_error = lambda *_: (.007366, .335716, -1.289756)
        self.mission().field_dock(mission)
        mission.transition.assert_not_called()
        mission.fail.assert_called_once()
        self.assertEqual(mission.dock_command, Twist())

        # Once aligned on the rolling approach, drive straight through small
        # changes in tag yaw, then stop without an angular correction.
        for dx, heading in ((.05, .01), (.03, -.01), (.005, .01)):
            mission.docking_error = lambda *_: (dx, .001, heading)
            self.mission().field_dock(mission)
            self.assertEqual(mission.dock_command.angular.z, 0.)
            self.assertEqual(mission.dock_command.linear.x > 0., dx > .008)
        mission.transition.assert_called_once_with('settle')

    def test_sideways_tag_sighting_routes_to_face_before_visual_docking(self):
        mission = self.mission()
        node = object.__new__(mission)
        node.operation = 'pick'
        node.field_targets = {'workpiece': {'yaw': .2, 'position': [1., .6, 0.]}}
        node.field_face = 1
        node.docking = {'approach_distance': .66, 'pick_distance': .344, 'pick_lookahead': .05}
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

    def test_first_pick_command_steers_toward_selected_normal(self):
        tf = TransformStamped()
        tf.transform.rotation.w = 1.
        node = SimpleNamespace(operation='pick', align_point=None, tag_stamp=1.,
                               cfg={'docking_tolerance':.008},pick_side_room=.0195,pick_straight=False,
                               field_target=lambda:('workpiece',{'yaw':0}),tf=Mock(),dock_safe=lambda _:True,
                               get_logger=Mock(),
                               docking={'position_tolerance':.05,'pick_distance':.344,'pick_lookahead':.05,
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
                node.docking = dict(pick_distance=.344, pick_lookahead=.05, pick_max_speed=.035,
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
        mission.tf = Mock()
        mission.tf.lookup_transform.return_value = TransformStamped()
        mission.tf.lookup_transform.return_value.transform.rotation.w = 1.
        mission.docking = {'position_tolerance': .05, 'pick_distance': .344}
        mission.pick_side_room = .0195
        mission.docking_error = Mock(return_value=(.003, -.002, math.radians(.7)))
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
        arm = Mock(real=False)
        arm.field_up.return_value = np.array([0., 0., 1.])
        arm.pick_candidate.return_value = recipe, [0.]*4
        arm.measured_alignment.return_value = center, rotation, metrics
        support = object()
        self.manipulation().visual_pickup(arm, center, rotation, recipe, support)
        arm.measured_alignment.assert_called_once()
        arm.base_insert.assert_called_once_with(center, rotation, .04, support)
        arm.arm.assert_called_once_with([0.]*4, 'pregrasp')
        arm.level_at_pregrasp.assert_not_called()

    def test_real_pregrasp_centres_waist_then_inserts_straight(self):
        arm = Mock()
        arm.get_clock.return_value.now.return_value.nanoseconds = 10**9
        center = np.array([.34,.025,.08])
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
            fingers.append(dict(link=link, transform=frame, points=[frame[:3,3]]))
        arm.fresh_jaw_observation.return_value = dict(
            center=center, yaw=0., tcp_origin=tcp[:3,3], tcp_axis=tcp[:3,0], fingers=fingers)
        arm.joints = JointState(name=['waist','shoulder','elbow','wrist_angle'],position=[0.]*4)
        arm.latest_transform.return_value = base
        delta = math.asin(.025/(.29-.06))
        change = np.eye(4)
        change[:3,:3] = Rotation.from_euler('z',delta).as_matrix()
        change[:3,3] = base[:3,3] - change[:3,:3] @ base[:3,3]
        arm.arm_model.transforms.return_value = {
            'px100/ee_gripper_link':change@tcp,
            **{f['link']:change@f['transform'] for f in fingers}}
        recipe = dict(pregrasp_seed=[0,1.69,-.42,-1.25], grasp_tcp_offset=.01)
        self.manipulation().preset_visual_pickup(arm, center, rot, recipe, support, False)
        self.assertEqual(arm.arm.call_args_list[0].args, (recipe['pregrasp_seed'], 'pregrasp'))
        aligned = arm.arm.call_args_list[1]
        self.assertAlmostEqual(aligned.args[0][0],delta)
        self.assertEqual(aligned.kwargs,dict(waist_only=True))
        arm.gimbal_move.assert_called_once_with('restore_view')
        arm.fresh_jaw_observation.assert_called_once()
        self.assertAlmostEqual(arm.base_insert.call_args.args[2], .34-(.06+.23*math.cos(delta)))
        self.assertLess([c[0] for c in arm.method_calls].index('gimbal_move'),
                        [c[0] for c in arm.method_calls].index('fresh_jaw_observation'))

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
        delta = module['insertion_waist_delta']
        self.assertLess(delta(np.array([.29,0.,0.]),np.zeros(3),-.01),0.)
        with self.assertRaises(RuntimeError):
            delta(np.array([.29,0.,0.]),np.zeros(3),.4)

    def test_tilted_gripper_levels_in_place_under_front_boundary(self):
        q = Rotation.from_euler('y', .33).as_quat()
        position = Point(x=.26,y=.001,z=.08)
        arm = SimpleNamespace(joints=JointState(), cfg={'velocity_scaling':.12}, publish=Mock(),
                              field_up=lambda:np.array([0., 0., 1.]), execute_arm=Mock(),
                              fk=lambda _:Pose(position=position,orientation=Quaternion(
                                  x=q[0],y=q[1],z=q[2],w=q[3])), call=Mock())
        result = arm.call.return_value
        result.error_code.val, result.fraction = 1, 1.
        self.manipulation().level_at_pregrasp(arm)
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

        with self.assertRaisesRegex(RuntimeError, '75.0%'):
            self.manipulation().field_insert(arm, Pose(position=Point(x=.307, y=.001, z=.08)))

        _, service, request = arm.call.call_args.args
        self.assertEqual(service, '/compute_cartesian_path')
        self.assertTrue(request.avoid_collisions)
        self.assertEqual(request.waypoints[0],
                         Pose(position=Point(x=.307, y=.002, z=.081), orientation=settled.orientation))
        arm.execute_arm.assert_not_called()


class FieldGimbalTrackingTests(unittest.TestCase):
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
                               samples=[(0., np.ones(3), None)], angles=np.zeros(2), tf=Mock())
        node.tf.lookup_transform.return_value = transform
        np.testing.assert_allclose(cls.remembered_direction(node), [np.arctan(.2), np.arctan(.3)])
        node.square_hint = None
        self.assertIsNone(cls.remembered_direction(node))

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
        node = SimpleNamespace(real=False, images=[], observe=Mock(), angles=np.zeros(2), command=np.zeros(2),
                               image_goal=np.array([.4, 0.]), homing=False, joint_time=2.,
                               cfg={'angle_limit':1., 'rate_limit':.4, 'deadband_pixels':8},
                               info=SimpleNamespace(k=[500.,0.,0.,0.,500.]), commands=Mock(), status=Mock(),
                               last_image_stamp=2., velocities=np.zeros(2), trajectory=Mock(),
                               aim_stamp=None, get_clock=lambda:clock)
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

    def test_visible_tag_stays_centering_target_when_parked_for_inspection(self):
        gimbal = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/course_gimbal.py'))['CourseGimbal']
        for phase in ('pregrasp', 'leveling', 'vision_align', 'vision_correct', 'grasp', 'lifting'):
            with self.subTest(phase=phase):
                measured = np.array([-.72, .66])
                node = SimpleNamespace(real=False, images=[], observe=Mock(), angles=measured, command=measured.copy(),
                        image_goal=measured+[.5,.09], homing=False, joint_time=2.,
                        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=2_000_000_000)),
                        cfg={'angle_limit':1.0472, 'rate_limit':.40}, commands=Mock(), status=Mock(),
                        last_image_stamp=1., velocities=np.zeros(2))
                node.trajectory = lambda angles, duration:gimbal.trajectory(node,angles,duration)
                gimbal.mission(node, String(data=json.dumps({
                    'gimbal_track':True, 'gimbal_hold':True,'arm':{'phase':phase,'pickup_prepared':True}})))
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

    def test_pick_holds_camera_up_during_lift_and_travel(self):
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
        self.assertEqual(sequence, [('gimbal_move','park_pick'), ('visual_pickup','visual_pickup'),
                                    ('gimbal_move','look_up'), ('field_lift','field_lift'),
                                    ('arm','arm'), ('gimbal_move','home')])
        arm.arm.assert_called_once_with(arm.field['arm']['travel'], 'carry_pose')

    def test_place_replays_this_pick_then_opens_retreats_and_stows(self):
        from moveit_msgs.msg import RobotTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint
        arm = Mock()
        arm.visual_grasp = True
        arm.field = {'arm': {'release_retreat_distance': .15, 'opening_effort': 2.,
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
        arm.station_translation.return_value = change
        arm.pick_paths = []
        for samples in ((.2, .5), (.1, .2)):
            path = RobotTrajectory()
            path.joint_trajectory.points = [JointTrajectoryPoint(positions=[q]*4) for q in samples]
            arm.pick_paths.append(path)
        FieldApproachTests.manipulation().run_field(arm, 'place')
        calls = [(name, args, kw) for name, args, kw in arm.mock_calls
                 if name in ('execute_arm', 'grip', 'station_translation', 'arm')]
        self.assertEqual([name for name, _, _ in calls],
                         ['execute_arm', 'execute_arm', 'grip', 'station_translation', 'arm', 'arm'])
        for (_, (trajectory, phase), _), expected, label in zip(
                calls[:2], ((.5, .2), (.2, .1)), ('preplace', 'placing')):
            self.assertEqual(phase, label)
            self.assertEqual(tuple(p.positions[0] for p in trajectory.joint_trajectory.points), expected)
        self.assertEqual(calls[2][1], (.037,))
        self.assertEqual(calls[3][1], (-.15, 'release_retreat'))
        self.assertEqual([args[1] for _, args, _ in calls[4:]], ['retracting', 'stowing'])
        center, rotation = arm.field_object.call_args.args
        np.testing.assert_allclose(center, (change @ [.29, .02, .08, 1.])[:3])
        np.testing.assert_allclose(rotation.as_matrix(), change[:3,:3])
        self.assertIn(arm.field_object.return_value, arm.apply.call_args_list[-2].args[0])
        self.assertIsNone(arm.pick_paths)
        sequence = [(c[0], c.args[0] if c[0] == 'gimbal_move' else c.args[1])
                    for c in arm.method_calls if c[0] in ('gimbal_move', 'arm', 'execute_arm')]
        self.assertEqual(sequence, [('gimbal_move','look_up'), ('execute_arm','preplace'),
                                    ('execute_arm','placing'), ('arm','retracting'),
                                    ('arm','stowing'), ('gimbal_move','home')])
        self.assertEqual(arm.phase, 'released')

    def test_gimbal_handoff_uses_controller_result(self):
        gimbal = run_path(str(Path(__file__).resolve().parents[1] / 'scripts/course_gimbal.py'))['CourseGimbal']
        handle = SimpleNamespace(accepted=True,get_result_async=AsyncMock(return_value=SimpleNamespace(
            status=4,result=SimpleNamespace(error_code=0,error_string=''))))
        node = SimpleNamespace(real=False, angles=np.array([.1,.3]), cfg={'rate_limit':.4},homing=False,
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
        node.angles[:] = 0.
        self.assertTrue(asyncio.run(gimbal.restore_view(node,None,response)).success)
        np.testing.assert_allclose(node.station_goal, [.1,.3])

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
        heartbeat = FieldDockingTests.mission().heartbeat
        mission = SimpleNamespace(active=True, controller_timing="", field=True, field_targets={}, arm_state={}, control=Mock(),
                                  dock_pub=Mock(), dock_command=Twist(), course_state=Mock(),
                                  legs=[{'events':['pick']}], corners=[], completed=[], station=None,
                                  bay=None, message='', status_message=lambda: '')
        mission.yaw_pid = Mock()
        mission.expected_station = lambda: FieldDockingTests.mission().expected_station(mission)
        mission.field_normal = None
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
