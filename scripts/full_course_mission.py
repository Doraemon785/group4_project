#!/usr/bin/env python3
"""Extend the observed outer-lap mission with sensor-driven stations and a bay detour."""
import json,math,time,uuid
from collections import deque
from pathlib import Path
import numpy as np,yaml
from scipy.spatial import cKDTree
from visualization_msgs.msg import Marker, MarkerArray
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped,Twist,Polygon,PolygonStamped
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry,OccupancyGrid
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from action_msgs.srv import CancelGoal
from nav2_msgs.action import BackUp, DriveOnHeading, NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap
from rcl_interfaces.msg import Log
from rclpy.action import ActionClient
from tony_slam_traffic.start_recovery import RecoveryAction, center_cost, find_exit, safe_motion
from rclpy.time import Time
from tf2_ros import TransformException
from tony_slam_traffic.common import ros_seconds, matrix,latched,publish_json,spin
from tony_slam_traffic.topological_mission import TopologicalMission
from tony_slam_traffic.topology_geometry import angle_difference,ObservedGrid,yaw,MIN_SEMANTIC_DISTANCE
from tony_slam_arm.geometry import chassis_footprint
from tony_slam_traffic.footprint import padded_radius, swept_free
from tony_slam_arm.field_keepout import FieldKeepout
from tony_slam_arm.parking import observed_bay
from tony_slam_arm.field_targets import docking_pose, place_target_from_square
from tony_slam_arm.finger_vision import FINGER_LINKS, finger_surfaces, jaw_target_angles
try:
    from measure_base_turn import GyroAngle, HANDOFF_TURN_PID, gyro_sample
except ModuleNotFoundError:  # Source tree loaded with runpy.
    from scripts.measure_base_turn import GyroAngle, HANDOFF_TURN_PID, gyro_sample


def straight_pick_fits(dx, dy, heading, distance, side_room):
    # At the stem plane a straight drive gains another range*tan(yaw) of
    # lateral error. Reserve clearance for both offset and heading.
    reach = distance + dx
    return (reach > 0 and math.cos(heading) > 0 and
            abs(dy) + reach * abs(math.tan(heading)) <= side_room)


class YawPID:
    def __init__(self, gains):
        self.kp, self.ki, self.kd = gains
        self.reset()

    def reset(self):
        self.previous_time = None
        self.integral = 0.

    def command(self, error, rate, now, limit):
        dt = 0. if self.previous_time is None else max(0., now - self.previous_time)
        self.previous_time = now
        proposed = self.integral + error * dt
        pd = self.kp * error - self.kd * rate
        requested = pd + self.ki * proposed
        if abs(requested) <= limit or requested * error < 0:
            self.integral = proposed
        return float(np.clip(pd + self.ki * self.integral, -limit, limit))


class InsertionHeading:
    """Track the stem between the jaws for pickup, hold the travel axis for placement."""
    def __init__(self, request, heading, bias, *, visual, started, deadband):
        self.visual = visual
        self.deadband = deadband
        self.image_stamp = started
        self.bearing = self.turn_error = None
        self.token = request['token']
        self.target = math.atan2(request['axis'][1], request['axis'][0])
        self.initial_error = angle_difference(self.target, heading)
        self.gyro = GyroAngle(bias) if bias is not None and not visual else None
        self.pid = YawPID(HANDOFF_TURN_PID)
        self.used_stamp = None
        self.last_omega = None
        self.reanchor = False
        self.holding = False

    def observe(self, stamp, raw):
        if self.gyro.previous is not None and stamp <= self.gyro.previous[0]:
            return False
        try:
            self.gyro.update(stamp, raw)
        except RuntimeError:
            # GyroAngle rejects long gaps. Never integrate across the missing interval.
            self.gyro = GyroAngle(self.gyro.bias)
            self.gyro.update(stamp, raw)
            self.reanchor = True
        return True

    def command(self, heading, rate, now, limit):
        if self.visual:
            stamp = self.image_stamp if self.bearing is not None else None
        elif self.gyro is not None:
            stamp = self.gyro.previous[0] if self.gyro.previous is not None else None
        else:
            stamp = now  # Simulated placement uses the measured chassis pose.
        if stamp is None or stamp == self.used_stamp:
            self.holding = True
            self.pid.previous_time = None
            return self.last_omega
        self.used_stamp = stamp
        self.holding = False
        if self.visual:
            error = self.turn_error
        elif self.gyro is not None:
            rate = self.gyro.previous[1]
            if self.reanchor:
                self.initial_error = angle_difference(self.target, heading)
                self.gyro.angle = 0.
                self.pid.reset()
                self.reanchor = False
            error = angle_difference(self.initial_error, self.gyro.angle)
        else:
            error = angle_difference(self.target, heading)
        # Apply the pickup tolerance at the jaws, before converting to base yaw.
        if abs(self.bearing if self.visual else error) <= self.deadband + 1.e-12:
            self.pid.reset()
            self.last_omega = 0.
        else:
            self.last_omega = self.pid.command(error, rate, now, limit)
        return self.last_omega


class CourseMission(TopologicalMission):
    def __init__(self):
        super().__init__()
        share = Path(get_package_share_directory('tony_slam'))
        course_config = yaml.safe_load((share/'config/full_course.yaml').read_text())
        self.cfg = course_config['mission']
        self.real = self.declare_parameter('real', False).value
        self.surveyed_field = self.declare_parameter('surveyed_field', self.real).value
        self.motion = self.declare_parameter('enable_motion', True).value
        self.field = self.route.get('mission') == 'three_obstacle_field'
        self.pickup_handoff_tree = self.declare_parameter('pickup_handoff_tree', '').value
        self.pickup_view_tree = self.declare_parameter('pickup_view_tree', '').value
        landmarks_path = self.get_parameter('landmarks_file').value
        views = (yaml.safe_load(Path(landmarks_path).read_text())
                 if self.field and landmarks_path else {})
        self.placement_view = views.get('placement_view')
        self.pickup_view = views.get('pickup_view')
        self.travel_clearance = None
        self.chassis_clearance = padded_radius(chassis_footprint(), self.footprint_padding)
        field_config = yaml.safe_load((share/'config/field_task.yaml').read_text())
        self.docking = field_config['docking']
        self.gimbal_observation_timeout = field_config['gimbal']['observation_timeout']
        self.yaw_pid = YawPID([8., 1., .5] if self.real else self.docking['center_pid'])
        self.gyro_bias = None
        self.gyro_calibration_token = uuid.uuid4().hex if self.real and self.motion and self.field else None
        self.gyro_calibration_request = None
        self.gyro_time = None
        self.insert_heading = None
        if self.real:
            self.create_subscription(Imu, '/imu/data', self.observe_gyro, qos_profile_sensor_data)
            if self.gyro_calibration_token is not None:
                self.gyro_calibration_request = self.create_publisher(String, '/course/native_turn_request', 1)
                self.create_timer(.5, self.initialize_gyro)
        self.measured_yaw_rate = 0.
        if self.field:
            self.get_logger().info(f"Pickup docking: lookahead={self.docking['pick_lookahead']} m, "
                                   f"control period={self.docking['pick_control_period']} s, "
                                   f"PID={[self.yaw_pid.kp, self.yaw_pid.ki, self.yaw_pid.kd]}")
            self.get_logger().info(f"Placement docking: lookahead={self.docking['place_lookahead']} m")
            opening = course_config['manipulation']['open']
            left, right = finger_surfaces(share)
            self.pick_side_room = (opening + min(left[:, 1].min(), -right[:, 1].max())
                                   - .005 - field_config['arm']['alignment_clearance'])
            self.bowl_dimensions = field_config['bowl']
            self.create_subscription(PointCloud2, '/course/depth/obstacles', self.place_surface, qos_profile_sensor_data)
            self.square_side = (yaml.safe_load((share/'config/field/real_scene.yaml').read_text())['pickup']['tape_side']
                                if self.surveyed_field and not self.real else
                                field_config['tape']['real_side' if self.real else 'sim_side'])
            self.escape_clients = {action: ActionClient(self, action, name) for action, name in
                                   [(Spin, '/spin'), (BackUp, '/backup'), (DriveOnHeading, '/drive_on_heading')]}
            self.clear_global = self.create_client(
                ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
            self.create_subscription(Log, '/rosout', self.planner_log, 100)
            self.keepout = FieldKeepout(self, field_config)
            self.gimbal_state = {}
            self.gimbal_time = 0.
            self.grasp_tcp_offset = field_config['arm']['grasp_tcp_offset']
            self.create_subscription(String, '/course/grasp_observation', self.insert_observation, 5)
            self.insert_done = self.create_publisher(String, '/course/base_insert_done', 5)
            self.field_marks = self.create_publisher(MarkerArray, '/course/field_targets', latched())
            self.create_subscription(String, '/course/tag_observation', self.tag_observed, 5)
            self.create_subscription(String, '/course/gimbal_state', self.gimbal_updated, latched())
            self.create_subscription(String, '/course/native_turn_result', self.pick_turn_result, 5)
        self.observation = None
        self.obs_time = 0.
        self.arm_state = {}
        self.arm_time = 0.
        self.speed = 99.
        self.odom_time = 0.
        self.local_grid = None
        self.local_pose_stamp = None
        self.local_pose_received = 0.
        self.clear_workstations()
        self.control=self.create_publisher(String,'/course/control',10);self.course_state=self.create_publisher(String,'/course/state',latched())
        self.target_pub=self.create_publisher(String,'/course/target',latched());self.dock_pub=self.create_publisher(Twist,'/course/dock_cmd_vel',10)
        self.arm_clients={op:self.create_client(Trigger,'/course/arm/'+op) for op in ['pick','place','stow','confirm_place']}
        self.cancel_arm_goal = self.create_client(CancelGoal, '/course/arm/cancel_goal')
        if self.field:
            self.gimbal_home_client = self.create_client(Trigger, '/course/gimbal/home')
        self.create_subscription(String,'/course/observations',self.observed,5)
        self.create_subscription(String,'/course/arm_state',self.arm_update,latched())
        self.create_subscription(Polygon,'/course/footprint',lambda m:setattr(self,'footprint',np.array([[p.x,p.y] for p in m.points])),10)
        self.create_subscription(PolygonStamped, '/course/footprint_stamped', self.measured_outline, 1)
        self.create_subscription(Odometry,'/odometry/filtered',self.odometry,10)
        if self.field:
            self.create_subscription(Odometry, '/course/hardware/odom' if self.real else '/odometry/filtered', self.observe_center_stop, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid,'/local_costmap/costmap',self.costmap,latched())
        if not self.field:
            self.create_subscription(PolygonStamped,'/local_costmap/published_footprint',self.local_pose,10)
        if self.real:
            self.create_service(Trigger, '/mission/prepare_reset', self.prepare_reset)
            if self.field:
                self.create_service(Trigger, '/mission/return_to_start', self.return_to_start)
                self.arm_clients['pick_from_current'] = self.create_client(Trigger, '/course/arm/pick_from_current')
                self.create_service(Trigger, '/mission/retry_pick', self.retry_pick)
                checkpoint = self.declare_parameter('pick_dock_checkpoint', '').value
                self.pick_dock_checkpoint = json.loads(Path(checkpoint).read_text()) if checkpoint else None
                if self.pick_dock_checkpoint is not None:
                    self.create_service(Trigger, '/mission/resume_dock', self.resume_pick_dock)
                checkpoint = self.declare_parameter('place_view_checkpoint', '').value
                self.place_view_checkpoint = json.loads(Path(checkpoint).read_text()) if checkpoint else None
                if self.place_view_checkpoint is not None:
                    self.create_service(Trigger, '/mission/resume_place_view', self.resume_place_view)
        self.create_timer(.05,self.heartbeat)

    def clear_workstations(self):
        self.course_stage = 'outer'
        self.pickup_detect_after = None
        self.pickup_bowl_view_done = False
        self.waiting_corner_station = None
        self.completed = []
        self.station = self.operation = self.arm_future = None
        self.owned_arm_request = None
        self.stage_time = 0.
        self.mode = 'hold'
        self.dock_command = Twist()
        self.direct_handle = self.direct_future = self.direct_result = None
        self.pending_direct_goal = self.direct_target = self.direct_nominal = None
        self.canceling_direct_goal = False
        self.bay = self.reverse_origin = self.run_started = self.resume_pose = None
        self.dock_samples = 0
        self.recovery = self.stopping_recovery = None
        self.plan_started_ns = self.planner_rejection_ns = self.costmap_stamp_ns = 0
        self.abort_check = None
        self.field_targets = {}
        self.bowl_stamp = -1.
        self.field_normal = self.field_face = self.field_inspection = self.field_exit_heading = None
        self.field_realign = self.inspect_here = self.pick_redocked = False
        self.yaw_pid.reset()
        self.still_since_ns = self.still_last_ns = None
        self.pick_straight = False
        self.place_axis_odom = None
        self.pick_turn_done = False
        self.pick_turn_request = None
        self.pick_realign_heading = self.pick_realign_after = None
        self.pick_handoff_arrived = False
        self.pick_handoff_retarget = None
        self.pick_handoff_checked_tag = None
        self.pick_handoff_next_check_ns = None
        self.handoff_samples = deque()
        self.handoff_shift = None
        self.handoff_goal_odom = self.handoff_sent_tf = None
        self.handoff_turn_request = None
        self.handoff_turn_done = False
        self.handoff_final_retry = False
        self.station_view_turn = None
        self.pick_corner_search_since_ns = self.pick_corner_turn_heading = None
        self.place_turn_heading = None
        self.place_turn_map_heading = None
        self.station_view_turned = set()
        self.station_view_retry = None
        self.turn_retry_at = 0.
        self.station_handoff_complete = False
        self.align_point = self.tag_stamp = self.pick_lookahead_odom = self.finished_insert = None
        self.insert_heading = None

    def resume_pick_dock(self, _, response):
        checkpoint = self.pick_dock_checkpoint
        if not checkpoint or self.phase != 'idle' or not self.ready():
            response.message = '原地续跑检查点或课程节点未就绪。'
            return response
        recover_pregrasp = checkpoint.get('recover_pregrasp', False)
        allowed_phase = ('ready', 'stowed') if recover_pregrasp else ('stowed',)
        if (self.traffic.get('stop_required', True) or self.arm_state.get('busy')
                or self.arm_state.get('payload_offset') is not None
                or self.arm_state.get('phase') not in allowed_phase or self.speed > .015
                or ros_seconds(self) - self.odom_time > .5):
            response.message = '等底盘静止、机械臂收好且无停车信号，再从当前工位继续。'
            return response
        if recover_pregrasp:
            try:
                position, heading = self.pose()
            except TransformException as error:
                response.message = str(error)
                return response
            previous = checkpoint['pose']
            if (not self.stopped_on_odometry() or self.gyro_bias is None
                    or np.linalg.norm(position - previous[:2]) > .10
                    or abs(angle_difference(heading, previous[2])) > math.radians(15.)):
                response.message = '等待底盘停稳、零偏就绪并确认仍在原取物停车位。'
                return response
        self.start_pose = checkpoint['start']
        self.heading = self.start_pose[2]
        self.run_id = checkpoint['run_id']
        self.goal_count = checkpoint['goal_count']
        self.geometry_ready = True
        self.operation = 'pick'
        self.field_face = checkpoint.get('face')
        self.pick_turn_done = True
        self.station = None  # Reacquire the workpiece with the live camera at this pose.
        self.active = True
        self.phase = 'running'
        self.transition('settle')
        self.pick_dock_checkpoint = None
        self.message = '从当前停车位接续取物，等待实时标签与预抓取交接。'
        response.success = True
        response.message = self.message
        return response

    def retry_pick(self, _, response):
        # Keep the original course run, station and corner progress. Do not
        # retry after an insertion or an attempted close.
        arm = self.arm_state
        if (self.active or self.phase != 'failed' or self.course_stage != 'manipulate'
                or self.operation != 'pick' or not self.station
                or not str(arm.get('error', '')).startswith(
                    ('取物未完成：vision_correct: planning failed', '实测关节未到预抓取位',
                     '取物未完成：实测关节未到预抓取位'))
                or arm.get('payload_offset') is not None or arm.get('busy') or not self.ready()
                or self.traffic.get('stop_required', True) or self.speed > .015
                or ros_seconds(self) - self.odom_time > .5):
            response.message = '当前不是可原地重试的取物阶段，或底盘、机械臂尚未就绪。'
            return response
        client = self.arm_clients['pick_from_current']
        if not client.service_is_ready() or arm.get('target_stamp') != self.station['stamp']:
            response.message = '取物服务或原工位目标未就绪。'
            return response
        self.mode = 'hold'
        self.dock_command = Twist()
        self.arm_future = self.owned_arm_request = client.call_async(Trigger.Request())
        self.active = True
        self.phase = 'running'
        self.transition('retry_pick')
        response.success = True
        response.message = '课程继续保留原取物目标，等待机械臂重新确认预抓取。'
        return response

    def resume_place_view(self, _, response):
        saved = self.place_view_checkpoint
        arm = self.arm_state
        if (not saved or self.active or self.phase != 'idle' or not self.motion
                or self.fixed_corners is None or not self.placement_view or self.gyro_bias is None
                or not self.nav_active or not self.nav.server_is_ready()
                or self.grid is None or self.center_costmap is None or self.navigation_clearance is None
                or self.local_grid is None or self.traffic.get('stop_required', True)
                or not self.stopped_on_odometry() or self.speed > .015 or ros_seconds(self) - self.odom_time > .5
                or not arm.get('ready') or arm.get('busy') or arm.get('phase') != 'carrying'
                or arm.get('payload_offset') is None
                or (arm.get('pick_record') or {}).get('stamp') != saved['pick_stamp']
                or not saved['corners'] or saved['corners'][-1]['id'] != self.placement_view['after_corner']):
            response.message = '续跑等待定位、底盘停稳、导航、原取物记录和持物状态就绪。'
            return response
        try:
            position, heading = self.pose()
        except TransformException as error:
            response.message = str(error)
            return response
        if (np.linalg.norm(position - np.asarray(saved['pose'][:2])) > .10
                or abs(angle_difference(heading, saved['pose'][2])) > math.radians(15)):
            response.message = '当前位置或朝向与检查点不一致，不自动续跑。'
            return response
        requested_stage = saved.get('resume_stage')
        resume_stage = requested_stage if requested_stage in ('place_handoff', 'handoff_align', 'settle') else 'outer'
        if self.real:
            # Saved keepout regions do not identify how the centre was measured.
            # Rediscover the bowl rather than using a legacy tape-centred region.
            resume_stage = 'outer'
        if resume_stage == 'settle' and 'place' not in saved.get('keepout_regions', {}):
            response.message = '缺少本轮已确认的置物观测，不能接续放置。'
            return response
        self.start_pose, self.corners = saved['start'], saved['corners']
        self.heading = self.corners[-1]['pose'][2]
        self.run_id, self.goal_count = saved['run_id'], saved['goal_count']
        self.completed = ['pick']
        if saved.get('pick_site') is not None:
            self.field_targets['restored_pick_site'] = saved['pick_site']
        if saved.get('place_view_turned'):
            self.station_view_turned.add('place')
        for station, region in saved.get('keepout_regions', {}).items():
            self.keepout.update(region, region['stamp'], station, self.grid)
        self.geometry_ready = True
        self.operation, self.waiting_corner_station = ('pick' if resume_stage == 'outer' else 'place'), 'place'
        if resume_stage in ('handoff_align', 'settle'):
            point, yaw = saved['arrived_goal_odom']
            self.handoff_goal_odom = np.asarray(point, dtype=float), float(yaw)
            self.pick_handoff_arrived = True
            bowl = saved.get('keepout_regions', {}).get('place')
            if bowl is not None:
                self.record_place_bowl(bowl, bowl['stamp'])
        if resume_stage == 'settle':
            # The recorded short straight segment has already completed.
            self.station_handoff_complete = True
        self.active, self.phase, self.mode = True, 'running', 'hold'
        self.transition(resume_stage)
        self.place_view_checkpoint = None
        self.message = response.message = '保留本轮取物，从当前位置恢复置物观察。'
        response.success = True
        return response

    def prepare_reset(self, _, response):
        self.active = False
        self.phase = 'resetting'
        self.mode = 'hold'
        self.dock_command = Twist()
        self.message = '正在复位整套课程，等待地图和定位就绪'
        self.heartbeat()
        self.cancel_owned_goal()
        self.stop_children()
        self.publish()
        response.success = True
        response.message = self.message
        return response

    def measured_outline(self, msg):
        points = np.array([[p.x, p.y] for p in msg.polygon.points])
        if msg.header.frame_id == 'base_link' and len(points) >= 3 and np.isfinite(points).all():
            self.travel_outline = points + np.sign(points)*self.footprint_padding
            self.travel_clearance = padded_radius(points, self.footprint_padding)
            if self.field:
                self.keepout.update_envelope(self.travel_clearance, self.grid)

    @property
    def navigation_clearance(self):
        return self.chassis_clearance if self.uses_chassis_outline() else self.travel_clearance

    @property
    def navigation_outline(self):
        if self.uses_chassis_outline():
            chassis = chassis_footprint()
            return chassis + np.sign(chassis)*self.footprint_padding
        return self.travel_outline

    def local_pose(self,m):
        self.local_pose_stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9;self.local_pose_received=ros_seconds(self)
    def local_pose_fresh(self):
        stamp=getattr(self,'local_pose_stamp',None)
        return stamp is not None and ros_seconds(self)-self.local_pose_received<.7 and -.2<self.get_clock().now().nanoseconds/1e9-stamp<.7
    def expected_station(self):
        if getattr(self, 'course_stage', 'outer') in ('field_return', 'complete', 'pickup_view_drive', 'pickup_view_settle'):
            return None
        if getattr(self, 'pickup_view', None) is not None and self.course_stage in ('startup_home', 'startup_stow'):
            return None
        events = self.legs[min(len(self.corners), len(self.legs)-1)]['events']
        if 'pick' not in self.completed:
            return 'pick' if 'pick' in events else None
        if 'place' not in self.completed:
            view = getattr(self, 'placement_view', None)
            if view and not any(corner['id'] == view['after_corner'] for corner in self.corners):
                return None
            if CourseMission.place_turn_pending(self):
                return None
            return 'place'
        return None

    def placement_view_odom(self):
        view = getattr(self, 'placement_view', None)
        return self.worksite_view_odom(view, self.bowl_dimensions['height']) if view else None

    def place_turn_pending(self):
        return (getattr(self, 'placement_view', None) is not None
                and getattr(self, 'waiting_corner_station', None) == 'place'
                and any(corner['id'] == self.placement_view['after_corner'] for corner in self.corners)
                and 'place' not in self.station_view_turned)

    def worksite_view_odom(self, view, height):
        try:
            transform = matrix(self.tf.lookup_transform('odom', 'map', Time()))
            base = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
        except TransformException:
            return None
        point = (transform @ [*view['xy'], 0., 1.])[:3]
        point[2] = base[2, 3] + height
        return point

    def near_placement_view(self, target):
        if not getattr(self, 'placement_view', None):
            return True
        hint = self.placement_view_odom()
        return hint is not None and np.linalg.norm(np.asarray(target['position'][:2]) - hint[:2]) <= .35

    def near_square(self, target, square):
        if target is None or square is None:
            return False
        delta = np.asarray(target['position'][:2]) - square['position'][:2]
        return np.linalg.norm(delta) <= self.square_side / math.sqrt(2.)

    def observe_squares(self, kind, squares, base):
        key = kind + '_tape'
        old = self.field_targets.get(key)
        candidates = [square for square in squares
                      if (old is None or self.near_square(square, old))
                      and (kind != 'place' or (not self.near_square(square, self.pickup_site())
                                              and CourseMission.near_placement_view(self, square)))]
        if candidates:
            reference = old['position'][:2] if old else base
            self.field_targets[key] = min(candidates, key=lambda square:
                np.linalg.norm(np.asarray(square['position'][:2]) - reference))
        return self.field_targets.get(key)

    def pickup_site(self):
        return (self.field_targets.get('pickup_bowl') or self.field_targets.get('workpiece')
                or self.field_targets.get('pick_tape') or self.field_targets.get('restored_pick_site'))

    def observed(self,m):
        self.observation=json.loads(m.data);self.obs_time=ros_seconds(self)
        if not self.field or self.observation.get('frame') != 'odom':return
        objects = self.observation['objects']
        piece, bowl = objects.get('workpiece'), objects.get('bowl')
        kind = self.expected_station() if self.active else None
        if kind == 'pick' and self.observation['stamp'] <= (getattr(self, 'pickup_detect_after', None) or -1.):
            return
        real_place = kind == 'place' and getattr(self, 'real', False)
        square = (self.observe_squares(kind, objects.get('tapes', []), self.observation['observing_base'])
                  if kind else None)
        if kind == 'pick' and piece is not None and self.observation['stamp'] > (self.tag_stamp or -1):
            self.field_targets['workpiece'] = piece
            self.tag_stamp = self.observation['stamp']
            self.record_handoff_sample('pick_handoff', self.tag_stamp)
        if real_place:
            if bowl is not None:
                self.record_place_bowl(bowl, self.observation['stamp'])
        elif bowl and kind == 'place':
            if not self.near_square(bowl, self.pickup_site()) and self.near_placement_view(bowl):
                if square is None or self.near_square(bowl, square):
                    target = dict(bowl)
                    if square is not None:
                        target['position'] = [*square['position'][:2], bowl['position'][2]]
                    self.record_place_bowl(target, self.observation['stamp'])
        elif bowl and kind == 'pick':
            self.keepout.update(bowl, self.observation['stamp'], 'pick', self.grid)
            piece = self.field_targets.get('workpiece')
            if piece is None or self.near_square(bowl, piece):
                self.field_targets['pickup_bowl'] = bowl
                self.update_bowl(bowl, self.observation['stamp'])

    def record_place_bowl(self, bowl, stamp):
        if stamp <= self.bowl_stamp:
            return
        previous = self.field_targets.get('place_bowl')
        if getattr(self, 'real', False):
            if self.course_stage in ('settle', 'manipulate', 'field_return', 'complete'):
                return
            if self.near_square(bowl, self.pickup_site()) or not self.near_placement_view(bowl):
                return
            # Keep learned upright detections preferred over geometric depth fallbacks.
            if (previous and previous.get('source') == 'upright_rgbd'
                    and bowl.get('source') != 'upright_rgbd'):
                return
            self.field_targets['bowl'] = bowl
            self.bowl_stamp = stamp
        else:
            self.update_bowl(bowl, stamp)
        if self.bowl_stamp == stamp:
            self.keepout.update(bowl, stamp, 'place', self.grid)
            self.field_targets['place_bowl'] = bowl
            self.record_handoff_sample('place_handoff', stamp)

    def place_surface(self, msg):
        if getattr(self, 'real', False):
            return  # The real place target comes from bowl fitting, not a tape-centred cloud crop.
        if not self.active or self.expected_station() != 'place' or self.course_stage not in (
                'outer', 'drain_navigation', 'field_view', 'field_identify', 'place_handoff', 'dock'):
            return
        square = self.field_targets.get('place_tape')
        if square is None:
            return
        stamp = Time.from_msg(msg.header.stamp)
        try:
            transform = matrix(self.tf.lookup_transform('odom', msg.header.frame_id, stamp))
        except TransformException:
            return
        points = read_points_numpy(msg, field_names=['x', 'y', 'z'])
        position = place_target_from_square(points @ transform[:3, :3].T + transform[:3, 3],
                                            square['position'], **self.bowl_dimensions)
        if position is not None:
            self.record_place_bowl(dict(position=position, radius=self.bowl_dimensions['diameter']/2),
                             stamp.nanoseconds / 1e9)

    def update_bowl(self, bowl, stamp):
        if self.operation == 'place' and self.course_stage in ('settle', 'manipulate'):
            return
        if stamp <= self.bowl_stamp:
            return
        old = self.field_targets.get('bowl')
        if self.operation == 'place' and self.near_square(old, self.field_targets.get('place_tape')) and np.linalg.norm(
                np.asarray(bowl['position']) - old['position']) > .12:
            return  # Keep tracking the same physical bowl during docking.
        self.field_targets['bowl'] = bowl
        self.bowl_stamp = stamp

    def tag_observed(self, msg):
        obs = json.loads(msg.data)
        if not self.active or self.expected_station() != 'pick' or obs.get('frame') != 'odom':
            return
        if obs['stamp'] <= (getattr(self, 'pickup_detect_after', None) or -1.):
            return
        if self.tag_stamp is not None and obs['stamp'] <= self.tag_stamp:
            return
        self.tag_stamp = obs['stamp']
        self.field_targets['workpiece'] = obs['workpiece']
        self.record_handoff_sample('pick_handoff', self.tag_stamp)
        if (self.active and self.recovery is None and self.abort_check is None and self.grid is not None
                and self.course_stage in ('field_view', 'field_identify')
                and 'pick' in self.legs[len(self.corners)]['events']
                and not self.traffic.get('stop_required', True)):
            try:
                if self.select_field_face('pick', obs['workpiece']):
                    self.start_pick_dock()
            except TransformException:
                self.mode = 'hold'
                self.message = '等待工位坐标变换'
    def gimbal_updated(self, msg):
        self.gimbal_state = json.loads(msg.data)
        self.gimbal_time = ros_seconds(self)
        obs = self.gimbal_state.get('bowl_observation')
        if (obs is not None and getattr(self, 'placement_view', None) and self.active
                and self.expected_station() == 'place' and self.near_placement_view(obs)):
            if getattr(self, 'real', False):
                self.record_place_bowl(dict(obs, source='gimbal_rgbd'), obs['stamp'])
                return
            target = dict(obs)
            square = self.field_targets.get('place_tape')
            if self.near_square(target, square):
                target['position'] = [*square['position'][:2], target['position'][2]]
            self.record_place_bowl(target, obs['stamp'])
    def arm_update(self,m):self.arm_state=json.loads(m.data);self.arm_time=ros_seconds(self)
    def insert_observation(self, msg):
        steering = self.insert_heading
        if steering is None or not steering.visual:
            return
        try:
            obs = json.loads(msg.data)
            stamp = float(obs['stamp'])
            if (obs.get('finger_source') != ('rgbd' if self.real else 'tf')
                    or obs.get('frame') != 'base_link'
                    or stamp <= steering.image_stamp
                    or not -1.e-9 <= ros_seconds(self) - stamp <= self.gimbal_observation_timeout
                    or tuple(f['link'] for f in obs['fingers']) != FINGER_LINKS):
                return
            bearing, turn = jaw_target_angles(obs, self.grasp_tcp_offset)
        except (KeyError, ValueError, TypeError, IndexError):
            return
        steering.image_stamp = stamp
        steering.bearing, steering.turn_error = bearing, turn

    def observe_gyro(self, msg):
        try:
            stamp, raw = gyro_sample(msg)
        except RuntimeError:
            self.gyro_time = None
            return
        if (self.insert_heading is not None and self.insert_heading.gyro is not None
                and not self.insert_heading.observe(stamp, raw)):
            return
        self.measured_yaw_rate = raw - (self.gyro_bias if self.gyro_bias is not None else 0.)
        self.gyro_time = ros_seconds(self)

    def gyro_steering_ready(self):
        return not self.real or (self.gyro_time is not None and -1.e-9 <= ros_seconds(self) - self.gyro_time <= .4)

    def initialize_gyro(self):
        if self.gyro_bias is not None or self.active or self.phase != 'idle':
            return
        now = ros_seconds(self)
        if self.speed > .01 or now - self.odom_time > .5 or not self.gyro_steering_ready():
            return
        # Retrying this course's token replays the result on the native node,
        # without collecting a second time if the first reply was missed.
        publish_json(self.gyro_calibration_request,
                     dict(kind='calibration', token=self.gyro_calibration_token))

    def odometry(self,m):
        if not self.real:
            self.measured_yaw_rate = m.twist.twist.angular.z
        self.speed=abs(m.twist.twist.linear.x)+abs(m.twist.twist.angular.z);self.odom_time=ros_seconds(self)
    def observe_center_stop(self, msg):
        if (getattr(self, 'place_view_checkpoint', None) is None
                and not (getattr(self, 'pick_dock_checkpoint', None) or {}).get('recover_pregrasp')
                and self.course_stage not in ('settle', 'pickup_view_settle', 'pick_realign', 'handoff_align')
                and not (getattr(self, 'real', False) and self.place_turn_pending())
                and not (self.course_stage == 'outer' and getattr(self, 'waiting_corner_station', None) == 'pick')
                and not (
                self.course_stage in ('pick_handoff', 'place_handoff') and self.pick_handoff_arrived)):
            return
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if self.still_last_ns is not None and stamp <= self.still_last_ns:
            return
        twist = msg.twist.twist
        if (abs(twist.linear.x) > .002 or abs(twist.angular.z) > .002
                or self.still_last_ns is None or stamp - self.still_last_ns > 150_000_000):
            self.still_since_ns = None
        elif self.still_since_ns is None:
            self.still_since_ns = stamp
        self.still_last_ns = stamp
        self.still_received = ros_seconds(self)

    def costmap(self,m):
        o=m.info.origin;q=o.orientation;a=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        data=np.array(m.data).reshape(m.info.height,m.info.width)
        # Check the complete footprint against lethal cells; counting Nav2's
        # inscribed inflation again would inflate the robot twice during docking.
        self.local_grid=ObservedGrid(np.where(data>=100,100,np.where(data<0,-1,0)),m.info.resolution,[o.position.x,o.position.y],a)
    def ready(self):
        if getattr(self, 'gyro_calibration_token', None) is not None and self.gyro_bias is None:
            return False
        if getattr(self, 'real', False) and (not self.motion or not self.arm_state.get('ready', False) or
                                             (not self.active and self.arm_state.get('payload_offset') is not None)):
            return False
        if self.navigation_clearance is None:
            return False
        if self.field:
            if self.fixed_corners is not None and not self.tf.can_transform('map', 'base_link', Time()):
                return False
            # A map_server map is published once, with transient-local durability.
            return (self.grid is not None and self.center_costmap is not None and self.nav_active and self.nav.server_is_ready()
                    and bool(self.traffic))
        return (super().ready() and self.arm_state.get('ready', False)
                and ros_seconds(self) - self.obs_time < 1. and self.local_pose_fresh())
    def start(self, request, response):
        if getattr(self, 'gyro_calibration_token', None) is not None and self.gyro_bias is None:
            response.message = '等待本轮课程完成陀螺仪零偏校准。'
            return response
        response = super().start(request, response)
        if response.success and self.field:
            self.mode = 'hold'
            self.transition('startup_home')
            self.message = '起步前云台回正，底盘保持静止'
        return response

    def return_to_start(self, request, response):
        if self.phase != 'idle' or self.active or self.fixed_start is None:
            response.message = '仅在课程待命且已配置固定起点时可单独返航。'
        elif (not self.ready() or ros_seconds(self) - self.odom_time > .5 or self.speed > .015
              or self.arm_state.get('busy')):
            response.message = '等待定位、控制器和静止读数就绪。'
        else:
            try:
                self.pose()
            except (TransformException, ValueError) as error:
                response.message = str(error)
                return response
            self.start_pose = list(self.fixed_start)
            self.heading = self.start_pose[2]
            self.run_id = uuid.uuid4().hex[:8]
            self.pending_replies.clear()
            self.mode = 'hold'
            self.active, self.phase = True, 'running'
            self.transition('field_return')
            self.message = response.message = '仅导航回固定起点，不执行取放物。'
            response.success = True
            self.get_logger().info('RETURN ONLY ' + json.dumps(self.start_pose))
        return response

    def startup_home(self):
        if self.arm_future is None:
            if self.gimbal_home_client.service_is_ready():
                self.arm_future = self.gimbal_home_client.call_async(Trigger.Request())
            return
        if not self.arm_future.done():
            return
        try:
            reply = self.arm_future.result()
        except Exception as error:
            self.arm_future = None
            self.fail(f'起步前云台回正服务失败：{error}')
            return
        self.arm_future = None
        if reply is None or not reply.success:
            self.fail('起步前云台回正未完成' + (f'：{reply.message}' if reply else ''))
            return
        self.transition('startup_stow' if self.real else self.first_driving_stage())

    def startup_stow(self):
        client = self.arm_clients['stow']
        if self.arm_future is None:
            if client.service_is_ready():
                self.arm_future = self.owned_arm_request = client.call_async(Trigger.Request())
                self.message = '起步前等待本次收臂执行完成'
            else:
                self.message = '起步前等待机械臂收臂服务'
            return
        if not self.arm_future.done():
            return
        try:
            reply = self.arm_future.result()
        except Exception as error:
            self.fail(f'起步收臂服务失败：{error}')
            return
        if not reply.success:
            self.fail('起步收臂请求被拒绝：' + reply.message)
            return
        # Trigger acknowledges queueing. Only the terminal state of this
        # particular request grants the chassis its first navigation goal.
        if self.arm_state.get('stow_id') != reply.message:
            return
        if self.arm_state.get('phase') == 'stowed' and not self.arm_state.get('busy'):
            self.arm_future = self.owned_arm_request = None
            self.transition(self.first_driving_stage())
            self.message = '收臂完成，开始外圈导航'
        elif self.arm_state.get('phase') == 'canceled':
            self.fail('起步收臂已取消')

    def uses_chassis_outline(self):
        return (self.field and self.operation in ('pick', 'place') and self.course_stage in
                ('drain_navigation', 'field_view', 'field_identify', 'field_cancel_view',
                 'field_approach', 'pick_handoff', 'place_handoff', 'handoff_align', 'dock', 'pick_turn', 'pick_realign', 'settle',
                 'manipulate', 'back_from_station', 'verify_place'))

    def first_driving_stage(self):
        return 'pickup_view_drive' if getattr(self, 'pickup_view', None) is not None else 'outer'

    def pickup_view_step(self, stage):
        if stage == 'pickup_view_drive':
            self.mode = 'nav'
            if self.direct_future is None and self.direct_result is None:
                x, y, heading = self.pickup_view
                pose = PoseStamped()
                pose.header.frame_id = 'map'
                pose.header.stamp = self.get_clock().now().to_msg()
                pose.pose.position.x, pose.pose.position.y = x, y
                pose.pose.orientation.z, pose.pose.orientation.w = math.sin(heading/2), math.cos(heading/2)
                # Keep the configured Nav2 goal. Check final heading only after stopping.
                self.direct_future = self.nav.send_goal_async(NavigateToPose.Goal(
                    pose=pose, behavior_tree=self.pickup_view_tree))
                self.direct_target, self.direct_yaw = (x, y), heading
                self.goal_count += 1
                self.message = 'Nav2 正在前往取物观察点，云台保持回正'
                self.get_logger().info('PICK_VIEW_GOAL ' + json.dumps([x, y, heading]))
            if self.direct_future is not None and self.direct_future.done():
                self.direct_handle = self.direct_future.result()
                self.direct_future = None
                if self.direct_handle is None or not self.direct_handle.accepted:
                    self.fail('Nav2 拒收取物观察点')
                    return
                self.direct_result = self.direct_handle.get_result_async()
            if self.direct_result is not None and self.direct_result.done():
                result = self.direct_result.result()
                self.direct_handle = self.direct_result = None
                if result is None or result.status != 4:
                    self.fail('Nav2 未完成取物观察点导航')
                    return
                self.mode = 'hold'
                self.still_since_ns = self.still_last_ns = None
                self.transition('pickup_view_settle')
                self.message = '取物观察点已到，等待底盘停稳后核对朝向'
            return
        self.mode = 'hold'
        if stage == 'pickup_view_settle':
            if not self.stopped_on_odometry() or ros_seconds(self) < self.turn_retry_at:
                return
            _, actual = self.pose()
            target = self.pickup_view[2]
            error = angle_difference(target, actual)
            tolerance = math.radians(self.docking['pickup_view_trim_tolerance_deg'])
            if not math.isfinite(error):
                self.message = '取物观察点等待有效地图朝向'
                return
            if abs(error) > tolerance + 1.e-12:
                if self.real and (self.gyro_bias is None or not self.gyro_steering_ready()):
                    self.message = '取物观察点精转等待已校准的陀螺仪反馈'
                    return
                odom = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
                if not self.station_turn_clear(odom, error):
                    self.message = '取物观察点精转等待转向路径畅通'
                    return
                # The correction is relative. Never send an absolute map yaw as an odom turn.
                self.start_station_view_turn('pickup_view', error, math.atan2(odom[1, 0], odom[0, 0]) + error)
                return
            self.get_logger().info(f'PICK_VIEW_ALIGNED target={math.degrees(target):.3f}° '
                                   f'actual={math.degrees(actual):.3f}° error={math.degrees(error):+.3f}°')
            self.pickup_detect_after = ros_seconds(self)
            self.transition('pickup_view_search')
            self.message = f'取物观察点已停稳，朝向误差 {math.degrees(error):+.2f}°，开始识别取物区'
            return
        if stage == 'pickup_bowl_view':
            # A valid tag preempts the observation approach. The old Nav2
            # goal has to drain before the tag-based one can take control.
            target = self.field_targets.get('workpiece')
            if target is not None and self.select_field_face('pick', target):
                self.start_pick_dock()
                return
            self.mode = 'nav'
            if self.direct_done():
                self.mode = 'hold'
                self.pickup_bowl_view_done = True
                self.transition('pickup_view_search')
                self.message = '已到碗前观察距离，停车等标签'
            return
        if self.begin_field_station() or not getattr(self, 'real', False) or self.pickup_bowl_view_done:
            return
        frame = self.observation or {}
        bowl = frame.get('objects', {}).get('bowl')
        if (bowl is None or frame.get('frame') != 'odom'
                or frame['stamp'] <= (self.pickup_detect_after or -1.)
                or not 0. <= ros_seconds(self) - frame['stamp'] <= self.gimbal_observation_timeout):
            return
        current = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))[:2, 3]
        delta = current - np.asarray(bowl['position'][:2])
        distance = self.docking['pick_bowl_view_distance']
        if np.linalg.norm(delta) <= distance:
            self.message = '已在碗前观察距离内，停车等标签'
            return
        position, heading = self.map_handoff_pose(
            docking_pose(bowl['position'], math.atan2(delta[1], delta[0]), distance),
            matrix(self.tf.lookup_transform('map', 'odom', Time())))
        self.transition('pickup_bowl_view')
        self.direct_goal(position, heading)
        if self.mode == 'nav':
            self.message = 'Nav2 正在接近碗前观察点，云台找标签'
        self.get_logger().info(f'PICK_BOWL_VIEW goal={position.tolist()} yaw={heading:.4f} bowl={bowl["position"]}')

    def pickup_camera_view(self, tracking):
        """Choose fresh camera targets without consulting map landmarks or worksite caches."""
        if not self.active or self.course_stage in ('startup_home', 'startup_stow', 'pickup_view_drive', 'pickup_view_settle'):
            return dict(gimbal_home=True, gimbal_track=False, gimbal_scan_station=None)
        searching = (tracking and self.course_stage in (
                         'outer', 'pickup_view_search', 'pickup_bowl_view', 'drain_navigation', 'field_view', 'field_identify',
                         'field_cancel_view', 'field_approach', 'pick_handoff', 'handoff_align',
                         'dock', 'pick_turn', 'pick_realign'))
        attending_arm = tracking and self.course_stage in ('settle', 'retry_pick', 'manipulate')
        if not (searching or attending_arm):
            return {}
        observation = self.observation or {}
        objects = (observation['objects'] if observation.get('frame') == 'odom'
                   and observation['stamp'] > (getattr(self, 'pickup_detect_after', None) or -1.)
                   and 0. <= ros_seconds(self) - observation['stamp'] <= self.gimbal_observation_timeout else {})
        tag, bowl = objects.get('workpiece'), objects.get('bowl')
        squares = objects.get('tapes', [])
        reference = observation.get('observing_base', [0., 0.])
        square = min(squares, key=lambda s: np.linalg.norm(
            np.asarray(s['position'][:2]) - reference), default=None)
        return dict(gimbal_live_pickup=True, gimbal_pick_run=self.run_id if self.active else None,
                    gimbal_scan_station='pick' if self.active and searching else None, gimbal_place=False,
                    gimbal_pick_corner_search=(self.course_stage == 'outer'
                        and getattr(self, 'waiting_corner_station', None) == 'pick'
                        and 'workpiece' not in self.field_targets),
                    gimbal_track=searching or self.arm_state.get('phase') not in (
                        'recenter_after_stow', 'carry_pose', 'carrying'),
                    gimbal_pick_observation_stamp=observation['stamp'] if objects else None,
                    gimbal_pick_tag=tag['position'] if tag else None,
                    gimbal_bowl=bowl['position'] if bowl else None,
                    gimbal_square=square['position'] if square else None,
                    gimbal_square_visible=square is not None)

    def heartbeat(self):
        safe = self.active and not self.controller_timing and self.arm_state.get('phase') not in ('failed', 'feedback_hold')
        if not safe:
            self.insert_heading = None
        if not safe or self.mode == 'hold':
            self.yaw_pid.reset()
        control = {'mode': self.mode if safe else 'hold', 'chassis_only': self.uses_chassis_outline()}
        if safe and self.mode == 'dock':
            if getattr(self, 'recovery', None) and self.recovery.get('native_turn'):
                control['native_turn'] = self.recovery['native_turn']
            elif getattr(self, 'station_view_turn', None):
                control['native_turn'] = self.station_view_turn['request']
            elif self.course_stage in ('pick_turn', 'pick_realign'):
                control['native_turn'] = self.pick_turn_request
            elif self.course_stage == 'handoff_align':
                control['native_turn'] = self.handoff_turn_request
        publish_json(self.control, control)
        self.dock_pub.publish(self.dock_command if safe and self.mode=='dock' else Twist())
        tracking = self.field and self.active and self.course_stage != 'field_return' and 'pick' not in self.completed and (
            self.operation == 'pick' or 'pick' in self.legs[min(len(self.corners), len(self.legs)-1)]['events'])
        place_arm_phase = self.arm_state.get('phase')
        place_visual_alignment = (getattr(self, 'real', False) and self.course_stage == 'manipulate'
                                  and place_arm_phase in ('place_vision_align', 'place_waist', 'place_insert'))
        track_place = (self.field and self.active and self.operation == 'place'
                       and (self.course_stage in ('drain_navigation', 'field_approach', 'place_handoff',
                                                  'handoff_align', 'dock', 'settle') or place_visual_alignment))
        kind = self.expected_station() if self.field and self.active else None
        searching = bool(kind and (self.course_stage == 'outer' or
                         (self.course_stage in ('drain_navigation', 'field_view', 'field_identify')
                          and self.field_normal is None)))
        pickup_camera = self.pickup_camera_view(tracking) if self.field else {}
        real_place = kind == 'place' and getattr(self, 'real', False)
        square = self.field_targets.get(kind + '_tape') if searching and not pickup_camera and not real_place else None
        seen_squares = (self.observation or {}).get('objects', {}).get('tapes', []) if square else []
        square_visible = any(self.near_square(item, square) for item in seen_squares)
        bowl = (self.field_targets.get('place_bowl') if kind == 'place' else None)
        hint = (self.placement_view_odom() if kind == 'place' and bowl is None
                and getattr(self, 'placement_view', None) and self.waiting_corner_station == 'place' else None)
        place_square = self.field_targets.get('place_tape') if kind == 'place' and not real_place else None
        if kind == 'place' and track_place and place_square is None and getattr(self, 'placement_view', None):
            hint = self.placement_view_odom()
        scan_after_turn = (kind == 'place' and getattr(self, 'waiting_corner_station', None) == 'place'
                           and 'place' in self.station_view_turned and place_square is None and bowl is None)
        if scan_after_turn:
            hint = None
        place_aim = (bowl['position'] if bowl and (real_place or place_square is None or self.near_square(bowl, place_square))
                     else place_square['position'] if place_square and not real_place
                     else hint.tolist() if hint is not None else None)
        scan_at_station = scan_after_turn or (safe and kind == 'place' and searching and bowl is None and self.surveyed_field and not self.real
                           and self.course_stage == 'outer' and self.mode == 'hold'
                           and self.waiting_corner_station == kind
                           and not self.traffic.get('stop_required', True))
        state = dict(stage=self.course_stage,completed=self.completed,operation=self.operation,
            mode=self.mode,arm=self.arm_state,station=self.station,bay=self.bay,message=self.status_message(),
            gimbal_bowl=place_aim,
            gimbal_square=square['position'] if square else None, gimbal_find_square=searching,
            gimbal_square_visible=square_visible, gimbal_scan_station=kind if scan_at_station else None,
            gimbal_place=track_place or (searching and kind == 'place') or hint is not None,
            gimbal_place_prior=place_square is None and bowl is None,
            gimbal_track=searching or track_place or hint is not None or (tracking and self.arm_state.get('phase') not in ('recenter_after_stow','carry_pose','carrying')),
            gimbal_hold=tracking and self.course_stage == 'manipulate')
        state.update(pickup_camera)
        if getattr(self, 'pickup_view', None) is not None:
            state.update(gimbal_scan_station=None, gimbal_scan_disabled=True)
            if (not self.active or self.course_stage in
                    ('startup_home', 'startup_stow', 'pickup_view_drive', 'pickup_view_settle')):
                state['pickup_detect_after'] = None
            else:
                state['pickup_detect_after'] = getattr(self, 'pickup_detect_after', None) or 0.
        publish_json(self.course_state, state)
    def stopped_on_odometry(self):
        return (self.still_since_ns is not None and self.still_last_ns - self.still_since_ns >= 300_000_000
                and ros_seconds(self) - self.still_received < .15)

    def set_mission_period(self, seconds):
        period_ns = round(seconds * 1e9)
        if self.mission_timer.timer_period_ns != period_ns:
            self.mission_timer.timer_period_ns = period_ns
            self.mission_timer.reset()

    def transition(self,stage):
        self.insert_heading = None
        station_straight = self.field and stage == 'dock' and self.operation == 'pick'
        if stage == 'dock' and self.operation == 'place':
            self.place_axis_odom = None
        if stage in ('pick_handoff', 'place_handoff'):
            self.pick_handoff_arrived = False
            self.pick_handoff_retarget = None
            self.pick_handoff_checked_tag = None
            self.pick_handoff_next_check_ns = None
            self.handoff_samples = deque()
            self.handoff_shift = None
            self.handoff_goal_odom = self.handoff_sent_tf = None
            self.handoff_turn_request = None
            self.handoff_turn_done = False
            self.handoff_final_retry = False
            self.station_handoff_complete = False
            self.direct_nominal = None
        self.set_mission_period(self.docking['pick_control_period'] if station_straight else self.MISSION_PERIOD)
        if stage == 'settle':
            self.still_since_ns = self.still_last_ns = None
        self.yaw_pid.reset()
        self.course_stage=stage;self.stage_time=self.get_clock().now().nanoseconds/1e9;self.dock_command=Twist()
        self.get_logger().info('COURSE '+stage)
    def stop_children(self):
        self.insert_heading = None
        self.set_mission_period(self.MISSION_PERIOD)
        if getattr(self, 'recovery', None) and self.recovery['action']:
            self.stopping_recovery = self.recovery['action']
            self.stopping_recovery.cancel()
        self.recovery = self.abort_check = None
        self.station_view_turn = None
        self.pending_direct_goal = None
        self.pick_handoff_retarget = None
        self.handoff_turn_request = None
        self.mode='hold';self.dock_command=Twist()
        if getattr(self,'direct_handle',None):self.direct_handle.cancel_goal_async()
        elif getattr(self,'direct_future',None):
            self.direct_future.add_done_callback(lambda f: f.result().cancel_goal_async()
                                                 if f.result() and f.result().accepted else None)
        # A delayed service reply must never cancel a subsequent manual stow.
        pending, self.owned_arm_request = self.owned_arm_request, None
        if pending is not None:
            if pending.done():
                self.cancel_arm_request(pending)
            else:
                pending.add_done_callback(self.cancel_arm_request)

    def cancel_arm_request(self, future):
        try:
            reply = future.result()
            if not reply or not reply.success:
                return
            request = CancelGoal.Request()
            request.goal_info.goal_id.uuid = list(uuid.UUID(reply.message).bytes)
            self.cancel_arm_goal.call_async(request)
        except Exception as error:
            self.get_logger().error(f'课程机械臂取消请求未发出：{error}')

    def fail(self,message):
        self.stop_children()
        super().fail(message)
    def cancel(self,q,r):
        if self.active:self.stop_children()
        return super().cancel(q,r)
    def pause_outer(self):
        p,a=self.pose();self.resume_pose=[*p.tolist(),a]
        self.mode='hold';self.cancel_owned_goal();self.transition('drain_navigation')
    def uncertain(self,error):
        if self.course_stage in ('outer', 'field_return'):
            if self.course_stage == 'field_return':
                self.mode = 'hold'
            super().uncertain(error)
        elif self.field and isinstance(error, TransformException):
            self.mode='hold';self.dock_command=Twist();self.message='等待工位坐标变换'
        else:self.fail('Station/parking observation or navigation failed: '+str(error))
    def observed_target(self,kind):
        if not self.observation or ros_seconds(self)-self.obs_time>.5:return None
        objects=self.observation['objects']
        if 'box' not in objects:return None
        cube_visible=kind=='pick' and 'cube' in objects
        target=objects['cube' if cube_visible else 'box'];t=matrix(self.tf.lookup_transform('base_link','odom',Time()))
        p=t[:3,:3]@np.array(target['position'])+t[:3,3]
        if not cube_visible:p[0]-=.05
        if p[0]<.15 or np.linalg.norm(p[:2])>self.cfg['station_search_range']:return None
        return p
    def dock_safe(self,command):
        if self.local_grid is None:return False
        t=matrix(self.tf.lookup_transform('odom','base_link',Time()));p=t[:2,3];a=math.atan2(t[1,0],t[0,0])
        return swept_free(self.local_grid,self.footprint,p,a,np.empty((0,2)),turn=command.angular.z*.5,travel=command.linear.x*.5,padding=.006)
    def insert_with_base(self, request):
        self.dock_command = Twist()
        self.mode = 'hold'
        now = ros_seconds(self)
        if not 0. <= now - self.odom_time <= .5:
            self.insert_heading = None
            self.message = '工位进退等待新里程计，保持停车'
            return
        pose = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
        position = pose[:2, 3]
        direction = request.get('direction', 1)
        remaining = direction * float((request['goal'] - position) @ request['axis'])
        if remaining <= 0. or self.finished_insert == request['token']:
            self.finished_insert = request['token']
            self.insert_heading = None
            self.set_mission_period(self.MISSION_PERIOD)
            if self.speed <= .002:
                self.insert_done.publish(String(data=request['token']))
            return
        speed = direction * min(self.docking['insert_speed'], max(.003, remaining))
        omega = 0.
        if direction > 0:
            # Final pickup and placement insertions use odometry and steering only.
            heading = math.atan2(pose[1, 0], pose[0, 0])
            self.set_mission_period(.05)
            visual = self.arm_state.get('phase') == 'base_insert'
            if self.insert_heading is None or self.insert_heading.token != request['token']:
                self.insert_heading = None
                if not visual and self.real and (self.gyro_bias is None or not self.gyro_steering_ready()):
                    self.message = '前插等待本段首次有效陀螺仪反馈'
                    return
                self.insert_heading = InsertionHeading(
                    request, heading, self.gyro_bias if self.real else None,
                    visual=visual, started=now, deadband=math.radians(self.docking['insert_deadband_deg']))
            steering = self.insert_heading
            rate = self.measured_yaw_rate
            if visual and self.real and (self.gyro_bias is None or not self.gyro_steering_ready()):
                rate = 0.  # The gyro supplies damping only. Vision determines the steering error.
            omega = steering.command(heading, rate, now, self.docking['insert_yaw_limit'])
            if omega is None:
                self.message = ('前插等待本段同帧物块和双指' if visual else '前插等待本段首次有效陀螺仪反馈')
                return
            action = '沿用上次航向指令' if steering.holding else '航向修正'
            detail = f'夹爪偏角 {math.degrees(steering.bearing):+.2f}°，' if visual else ''
            self.message = f'前插剩余 {remaining*1000:.1f} mm，{detail}{action} {math.degrees(omega):+.2f}°/s'
        else:
            self.insert_heading = None
            if self.local_grid is None:
                return
            heading = math.atan2(pose[1, 0], pose[0, 0])
            outline = self.footprint if self.arm_state.get('phase') == 'pregrasp_retreat' else chassis_footprint()
            if not swept_free(self.local_grid, outline, position, heading, np.empty((0, 2)),
                              travel=direction * remaining, padding=.006):
                self.fail('工位后退路径被局部代价地图阻挡，底盘保持停止')
                return
        self.mode = 'dock'
        self.dock_command.linear.x = speed
        self.dock_command.angular.z = omega

    def planner_log(self, msg):
        if msg.name.rsplit('.', 1)[-1] == 'planner_server' and 'starting point in lethal space' in msg.msg.lower():
            self.planner_rejection_ns = Time.from_msg(msg.stamp).nanoseconds

    def navigate(self, target, angle, kind):
        view = getattr(self, 'placement_view', None)
        if (view and kind == 'corner' and self.fixed_corners is not None and self.corners
                and self.route['transitions'][len(self.corners)]['id'] == view['after_corner']):
            # Arrive facing down the incoming leg. The explicit left turn
            # owns the change to the outgoing heading.
            angle = self.heading
        self.plan_started_ns = self.get_clock().now().nanoseconds
        return super().navigate(target, angle, kind)

    def navigate_mapped_corner(self):
        if self.fixed_corners is not None:
            if self.waiting_corner_station and self.waiting_corner_station not in self.completed:
                self.mode = 'hold'
                kind = self.waiting_corner_station
                self.message = ('已到左下角，等待执行置物观察左转' if self.place_turn_pending() else
                                f'已到固定地图拐角，扫视并等待识别 {kind} 工位')
                if kind == 'pick':
                    self.search_pick_from_corner()
                else:
                    self.face_station_view(kind)
                return True
            self.waiting_corner_station = None
            return super().navigate_mapped_corner()
        count = len(self.corners)
        if not self.field or self.expected_station() is not None:
            # Explore this edge until its required station has been observed and serviced.
            return False
        inset = max(self.get_parameter('preferred_wall_clearance').value, self.navigation_clearance)
        match = self.grid.mapped_outer_corners(self.start_pose, self.corners, inset)
        if match is None:
            return False
        corners, headings = match
        # A short local bend may have prematurely advanced the route. Revisit that
        # physical corner without adding a fifth turn or replaying the station.
        repair = count > 0 and np.linalg.norm(self.corners[-1]['pose'][:2] - corners[count-1]) > 2*inset
        index = count-1 if repair else count
        if index == len(corners):
            return False
        nominal = corners[index]
        cm = self.center_costmap
        span = math.ceil(inset / cm.resolution)
        cells = np.arange(-span, span+1)
        offsets = np.stack(np.meshgrid(cells, cells), axis=-1).reshape(-1, 2)
        points = cm.centers(nominal)[0] + offsets * cm.resolution
        distance = np.linalg.norm(points-nominal, axis=1)
        valid = ((distance <= inset) & (self.grid.distance(points) >= self.navigation_clearance)
                 & cm.free(points, excluded=self.rejected_goals))
        if not valid.any():
            return False
        target = points[np.argmin(np.where(valid, distance, np.inf))]
        self.get_logger().info(f"SLAM 外墙匹配 {self.route['transitions'][index]['id']} "
                               f"车心目标 {target.tolist()}，修正此前转角={repair}")
        self.navigate(target, headings[index], 'rejoin_corner' if repair else 'corner')
        return True

    def search_pick_from_corner(self):
        if 'workpiece' in self.field_targets:
            return
        if not self.stopped_on_odometry():
            self.pick_corner_search_since_ns = None
            return
        now_ns = self.get_clock().now().nanoseconds
        if self.pick_corner_search_since_ns is None:
            self.pick_corner_search_since_ns = now_ns
        search_ns = round(self.docking['pick_corner_search_seconds'] * 1e9)
        if ros_seconds(self) < self.turn_retry_at or (self.pick_corner_turn_heading is None and
                now_ns - self.pick_corner_search_since_ns < search_ns):
            return
        if self.real and self.gyro_bias is None:
            self.message = '取物扫视：等待陀螺仪就绪'
            return
        odom = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
        yaw = math.atan2(odom[1, 0], odom[0, 0])
        if self.pick_corner_turn_heading is None:
            self.pick_corner_turn_heading = yaw - math.pi / 2
        turn = angle_difference(self.pick_corner_turn_heading, yaw)
        if abs(turn) <= .00192688435:
            self.pick_corner_search_since_ns = self.pick_corner_turn_heading = None
            return
        if not self.station_turn_clear(odom, turn):
            self.message = '取物扫视：右转扫掠区受阻，保持停车'
            return
        self.station_view_retry = None
        self.start_station_view_turn('pick', turn, self.pick_corner_turn_heading)
        self.message = '取物区未识别，底盘右转并继续扫视'

    def face_station_view(self, kind):
        fixed_turn = kind == 'place' and CourseMission.place_turn_pending(self)
        if kind != 'place' or (not fixed_turn and (
                not getattr(self, 'real', False) or not self.gimbal_state.get('ready'))):
            return
        if ros_seconds(self) < self.turn_retry_at:
            self.message = '底盘反馈暂时中断，保持停车，等待续转'
            return
        hint = self.placement_view
        if not hint or kind in self.station_view_turned or (not fixed_turn and self.gimbal_state.get('visible')):
            return
        if (self.sending is not None or self.result is not None or self.arm_state.get('busy')
                or self.speed > .015 or ros_seconds(self) - self.odom_time > .5):
            return
        odom = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
        odom_yaw = math.atan2(odom[1, 0], odom[0, 0])
        if fixed_turn:
            if self.place_turn_heading is None:
                left = math.radians(self.docking.get('place_corner_turn_deg', 60.))
                if self.real:
                    if not self.stopped_on_odometry():
                        self.message = '左下角：等待底盘停稳再检查朝向'
                        return
                    _, map_yaw = self.pose()
                    down_error = angle_difference(-math.pi / 2, map_yaw)
                    tolerance = math.radians(self.docking['place_corner_down_tolerance_deg'])
                    if abs(down_error) > tolerance:
                        if self.gyro_bias is None or not self.gyro_steering_ready() or not self.station_turn_clear(odom, down_error):
                            self.message = '左下角朝下精转暂不可用，保持停车'
                            return
                        self.start_station_view_turn(kind, down_error, odom_yaw + down_error,
                                                     fixed=True, align_down=True)
                        return
                    self.place_turn_map_heading = angle_difference(map_yaw + left, 0.)
                self.place_turn_heading = odom_yaw + left
            turn = angle_difference(self.place_turn_heading, odom_yaw)
        else:
            position, heading = self.pose()
            offset = np.asarray(hint['xy']) - position
            turn = angle_difference(math.atan2(offset[1], offset[0]), heading)
        trigger = .00192688435 if self.station_view_retry == kind else self.docking['station_view_turn_trigger']
        if abs(turn) <= trigger:
            if self.station_view_retry == kind:
                self.station_view_turned.add(kind)
                self.station_view_retry = None
            return
        if (self.real and self.gyro_bias is None) or not self.station_turn_clear(odom, turn):
            self.message = '置物/取物观察方向不可直接转向，保持停车：检查陀螺仪与轮廓净空'
            return
        if not fixed_turn:
            self.station_view_turned.add(kind)
        self.station_view_retry = None
        self.start_station_view_turn(kind, turn, odom_yaw + turn, fixed=fixed_turn)

    def start_station_view_turn(self, kind, turn, heading, *, fixed=False, align_down=False):
        request = dict(token=uuid.uuid4().hex, turn_deg=math.degrees(turn))
        if align_down or kind == 'pickup_view':
            request['kind'] = 'handoff_align'  # Native trim PID with its normal gyro and settling behavior.
        self.station_view_turn = dict(request=request, heading=heading, kind=kind, fixed=fixed, align_down=align_down)
        self.mode = 'dock'
        self.dock_command = Twist()
        self.message = (f'取物观察点精转 {request["turn_deg"]:+.2f}°' if kind == 'pickup_view' else
                        f'左下角朝下精转 {request["turn_deg"]:+.1f}°' if align_down else
                        f'置物观察转向 {request["turn_deg"]:+.1f}°' if fixed else
                        f'工位不在视野内，底盘转向 {request["turn_deg"]:+.1f}°')
        self.get_logger().info('STATION_VIEW_TURN ' + json.dumps(dict(request, kind=kind, align_down=align_down)))

    def station_turn_clear(self, odom, turn):
        if self.local_grid is None or self.grid is None or getattr(self, 'travel_outline', None) is None:
            return False
        pos, yaw_map = self.pose()
        return all(swept_free(grid, self.travel_outline, center, yaw, (), turn=turn, padding=.006)
                   for grid, center, yaw in ((self.local_grid, odom[:2, 3], math.atan2(odom[1, 0], odom[0, 0])),
                                             (self.grid, pos, yaw_map)))

    def update_station_view_turn(self):
        self.mode = 'hold'
        odom = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
        remaining = angle_difference(self.station_view_turn['heading'], math.atan2(odom[1, 0], odom[0, 0]))
        self.dock_command = Twist()
        if not self.station_turn_clear(odom, remaining):
            self.mode = 'hold'
            self.station_view_turn = None
            self.fail('工位观察转向路径被局部代价地图阻挡')
            return
        self.mode = 'dock'

    def finish_semantic_goal(self, goal):
        if self.course_stage == 'field_return' and goal['kind'] == 'return':
            self.completed.append('return')
            self.mode = 'hold'
            self.active = False
            self.phase = 'done'
            self.transition('complete')
            self.message = ('完整课程完成：取物、放置并返回起点' if 'place' in self.completed
                            else '已返回固定起点')
            self.get_logger().info('COURSE COMPLETE '+str(self.pose()[0].tolist()))
            return
        if self.fixed_corners is not None and goal['kind'] == 'corner':
            events = self.legs[len(self.corners)]['events']
            for event in events:
                if event in ('pick', 'place') and event not in self.completed:
                    self.waiting_corner_station = event
                    if event == 'pick':
                        self.still_since_ns = self.still_last_ns = None
                        self.mode = 'hold'
                    return
        if goal['kind'] == 'rejoin_corner':
            self.corners[-1]['pose'] = [goal['x'], goal['y'], goal['yaw']]
            self.heading = goal['yaw']
            self.rejected_goals.clear()
            return
        super().finish_semantic_goal(goal)
        view = getattr(self, 'placement_view', None)
        if (view and goal['kind'] == 'corner' and 'pick' in self.completed and 'place' not in self.completed
                and self.corners and self.corners[-1]['id'] == view['after_corner']):
            self.waiting_corner_station = 'place'
            self.mode = 'hold'
            self.message = '左下角已到，准备左转后扫视置物区'
            self.get_logger().info('PLACE_VIEW_PRIOR ' + json.dumps(view))

    def on_center_costmap(self, msg):
        super().on_center_costmap(msg)
        self.costmap_stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds

    def check_aborted_start(self, resume, reason):
        self.abort_check = (resume, reason, self.get_clock().now().nanoseconds)
        self.mode = 'hold'
        self.message = '导航中止，等待最新全局图核查起点'

    def finish_abort_check(self):
        resume, reason, stamp = self.abort_check
        planner_blocked = 0 < self.plan_started_ns <= self.planner_rejection_ns
        if not planner_blocked and self.costmap_stamp_ns <= stamp:
            return
        self.abort_check = None
        if planner_blocked or self.start_blocked():
            goal = self.goal.copy() if resume == 'outer_goal' else dict(zip(('x','y'), self.direct_target))
            self.begin_recovery(resume, goal)
            if resume == 'outer_goal':
                self.goal = self.result = self.nav_handle = None
        elif resume == 'outer_goal':
            super().reselect_outer_goal(reason)
        else:
            self.handle_direct_endpoint()

    def start_blocked(self):
        return self.field and self.center_costmap is not None and center_cost(self.center_costmap, self.pose()[0]) >= 253

    def begin_recovery(self, resume, goal=None):
        self.recovery = dict(resume=resume, goal=goal, action=None, target=None, translating=False,
                             rebuild=True, clear_future=None, cleared_ns=None)
        self.mode = 'hold'
        self.phase = 'recovering_start'
        self.message = '全局车心起点不可用，保留任务目标并查找局部出口'
        self.get_logger().warn(f"START_RECOVERY stage={self.course_stage} resume={resume} goal={goal}")

    def reselect_outer_goal(self, reason):
        if self.field and not self.canceling_invalid_goal:
            self.check_aborted_start('outer_goal', reason)
            return
        super().reselect_outer_goal(reason)

    def recovery_step(self):
        state = self.recovery
        self.mode = 'hold'
        action = state['action']
        if self.traffic.get('stop_required', True):
            if action:
                action.cancel()
            self.message = '交通停车，保留脱困任务'
            return
        if self.center_costmap is None or self.grid is None or self.local_grid is None:
            if action:
                action.cancel()
            self.message = '脱困等待地图'
            return
        if state['rebuild']:
            self.message = '停车，等待 Nav2 从占据栅格重建全局代价地图'
            if state['clear_future'] is None:
                if self.clear_global.service_is_ready():
                    state['clear_future'] = self.clear_global.call_async(ClearEntireCostmap.Request())
                return
            future = state['clear_future']
            if not future.done():
                return
            if future.cancelled() or future.exception() is not None or future.result() is None:
                self.fail('全局代价地图重建服务失败')
                return
            if state['cleared_ns'] is None:
                state['cleared_ns'] = self.get_clock().now().nanoseconds
            if self.costmap_stamp_ns <= state['cleared_ns']:
                return
            start, _ = self.pose()
            self.get_logger().info(f'START_RECHECK pose={start.tolist()} cost={center_cost(self.center_costmap, start)} '
                                   f'map_stamp_ns={self.costmap_stamp_ns}')
            state['rebuild'] = False
        start, heading = self.pose()
        odom = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
        pos = odom[:2, 3]
        angle = math.atan2(odom[1, 0], odom[0, 0])
        grids = [(self.grid, start, heading), (self.local_grid, pos, angle)]
        cost = center_cost(self.center_costmap, start)
        if state.get('native_turn'):
            remaining = math.remainder(state['end_heading'] - angle, math.tau)
            if 253 <= cost < 255 and safe_motion(grids, self.travel_outline, remaining, 0.):
                self.mode = 'dock'
                self.dock_command = Twist()
            return
        if action:
            status = action.status()
            if status is None:
                if cost < 253 or cost == 255:
                    action.cancel()
                elif not action.canceled:
                    # Check updated SLAM and local grids along the remaining behavior.
                    turn = math.remainder(state['end_heading'] - angle, math.tau)
                    travel = 0.
                    if state['translating']:
                        travel = (state['target'] - pos) @ np.array([math.cos(angle), math.sin(angle)])
                        turn = 0.
                    if safe_motion(grids, self.travel_outline, turn, travel):
                        self.mode = 'nav'
                    else:
                        action.cancel()
                return
            state['action'] = None
            if not action.canceled and status != 4:
                self.fail(f'Nav2 脱困动作中止，状态 {status}')
                return
            if action.canceled or state['translating']:
                state['target'] = None
        # Settle before classifying the start or issuing a different behavior.
        if self.speed > .002:
            return
        if cost < 253:
            self.recovery = None
            self.phase = 'running'
            self.get_logger().info(f"START_RECOVERED pose={start.tolist()} cost={cost} resume={state['resume']}")
            if state['resume'] == 'outer_goal':
                g = state['goal']
                if self.endpoint_invalid([g['x'], g['y']]):
                    self.remember_rejection([g['x'], g['y']], '脱困后原终点失效')
                else:
                    self.mode = 'nav'
                    self.navigate([g['x'], g['y']], g['yaw'], g['kind'])
            elif state['resume'] == 'direct':
                if self.course_stage in ('pick_handoff', 'place_handoff'):
                    self.send_pick_handoff(self.handoff_goal_odom)
                else:
                    self.direct_goal(*self.direct_nominal)
            return
        if cost == 255:
            self.fail('脱困起点在未知区域或地图外')
            return
        if state['target'] is None:
            g = state['goal']
            route = find_exit(self.center_costmap, grids, self.travel_outline,
                              [g['x'], g['y']] if g else None)
            if route is None:
                self.fail('全局起点不可用，已知地图与实测整车轮廓内没有安全的短程出口')
                return
            turn, travel, target = route
            state['end_heading'] = angle + turn
            state['target'] = pos + travel * np.array([math.cos(angle + turn), math.sin(angle + turn)])
            self.get_logger().info(f"START_EXIT start={start.tolist()} target={target.tolist()} turn={turn:.4f} travel={travel:.4f}")
        else:
            # The spin completed. Execute from the measured pose and heading.
            turn = 0.
            travel = (state['target'] - pos) @ np.array([math.cos(angle), math.sin(angle)])
        spinning = abs(turn) > 1e-6
        if not safe_motion(grids, self.travel_outline, turn, travel):
            state['target'] = None
            return
        if spinning and self.real:
            state['native_turn'] = dict(token=uuid.uuid4().hex, turn_deg=math.degrees(turn))
            self.dock_command = Twist()
            self.mode = 'dock'
            self.message = '陀螺仪闭环脱困转向'
            return
        kind = Spin if spinning else BackUp if travel < 0 else DriveOnHeading
        client = self.escape_clients[kind]
        if not client.server_is_ready():
            state['target'] = None
            self.message = '等待 Nav2 脱困动作服务'
            return
        request = kind.Goal()
        if spinning:
            request.target_yaw = float(turn)
        else:
            request.target.x = float(travel)
            request.speed = self.cfg.get('backup_speed', .035)
        state['translating'] = not spinning
        state['action'] = RecoveryAction(client, request)
        self.message = '局部扫掠可通行，车心正在退出全局膨胀带'
        self.mode = 'nav'

    def direct_goal(self,position,angle):
        self.direct_in_range = False
        self.direct_nominal = (position, angle)
        precision_pickup = self.course_stage in ('pick_handoff', 'place_handoff')
        exact_goal = precision_pickup or self.course_stage == 'pickup_bowl_view'
        if self.start_blocked():
            self.pending_direct_goal = None
            self.begin_recovery('direct', dict(x=position[0], y=position[1]))
            return
        if exact_goal:
            try:
                self.check_center_goal(position)
                target = np.asarray(position)
            except ValueError:
                target = None
        else:
            target = self.nearby_destination(position)
        if self.course_stage == 'field_view' and self.endpoint_invalid(position):
            radius = self.docking['inspection_distance']
            view_axis = np.array([math.cos(angle), math.sin(angle)])
            station = np.asarray(position) + radius * view_axis
            cm = self.center_costmap
            if target is None and cm is not None:
                # Other views of the same station at the configured observation distance.
                count = math.ceil(2 * math.pi * radius / cm.resolution)
                angles = angle + np.arange(count) * (2 * math.pi / count)
                views = station - radius * np.column_stack((np.cos(angles), np.sin(angles)))
                views = views[cm.free(views, excluded=self.rejected_goals)]
                if len(views):
                    target = views[np.argmin(np.linalg.norm(views - position, axis=1))]
            if target is not None:
                angle = math.atan2(station[1] - target[1], station[0] - target[0])
        if target is None:
            self.pending_direct_goal = self.direct_nominal
            self.mode = 'hold'
            self.message = ('等待工位出现可通行的精确交接点' if precision_pickup
                            else '碗前观察点不可通行，保持停车' if exact_goal
                            else '等待工位附近出现可通行的替代目标')
            return
        self.controller_timing = ''
        self.plan_started_ns = self.get_clock().now().nanoseconds
        self.direct_yaw = angle
        self.direct_target = target
        self.canceling_direct_goal = False
        self.message = 'Nav2 正在前往工位目标'
        self.phase = 'running'
        self.pending_direct_goal = None
        if not exact_goal and np.linalg.norm(target - self.pose()[0]) <= MIN_SEMANTIC_DISTANCE:
            self.direct_in_range = True
            self.mode = 'hold'
            self.message = '已在工位导航点 10 cm 内，转入下一阶段'
            return
        from geometry_msgs.msg import PoseStamped
        pose=PoseStamped();pose.header.frame_id='map';pose.header.stamp=self.get_clock().now().to_msg();pose.pose.position.x=float(target[0]);pose.pose.position.y=float(target[1]);pose.pose.orientation.z=math.sin(angle/2);pose.pose.orientation.w=math.cos(angle/2)
        goal = NavigateToPose.Goal(pose=pose)
        if exact_goal:
            goal.behavior_tree = self.pickup_handoff_tree
        if precision_pickup:
            self.pick_handoff_checked_tag = self.handoff_observation_stamp()
            period_ns = round(self.docking['pick_handoff_refresh_period'] * 1e9)
            self.pick_handoff_next_check_ns = self.plan_started_ns + period_ns
            self.handoff_samples = deque()
            kind = 'PLACE' if self.course_stage == 'place_handoff' else 'PICK'
            source = 'bowl' if kind == 'PLACE' else 'tag'
            self.get_logger().info(f'{kind}_NAV_HANDOFF goal={target.tolist()} yaw={angle:.4f} '
                                   f'{source}={self.pick_handoff_checked_tag}')
        self.direct_future=self.nav.send_goal_async(goal);self.mode='nav'
        return True

    def reported_goal(self):
        if self.direct_target is not None and (self.direct_result is not None or
                self.direct_future is not None or self.course_stage in
                ('pickup_view_drive', 'pickup_view_settle', 'pickup_view_search', 'pickup_bowl_view',
                 'field_view', 'field_approach', 'pick_handoff', 'place_handoff', 'field_leave_pick', 'park_enter', 'park_exit')):
            return dict(x=float(self.direct_target[0]), y=float(self.direct_target[1]),
                        yaw=self.direct_yaw, kind=self.course_stage)
        return super().reported_goal()

    def reselect_direct_goal(self):
        if self.field and not self.canceling_direct_goal:
            self.direct_handle = self.direct_result = None
            self.check_aborted_start('direct', '工位导航动作未完成')
            return
        self.handle_direct_endpoint()

    def handle_direct_endpoint(self):
        if not self.endpoint_invalid(self.direct_target):
            self.direct_handle = self.direct_result = None
            self.fail('工位导航动作未完成；终点未证实禁行，保留原目标并停车')
            return
        self.remember_rejection(self.direct_target, '工位终点已变成禁行格')
        self.pending_direct_goal = self.direct_nominal
        self.direct_handle = self.direct_result = None
        self.canceling_direct_goal = False
        self.mode = 'hold'

    def direct_done(self):
        if getattr(self, "direct_in_range", False):
            self.direct_in_range = False
            return True
        if self.pending_direct_goal is not None:
            self.direct_goal(*self.pending_direct_goal)
            return False
        if self.direct_future and self.direct_future.done():
            self.direct_handle=self.direct_future.result();self.direct_future=None
            if not self.direct_handle or not self.direct_handle.accepted:
                self.reselect_direct_goal()
                return False
            self.direct_result=self.direct_handle.get_result_async()
        if self.direct_result and self.direct_result.done():
            result=self.direct_result.result();self.direct_result=None;self.direct_handle=None
            if self.canceling_direct_goal or result.status == 6:
                self.reselect_direct_goal()
                return False
            if result.status!=4:raise ValueError('Detour navigation failed')
            return True
        if self.direct_handle is not None and not self.canceling_direct_goal and self.endpoint_invalid(self.direct_target):
            self.direct_handle.cancel_goal_async()
            self.canceling_direct_goal = True
        return False

    def field_target(self):
        key = 'workpiece' if self.operation == 'pick' else 'bowl'
        return key, self.field_targets.get('place_bowl' if self.operation == 'place' else key)

    def field_goal(self, target, normal, distance, transform):
        return self.map_handoff_pose(docking_pose(target['position'], normal, distance), transform)

    @staticmethod
    def map_handoff_pose(goal_odom, transform):
        xy, heading = goal_odom
        p = transform @ np.array([*xy, 0., 1.])
        return p[:2], heading + math.atan2(transform[1, 0], transform[0, 0])

    def select_field_face(self, kind, target):
        p, _ = self.pose()
        odom_to_map = matrix(self.tf.lookup_transform('map', 'odom', Time()))
        center = (odom_to_map @ np.array([*target['position'], 1.]))[:2]
        if np.linalg.norm(center - p) > self.cfg['station_search_range']:return False
        dx, dy = p - center
        heading = math.atan2(dy, dx) - math.atan2(odom_to_map[1, 0], odom_to_map[0, 0])
        use_handoff = bool(getattr(self, 'pickup_handoff_tree', ''))
        center_pick = kind == 'pick' and use_handoff
        initial = target['yaw'] if kind == 'pick' and not center_pick else heading
        if center_pick:
            distance = self.docking['pick_distance'] + self.docking['pick_straight_distance']
        elif kind == 'place' and use_handoff:
            record = self.arm_state.get('pick_record')
            if not record:
                return False
            distance = record['distance'] + self.docking['place_straight_distance']
        else:
            distance = self.docking['approach_distance']
        normals = [initial + i * math.pi / 2 for i in range(4)]
        candidates = []
        for normal in normals:
            near, _ = self.field_goal(target, normal, distance, odom_to_map)
            if self.center_costmap is None or not self.center_costmap.free(near, allow_unknown=True)[0]:
                continue
            candidates.append((float(np.linalg.norm(near - p)), normal))
        if not candidates:return False
        self.operation = kind
        self.field_normal = min(candidates)[1]
        # A Nav2 handoff keeps its approach bearing in odom, independently of tag rotation.
        self.field_face = None if center_pick else round((self.field_normal - initial) / (math.pi / 2))
        return True

    def start_pick_dock(self):
        if getattr(self, 'pickup_handoff_tree', ''):
            # Drain the outstanding Nav2 action before sending the next one.
            self.cancel_owned_goal()
            self.cancel_place_view()
            return
        self.pending_direct_goal = None
        self.cancel_owned_goal()
        self.result = self.nav_handle = self.sending = self.goal = None
        if self.direct_handle is not None:
            self.direct_handle.cancel_goal_async()
        elif self.direct_future is not None:
            self.direct_future.add_done_callback(lambda f: f.result().cancel_goal_async()
                                                if f.result() and f.result().accepted else None)
        self.direct_handle = self.direct_future = self.direct_result = None
        self.field_inspection = None
        self.inspect_here = False
        self.align_point = None
        self.pick_straight = False
        _, target = self.field_target()
        pose = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
        dx, dy, heading = self.docking_error(target, pose)
        lead = self.docking['pick_straight_distance']
        fits = straight_pick_fits(dx, dy, heading, self.docking['pick_distance'], self.pick_side_room)
        if not fits and dx <= max(lead, abs(dy)):
            # A side view can already be on the parking plane. Approach the
            # selected face from its normal before handing off to visual tracking.
            normal = target['yaw'] + self.field_face * math.pi / 2
            goal, yaw = self.field_goal(target, normal, self.docking['approach_distance'],
                                       matrix(self.tf.lookup_transform('map', 'odom', Time())))
            self.transition('field_approach')
            self.direct_goal(goal, yaw)
            self.heartbeat()
            self.get_logger().info(f'PICK_STAGE dx={dx:.4f} dy={dy:.4f} heading={heading:.4f}')
            return
        self.transition('dock')
        self.field_dock()
        self.heartbeat()
        self.get_logger().info(f'PICK_HANDOFF tag={self.tag_stamp} face={self.field_face} '
                               f'v={self.dock_command.linear.x:.4f} w={self.dock_command.angular.z:.4f}')

    def pick_handoff_pose_odom(self):
        _, target = self.field_target()
        if target is None:
            return None
        if self.field_normal is None and not self.select_field_face('pick', target):
            return None
        distance = self.docking['pick_distance'] + self.docking['pick_straight_distance']
        return docking_pose(target['position'], self.field_normal, distance)

    def handoff_observation_stamp(self):
        return self.bowl_stamp if getattr(self, 'course_stage', '') == 'place_handoff' else self.tag_stamp

    def station_handoff_pose_odom(self):
        if getattr(self, 'course_stage', '') != 'place_handoff':
            return self.pick_handoff_pose_odom()
        _, bowl = self.field_target()
        record = self.arm_state.get('pick_record')
        if bowl is None or record is None:
            return None
        if self.field_normal is None and not self.select_field_face('place', bowl):
            return None
        distance = record['distance'] + self.docking['place_straight_distance']
        return docking_pose(bowl['position'], self.field_normal, distance)

    def send_pick_handoff(self, goal_odom=None):
        if goal_odom is None:
            # Keep the selected odom target if TF went missing during submission.
            goal_odom = (self.handoff_goal_odom if self.direct_nominal is None
                         else None)
            if goal_odom is None:
                goal_odom = self.station_handoff_pose_odom()
        if goal_odom is None:
            self.mode = 'hold'
            self.message = '等待工位中心和停车距离'
            return
        self.handoff_goal_odom = goal_odom
        try:
            tf = self.tf.lookup_transform('map', 'odom', Time())
        except TransformException:
            self.direct_nominal = None
            self.mode = 'hold'
            self.message = '等待工位坐标变换，保留已选交接点'
            return
        transform = matrix(tf)
        if self.direct_goal(*self.map_handoff_pose(goal_odom, transform)):
            stamp = Time.from_msg(tf.header.stamp).nanoseconds
            self.handoff_sent_tf = (stamp, transform)
            kind = 'PLACE' if self.course_stage == 'place_handoff' else 'PICK'
            self.get_logger().info(f'{kind}_NAV_ODOM_GOAL xy={np.asarray(goal_odom[0]).tolist()} '
                                   f'yaw={goal_odom[1]:.4f} tf_ns={stamp} '
                                   f'map_odom_xy={transform[:2, 3].tolist()} '
                                   f'map_odom_yaw={math.atan2(transform[1, 0], transform[0, 0]):.4f}')

    def log_handoff_localization(self):
        if self.handoff_sent_tf is None:
            return
        try:
            tf = self.tf.lookup_transform('map', 'odom', Time())
        except TransformException:
            return  # Localization diagnostics do not decide whether to replace a goal.
        current = matrix(tf)
        sent_stamp, sent = self.handoff_sent_tf
        stamp = Time.from_msg(tf.header.stamp).nanoseconds
        fixed = self.handoff_goal_odom
        before, before_yaw = self.map_handoff_pose(fixed, sent)
        after, after_yaw = self.map_handoff_pose(fixed, current)
        dx, dy = after - before
        tx, ty = current[:2, 3] - sent[:2, 3]
        yaw_deg = math.degrees(angle_difference(after_yaw, before_yaw))
        kind = 'PLACE' if self.course_stage == 'place_handoff' else 'PICK'
        self.get_logger().info(
            f'{kind}_NAV_LOCALIZATION sent_tf_ns={sent_stamp} tf_ns={stamp} '
            f'map_odom_xy={current[:2, 3].tolist()} origin_dx={tx:.4f} origin_dy={ty:.4f} '
            f'fixed_goal_dx={dx:.4f} fixed_goal_dy={dy:.4f} yaw_delta_deg={yaw_deg:.2f}')

    def record_handoff_sample(self, stage, stamp):
        if (self.course_stage != stage or self.pick_handoff_next_check_ns is None
                or self.pick_handoff_retarget is not None):
            return
        period_ns = round(self.docking['pick_handoff_refresh_period'] * 1e9)
        stamp_ns = round(stamp * 1e9)
        now_ns = self.get_clock().now().nanoseconds
        cutoff = max(self.pick_handoff_next_check_ns - period_ns, now_ns - 2 * period_ns)
        samples = self.handoff_samples
        while samples and samples[0][0] <= cutoff:
            samples.popleft()
        if not cutoff < stamp_ns <= now_ns or (samples and stamp_ns <= samples[-1][0]):
            return
        try:
            goal = self.station_handoff_pose_odom()
        except TransformException:
            return
        if goal is not None:
            samples.append((stamp_ns, np.asarray(goal[0]), goal[1]))

    def refresh_pick_handoff(self):
        if (self.pick_handoff_next_check_ns is None
                or self.canceling_direct_goal
                or not (self.direct_handle is not None or self.pick_handoff_arrived)):
            return False
        now_ns = self.get_clock().now().nanoseconds
        late_ns = now_ns - self.pick_handoff_next_check_ns
        if late_ns < 0:
            return False
        period_ns = round(self.docking['pick_handoff_refresh_period'] * 1e9)
        missed = late_ns // period_ns
        window_end = self.pick_handoff_next_check_ns + missed * period_ns
        self.pick_handoff_next_check_ns = window_end + period_ns
        self.log_handoff_localization()
        if missed:
            self.handoff_shift = None
        while self.handoff_samples and self.handoff_samples[0][0] <= window_end - period_ns:
            self.handoff_samples.popleft()
        samples = []
        while self.handoff_samples and self.handoff_samples[0][0] <= window_end:
            samples.append(self.handoff_samples.popleft())
        if not samples:
            self.handoff_shift = None
            return False
        stamp = samples[-1][0] / 1e9
        self.pick_handoff_checked_tag = stamp
        old_point, old_yaw = self.handoff_goal_odom
        point = np.mean([sample[1] for sample in samples], axis=0)
        heading = samples[-1][2]
        goal = point, heading
        distance = float(np.linalg.norm(point - old_point))
        rotation = abs(angle_difference(heading, old_yaw))
        tolerance = self.docking.get('pick_handoff_refresh_position_tolerance',
                                     self.docking['pick_handoff_position_tolerance'])
        outside = distance > tolerance
        changed = (outside and self.handoff_shift is not None
                   and np.linalg.norm(point - self.handoff_shift) <= tolerance)
        self.handoff_shift = point if outside and not changed else None
        kind = 'PLACE' if getattr(self, 'course_stage', '') == 'place_handoff' else 'PICK'
        source = 'bowl' if kind == 'PLACE' else 'tag'
        self.get_logger().info(f'{kind}_NAV_CHECK frame=odom {source}={stamp} xy_delta={distance:.4f} m '
                               f'yaw_delta={math.degrees(rotation):.2f} deg '
                               f'frames={len(samples)} decision={"replace" if changed else "confirm" if outside else "keep"}')
        if not changed:
            return False
        if self.pick_handoff_arrived:
            self.pick_handoff_arrived = False
            self.send_pick_handoff(goal)
        else:
            # Drain the old action before sending a replacement. In particular, an
            # old success racing with cancellation must not start straight insertion.
            self.pick_handoff_retarget = (goal, stamp, self.direct_handle.cancel_goal_async())
            self.mode = 'hold'
            self.message = '视觉交接点位置已变化，替换 Nav2 目标'
        return True

    def pick_handoff_step(self):
        if self.pick_handoff_retarget is not None:
            self.mode = 'hold'
            goal, tag, cancel = self.pick_handoff_retarget
            if not self.direct_result.done():
                if cancel.done():
                    reply = cancel.result()
                    if reply is None or (not reply.goals_canceling
                                         and reply.return_code != reply.ERROR_GOAL_TERMINATED):
                        self.fail('Nav2 未确认取消旧工位交接目标')
                return
            self.pick_handoff_retarget = None
            if self.direct_result.result().status not in (4, 5):
                self.direct_done()  # Preserve the existing handling of a real Nav2 abort.
                return
            self.direct_handle = self.direct_result = None
            self.send_pick_handoff(goal)
            self.pick_handoff_checked_tag = tag
            return
        native_align = getattr(self, 'real', False)
        if (self.pending_direct_goal is None and not (native_align and self.pick_handoff_arrived)
                and self.refresh_pick_handoff()):
            return
        if not self.pick_handoff_arrived:
            if self.pending_direct_goal is not None or self.direct_nominal is None:
                self.send_pick_handoff()
            else:
                self.mode = 'nav'
                if self.direct_done():
                    self.pick_handoff_arrived = True
                    self.still_last_ns = self.still_since_ns = None
                    self.mode = 'hold'
                    self.message = 'Nav2 已到工位交接点，等待底盘停稳'
            return
        if not self.stopped_on_odometry():
            return
        if native_align:
            self.transition('handoff_align')
            self.message = 'Nav2 已完成交接，准备陀螺仪精对准'
            return
        point, heading = self.handoff_goal_odom
        pose = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
        if not self.station_pose_accepted(point, heading, pose, 'Nav2 交接点'):
            return
        self.finish_station_handoff(pose, placing=self.course_stage == 'place_handoff')

    def handoff_align_step(self):
        self.mode = 'hold'
        self.dock_command = Twist()
        odom = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
        if self.handoff_turn_done:
            if getattr(self, 'handoff_final_retry', False):
                self.handoff_final_retry = self.handoff_turn_done = False
                self.transition('settle')
                return
            self.finish_station_handoff(odom, placing=self.operation == 'place')
            return
        position = odom[:2, 3]
        pick_retry = (getattr(self, 'real', False) and self.operation == 'pick'
                      and getattr(self, 'handoff_final_retry', False))
        if pick_retry:
            heading = (self.handoff_turn_request['heading_odom'] if self.handoff_turn_request is not None
                       else self.pickup_center_heading(position))
            if heading is None:
                self.message = '等待标签定位物块中心，保持停车'
                return
        else:
            _, heading = self.station_final_reference(position)
        remaining = angle_difference(heading, math.atan2(odom[1, 0], odom[0, 0]))
        if self.handoff_turn_request is not None:
            if self.station_turn_clear(odom, remaining):
                self.mode = 'dock'
            else:
                self.handoff_turn_request = None
                self.still_since_ns = self.still_last_ns = None
                self.message = '精对准路径被占用，保持停车'
            return
        if not self.stopped_on_odometry():
            return
        if self.gyro_bias is None or not self.gyro_steering_ready():
            self.message = '等待已校准的陀螺仪反馈，保持停车'
            return
        if not self.station_turn_clear(odom, remaining):
            self.message = '精对准路径被占用，保持停车'
            return
        self.handoff_turn_request = dict(token=uuid.uuid4().hex, kind='handoff_align',
                                         turn_deg=math.degrees(remaining))
        if pick_retry:
            self.handoff_turn_request['heading_odom'] = heading
        self.mode = 'dock'
        self.message = f'陀螺仪精对准 {math.degrees(remaining):+.2f}°，等待转向并连续停稳'
        self.get_logger().info('STATION_HANDOFF_TURN ' + json.dumps(self.handoff_turn_request))

    def check_final_station_pose(self, pose, *, local_pick_realign):
        label = '停稳后取放工位'
        if not getattr(self, 'real', False):
            _, heading = self.station_final_reference(pose[:2, 3])
            return local_pick_realign or self.station_pose_accepted(pose[:2, 3], heading, pose, label)
        # The real course accepts Nav2's arrival for position. Only correct
        # heading here; lateral pickup fit is still handled by the waist solve.
        if self.operation == 'pick':
            heading = self.pickup_center_heading(pose[:2, 3])
            if heading is None:
                self.message = '等待标签定位物块中心，保持停车'
                return False
            tolerance = self.docking['pick_final_center_yaw_tolerance']
            label = '取物中心方位'
        else:
            _, heading = self.station_final_reference(pose[:2, 3])
            tolerance = self.docking['pick_handoff_yaw_tolerance']
            label = '置物工位朝向'
        yaw = math.atan2(pose[1, 0], pose[0, 0])
        remaining = angle_difference(heading, yaw)
        if abs(remaining) <= tolerance:
            return True
        self.handoff_final_retry = True
        self.handoff_turn_request = None
        self.handoff_turn_done = False
        self.transition('handoff_align')
        self.message = (f'{label}仍差 {math.degrees(remaining):+.3f}°'
                        f'（容限 ±{math.degrees(tolerance):.2f}°），停车补转后重新检查')
        self.get_logger().info(self.message)
        return False

    def pickup_center_heading(self, position):
        _, target = self.field_target()
        if target is None:
            return None
        delta = np.asarray(target['position'][:2]) - position
        if not np.isfinite(delta).all() or np.linalg.norm(delta) <= 1.e-9:
            return None
        return math.atan2(delta[1], delta[0])

    def station_final_reference(self, position):
        """Final odom pose on the docking ray, at the placement/pickup radius."""
        point, heading = self.handoff_goal_odom
        lead = self.docking['pick_straight_distance']
        along = np.array([math.cos(heading), math.sin(heading)])
        if getattr(self, 'real', False) and self.operation == 'place':
            # Derive the bearing from the actual stop, not the nominal Nav2 yaw.
            # The live real course uses the same measured bowl centre as manipulation.
            radius = self.arm_state['pick_record']['distance']
            center = point + (radius + self.docking['place_straight_distance']) * along
            target = self.field_targets.get('place_bowl')
            if target is not None:
                center = np.asarray(target['position'][:2])
            delta = center - position
            if np.linalg.norm(delta) > 1.e-9:
                heading = math.atan2(delta[1], delta[0])
                along = np.array([math.cos(heading), math.sin(heading)])
            return center - radius * along, heading
        return point + lead * along, heading

    def finish_station_handoff(self, pose, *, placing):
        self.station_handoff_complete = True
        self.station = None
        self.mode = 'hold'
        self.dock_command = Twist()
        self.transition('settle')
        self.message = '底盘已对准，停稳后由机械臂流程发起前插'
        kind = 'PLACE' if placing else 'PICK'
        self.get_logger().info(f'{kind}_NAV_ARRIVED odom_xy={pose[:2, 3].tolist()} insertion=after_waist')

    def station_pose_accepted(self, point, heading, pose, label, *, check_heading=True):
        distance = float(np.linalg.norm(pose[:2, 3] - point))
        yaw = math.atan2(pose[1, 0], pose[0, 0])
        angle = abs(angle_difference(heading, yaw))
        if (distance <= self.docking['pick_handoff_position_tolerance']
                and (not check_heading or angle <= self.docking['pick_handoff_yaw_tolerance'])):
            return True
        self.mode = 'hold'
        self.dock_command = Twist()
        self.message = f'{label}未到位，保持停车：位置差 {100*distance:.1f} cm，朝向差 {math.degrees(angle):.1f}°'
        return False

    def uses_local_pick_realign(self):
        return (getattr(self, 'surveyed_field', False) and self.operation == 'pick'
                and getattr(self, 'station_handoff_complete', False))

    def pick_realign_step(self):
        self.mode = 'hold'
        odom = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
        yaw = math.atan2(odom[1, 0], odom[0, 0])
        if self.pick_turn_request is not None:
            remaining = angle_difference(self.pick_realign_heading, yaw)
            if self.station_turn_clear(odom, remaining):
                self.mode = 'dock'
            else:
                self.pick_turn_request = None
                self.still_since_ns = self.still_last_ns = None
                self.message = '目标不可达：局部转向空间被占用，保持停车并等待'
            return
        if not self.stopped_on_odometry():
            return
        _, target = self.field_target()
        if target is None:
            self.message = '目标不可达：等待物块位置以重新计算对准方向'
            return
        delta = np.asarray(target['position'][:2]) - odom[:2, 3]
        heading = math.atan2(delta[1], delta[0])
        turn = angle_difference(heading, yaw)
        if abs(turn) <= 1.e-9:
            self.finish_pick_realign()
            return
        if ((self.real and (self.gyro_bias is None or not self.gyro_steering_ready()))
                or not self.station_turn_clear(odom, turn)):
            self.message = '目标不可达：等待陀螺仪和局部转向净空'
            return
        self.pick_realign_heading = heading
        self.pick_turn_request = dict(token=uuid.uuid4().hex, turn_deg=math.degrees(turn))
        self.mode = 'dock'
        self.message = f'目标不可达：末段底盘重新对准 {math.degrees(turn):+.2f}°'
        self.get_logger().info('PICK_REALIGN_REQUEST ' + json.dumps(self.pick_turn_request))

    def finish_pick_realign(self):
        self.pick_realign_after = ros_seconds(self)
        self.mode = 'hold'
        self.transition('settle')
        self.message = '底盘已重新对准，等待停稳和新标签后重算插入'

    def consume_pick_realign(self, retry_stamp):
        if (retry_stamp is not None and self.uses_local_pick_realign()
                and self.station and retry_stamp == self.station['stamp']):
            self.station = None
            self.pick_turn_request = None
            self.still_since_ns = self.still_last_ns = None
            self.transition('pick_realign')
            self.message = self.arm_state.get('error') or '目标不可达，等待末段重新对准'
            return True
        return retry_stamp is not None  # Ignore an old attempt's failure message.

    def begin_field_station(self):
        kind = self.expected_station()
        if kind == 'pick':
            target = self.field_targets.get('workpiece')
            if target is None or not self.select_field_face(kind, target):
                return False
            self.field_inspection = None
            self.pause_outer()
            return True
        square = self.field_targets.get(kind + '_tape') if kind else None
        place_bowl = self.field_targets.get('place_bowl') if kind == 'place' else None
        if (kind == 'place' and not getattr(self, 'real', False)
                and getattr(self, 'waiting_corner_station', None) == 'place'
                and 'place' in self.station_view_turned and square is None
                and (place_bowl is None or place_bowl.get('source') != 'upright_rgbd')):
            return False
        if place_bowl is not None:
            self.operation = kind
            self.field_inspection = None
            self.pause_outer()
            return True
        if kind == 'place' and getattr(self, 'real', False):
            return False  # Only a camera-measured bowl may trigger real placement.
        if kind == 'place' and 'place' not in self.legs[min(len(self.corners), len(self.legs)-1)]['events']:
            return False
        if square is None:
            return False
        transform = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
        delta = transform[:2, 3] - square['position'][:2]
        radius = np.linalg.norm(delta)
        self.operation = kind
        self.field_normal = self.field_face = None
        if kind == 'place':
            self.field_targets.pop('bowl', None)
        distance = self.docking['inspection_distance']
        self.inspect_here = radius <= distance
        self.field_inspection = (square, math.atan2(delta[1], delta[0]), distance)
        self.message = '发现放置方框，开始对接'
        self.pause_outer()
        return True

    def acquire_dock_target(self):
        _, target = self.field_target()
        if target is not None and self.operation == 'place':
            self.field_inspection = None
            self.inspect_here = False
            if self.course_stage == 'field_view':
                self.cancel_place_view()
            else:
                self.transition('drain_navigation')
            return True
        if target is None or not self.select_field_face(self.operation, target):
            return False
        self.field_inspection = None
        self.inspect_here = False
        if self.operation == 'pick':
            self.start_pick_dock()
        else:
            self.transition('drain_navigation')
        return True

    def cancel_place_view(self):
        self.pending_direct_goal = None
        self.direct_in_range = False
        self.mode = 'hold'
        if self.direct_handle is not None:
            self.direct_handle.cancel_goal_async()
        elif self.direct_future is not None:
            self.direct_future.add_done_callback(lambda f: f.result().cancel_goal_async()
                                                if f.result() and f.result().accepted else None)
        self.transition('field_cancel_view')

    def start_field_view(self):
        target, normal, distance = self.field_inspection
        self.field_inspection = None
        goal, heading = self.field_goal(target, normal, distance,
                                        matrix(self.tf.lookup_transform('map', 'odom', Time())))
        self.transition('field_view')
        self.direct_goal(goal, heading)

    def docking_error(self, target, odom_from_base):
        if self.operation == 'place':
            record = self.arm_state.get('pick_record')
            if not record:
                raise ValueError('缺少当前载物的取物距离记录')
            local = np.linalg.inv(odom_from_base) @ [*target['position'], 1.]
            return (math.hypot(*local[:2]) - record['distance'], 0., math.atan2(local[1], local[0]))
        distance = self.docking['pick_distance']
        center_pick = bool(getattr(self, 'pickup_handoff_tree', ''))
        if center_pick and self.field_normal is None:
            local = np.linalg.inv(odom_from_base) @ [*target['position'], 1.]
            return math.hypot(*local[:2]) - distance, 0., math.atan2(local[1], local[0])
        normal = self.field_normal if center_pick else target['yaw'] + self.field_face * math.pi / 2
        base_from_odom = np.linalg.inv(odom_from_base)
        goal, heading = self.field_goal(target, normal, distance, base_from_odom)
        heading = angle_difference(heading, 0.)
        forward_axis = np.array([math.cos(heading), math.sin(heading)])
        dx = float(goal @ forward_axis)
        dy = float(goal @ np.array([-forward_axis[1], forward_axis[0]]))
        return dx, dy, heading

    def placement_steering_error(self, target, odom_from_base, radial_error, bowl_bearing):
        # A round bowl has no distinguished face. Keep the approach direction
        # chosen on entry, but translate its line with each measured bowl centre.
        # At the parking radius or while backing out, face the bowl itself.
        if radial_error <= self.cfg['docking_tolerance']:
            return bowl_bearing
        center = np.asarray(target['position'][:2])
        position = odom_from_base[:2, 3]
        if self.place_axis_odom is None:
            delta = center - position
            self.place_axis_odom = delta / np.linalg.norm(delta)
        axis = self.place_axis_odom
        lateral = center - position - ((center - position) @ axis) * axis
        waypoint = self.docking['place_lookahead'] * axis + lateral
        local = odom_from_base[:2, :2].T @ waypoint
        return math.atan2(local[1], local[0])

    def pick_turn_result(self, message):
        result = json.loads(message.data)
        if result.get('kind') == 'calibration':
            bias = float(result['gyro_bias'])
            token = self.gyro_calibration_token
            if token is not None and result.get('token') == token and math.isfinite(bias) and self.gyro_bias is None:
                self.gyro_bias = bias
                self.get_logger().info(f'COURSE_GYRO_BIAS {bias:+.6f} rad/s')
            return
        if self.active and getattr(self, 'course_stage', None) == 'handoff_align':
            if not self.handoff_turn_request or result.get('token') != self.handoff_turn_request['token']:
                return
            self.handoff_turn_request = None
            self.mode = 'hold'
            self.get_logger().info('STATION_HANDOFF_TURN_RESULT ' + json.dumps(result))
            if result.get('retryable_feedback'):
                self.still_since_ns = self.still_last_ns = None
                self.message = '精对准反馈中断，停稳后再用实测姿态对准：' + result['error']
            elif 'error' in result:
                self.fail('工位精对准未完成：' + result['error'])
            elif result.get('timed_out'):
                self.handoff_turn_done = True
                self.message = ('工位末段补转超时，停稳后重新测量朝向'
                                if getattr(self, 'handoff_final_retry', False) else
                                '工位精对准超时，按实测车头继续末段')
                self.get_logger().warning(self.message)
            else:
                self.handoff_turn_done = True
            return
        turn = getattr(self, 'station_view_turn', None)
        if self.active and turn and result.get('token') == turn['request']['token']:
            self.station_view_turn = None
            self.mode = 'hold'
            self.get_logger().info('STATION_VIEW_TURN_RESULT ' + json.dumps(result))
            if turn['kind'] == 'pickup_view':
                # A successful or timed-out relative turn is never proof of map alignment.
                self.still_since_ns = self.still_last_ns = None
                if result.get('retryable_feedback'):
                    self.turn_retry_at = ros_seconds(self) + .5
                    self.message = '观察点精转反馈中断，停稳后重新核对朝向'
                elif 'error' in result:
                    self.fail('取物观察点精转失败：' + result['error'])
                else:
                    self.message = '观察点精转结束，等待停稳并复核地图朝向'
                return
            if result.get('retryable_feedback'):
                self.station_view_turned.discard(turn['kind'])
                self.station_view_retry = turn['kind']
                self.turn_retry_at = ros_seconds(self) + .5
                self.message = '底盘反馈中断，停车后从实测姿态重新判断观察转向：' + result['error']
            elif 'error' in result:
                self.fail('工位观察转向失败：' + result['error'])
            elif turn.get('align_down'):
                self.still_since_ns = self.still_last_ns = None
                self.message = '朝下精转已停止，重新核对实测车头朝向'
            elif turn['kind'] == 'pick':
                self.pick_corner_search_since_ns = self.pick_corner_turn_heading = None
                self.still_since_ns = self.still_last_ns = None
                self.message = '取物观察右转完成，停稳后重新计时'
            elif turn.get('fixed'):
                self.station_view_turned.add(turn['kind'])
                checked_heading = getattr(self, 'place_turn_map_heading', None)
                self.heading = checked_heading if checked_heading is not None else angle_difference(
                    self.heading + math.radians(self.docking.get('place_corner_turn_deg', 60.)), 0.)
                self.message = '左转完成，云台开始扫视置物区'
            return
        recovery_turn = (getattr(self, 'recovery', None) or {}).get('native_turn')
        if self.active and recovery_turn and result.get('token') == recovery_turn['token']:
            self.recovery.pop('native_turn')
            self.mode = 'hold'
            if result.get('retryable_feedback'):
                self.recovery['target'] = None
                self.message = '底盘反馈中断，停车后重新计算脱困'
            elif 'error' in result:
                self.fail('脱困转向失败：' + result['error'])
            return
        if (self.active and self.course_stage == 'pick_realign' and self.pick_turn_request
                and result.get('token') == self.pick_turn_request['token']):
            self.pick_turn_request = None
            self.mode = 'hold'
            self.get_logger().info('PICK_REALIGN_RESULT ' + json.dumps(result))
            if 'error' in result:
                self.still_since_ns = self.still_last_ns = None
                self.message = '目标不可达：转向未完成，停稳后重试：' + result['error']
            else:
                self.finish_pick_realign()
            return
        if (not self.active or self.course_stage != 'pick_turn' or not self.pick_turn_request
                or result.get('token') != self.pick_turn_request['token']):
            return
        self.pick_turn_request = None
        self.mode = 'hold'
        self.get_logger().info('PICK_TURN_RESULT ' + json.dumps(result))
        if result.get('retryable_feedback'):
            self.transition('settle')
            self.message = '底盘反馈中断，停稳后重算取物转向余量'
            return
        if 'error' in result:
            self.fail('取物单次转向失败：' + result['error'])
            return
        self.pick_turn_done = True
        self.transition('settle')

    def align_stopped_pick(self, dx, dy, error):
        # Freeze one signed target after standstill. NativeDrive runs the same
        # measure_turn() as the standalone Create 3 test and reports settled yaw.
        if not self.pick_turn_done:
            if abs(dy) < self.pick_side_room and abs(math.degrees(error)) > 1.:
                self.pick_turn_request = dict(token=uuid.uuid4().hex, turn_deg=math.degrees(error))
                self.transition('pick_turn')
                self.mode = 'dock'
                self.message = f'取物停车后单次转向 {math.degrees(error):+.2f}°'
                self.get_logger().info('PICK_TURN_REQUEST ' + json.dumps(self.pick_turn_request))
                return True
            self.pick_turn_done = True
        if dx > self.cfg['docking_tolerance'] and straight_pick_fits(
                dx, dy, error, self.docking['pick_distance'], self.pick_side_room):
            self.pick_straight = True
            self.transition('dock')
            return True
        return False

    def field_dock(self):
        self.mode = 'dock'
        self.dock_command = Twist()
        _, target = self.field_target()
        picking = self.operation == 'pick'
        if getattr(self, 'real', False) and not self.gyro_steering_ready():
            self.yaw_pid.reset()
            self.message = '等待陀螺仪反馈，保持停车'
            return
        if not target:
            self.yaw_pid.reset()
            self.message = '等待识别工位'
            return
        odom_from_base = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
        dx, dy, heading = self.docking_error(target, odom_from_base)
        if not picking:
            arrived = abs(dx) <= self.cfg['docking_tolerance']
            cmd = Twist()
            steering = self.placement_steering_error(target, odom_from_base, dx, heading)
            cmd.angular.z = self.yaw_pid.command(steering, self.measured_yaw_rate, ros_seconds(self), .2)
            if arrived and abs(heading) * self.arm_state['pick_record']['distance'] <= self.cfg['docking_tolerance']:
                self.mode = 'hold'
                self.station = dict(frame='odom', stage='place', stamp=self.get_clock().now().nanoseconds,
                                    objects={'bowl': target})
                self.get_logger().info(f"PLACE_DOCK radius error={dx:.4f} m, bearing={heading:.4f} rad")
                self.transition('settle')
            else:
                cmd.linear.x = float(np.clip(.7 * dx, -.025, .045)) * max(0., math.cos(steering))**4
                if self.dock_safe(cmd):
                    self.dock_command = cmd
            return
        waist_handoff = getattr(self, 'real', False) and getattr(self, 'surveyed_field', False)
        fits = (not waist_handoff and
                straight_pick_fits(dx, dy, heading, self.docking['pick_distance'], self.pick_side_room))
        can_align = not waist_handoff and not self.pick_turn_done
        if (dx <= self.cfg['docking_tolerance'] or
                (can_align and not fits and (self.pick_straight or dx <= self.docking['position_tolerance']))):
            if not waist_handoff and ((not fits and not can_align) or dx < -self.docking['position_tolerance']):
                self.fail(f'取物停车平面已到，直行未对准：纵向 {dx:.3f} m，横向 {dy:.3f} m，轴差 {math.degrees(heading):+.1f}°')
                return
            self.mode = 'hold'
            self.station = None
            self.get_logger().info('PICK_DOCK ' + json.dumps(dict(
                stamp=self.get_clock().now().nanoseconds, tag_stamp=self.tag_stamp,
                target_odom=target, base_odom=odom_from_base.tolist(),
                face=self.field_face, dx=dx, dy=dy, heading=heading,
                handoff=('parking_plane_reached' if dx <= self.cfg['docking_tolerance'] else 'stop_for_axis_correction'))))
            self.transition('settle')
            return
        if not waist_handoff and not fits and (self.pick_straight or dx <= self.docking['position_tolerance']):
            self.fail(f'取物末段无法沿当前车头直行：纵向 {dx:.3f} m，横向 {dy:.3f} m，轴差 {math.degrees(heading):+.1f}°')
            return
        cmd = Twist()
        # Keep looking along the approach line even when the stopping plane is close.
        along = np.array([math.cos(heading), math.sin(heading)])
        side = np.array([-along[1], along[0]])
        point = self.docking['pick_lookahead'] * along + dy * side
        self.pick_lookahead_odom = odom_from_base[:2, :2] @ point + odom_from_base[:2, 3]
        error = math.atan2(point[1], point[0])
        speed = min(self.docking['pick_max_speed'], .75 * dx)
        cmd.linear.x = speed * max(0., math.cos(error))**4
        if dx <= self.docking['pick_straight_distance'] and (fits or waist_handoff):
            self.pick_straight = True
        if self.pick_straight:
            cmd.linear.x = speed
        else:
            cmd.angular.z = self.yaw_pid.command(error, self.measured_yaw_rate, ros_seconds(self), .2)
        if self.dock_safe(cmd):
            self.dock_command = cmd
            self.message = '沿取物面法线并线对接'
        else:
            self.yaw_pid.reset()
            self.message = '对接路径有障碍，保持停车'
        self.get_logger().info(f'PICK_TRACK tag={self.tag_stamp} dx={dx:.4f} dy={dy:.4f} '
                               f'heading={heading:.4f} steering_error={error:.4f} '
                               f'yaw_rate={self.measured_yaw_rate:.4f} v={self.dock_command.linear.x:.4f} '
                               f'w={self.dock_command.angular.z:.4f}', throttle_duration_sec=1.)

    def field_step(self, stage):
        if stage == 'field_leave_pick':
            self.mode = 'nav'
            if self.direct_done():
                position, angle = self.pose()
                turn = self.route['transitions'][len(self.corners)]
                self.heading = self.field_exit_heading
                self.corners.append(dict(id=turn['id'], pose=[*position.tolist(), angle]))
                self.get_logger().info('CONFIRMED ' + turn['id'] + ' via pickup bypass ' + str(position.tolist()))
                self.transition('outer')
            return True
        if stage == 'field_cancel_view':
            self.mode = 'hold'
            if self.direct_future is not None:
                if not self.direct_future.done():
                    return True
                handle = self.direct_future.result()
                self.direct_future = None
                if handle and handle.accepted:
                    self.direct_result = handle.get_result_async()
            if self.direct_result is None or self.direct_result.done():
                self.direct_result = self.direct_handle = None
                self.transition('drain_navigation')
            return True
        if stage == 'field_view':
            self.mode = 'nav'
            if self.operation == 'place' and self.acquire_dock_target():
                return True
            arrived = self.direct_done()
            if self.active and self.operation == 'pick' and self.acquire_dock_target():
                return True
            if arrived:
                self.mode = 'hold'
                self.transition('field_identify')
            return True
        if stage == 'field_identify':
            if not self.acquire_dock_target() and self.operation in ('pick', 'place'):
                self.face_station_view(self.operation)
            return True
        if stage == 'field_approach':
            self.mode = 'nav'
            if self.direct_done():
                self.dock_samples = 0
                self.field_realign = False
                self.transition('dock')
            return True
        if stage in ('pick_handoff', 'place_handoff'):
            self.pick_handoff_step()
            return True
        if stage == 'handoff_align':
            self.handoff_align_step()
            return True
        if stage == 'pick_realign':
            self.pick_realign_step()
            return True
        if stage == 'dock':
            self.field_dock()
            return True
        if stage == 'pick_turn':
            self.mode = 'dock'
            self.dock_command = Twist()
            return True
        if stage == 'settle':
            self.mode = 'hold'
            if not self.stopped_on_odometry():
                return True
            if self.arm_state.get('busy'):
                return True
            if self.station is None:
                local_pick_realign = self.uses_local_pick_realign()
                retry_after = getattr(self, 'pick_realign_after', None)
                if local_pick_realign and retry_after is not None and (self.tag_stamp or -1.) <= retry_after:
                    self.message = '底盘已停稳，等待新标签后重新规划夹取'
                    return True
                pose = None
                if (getattr(self, 'station_handoff_complete', False)
                        and (not local_pick_realign or getattr(self, 'real', False))):
                    pose = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
                    if not self.check_final_station_pose(pose, local_pick_realign=local_pick_realign):
                        return True
                key, target = self.field_target()
                if target is None:return True
                if self.operation == 'place' and getattr(self, 'real', False):
                    if pose is None:
                        pose = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
                    self.get_logger().info('PLACE_BOWL_STOP ' + json.dumps(dict(
                        odom_xy=pose[:2, 3].tolist(), bowl_xy=target['position'][:2],
                        distance_m=float(np.linalg.norm(pose[:2, 3] - target['position'][:2])),
                        observation_stamp=self.bowl_stamp)))
                self.station = dict(frame='odom', stage=self.operation, stamp=self.get_clock().now().nanoseconds,
                                    objects={key:target})
                if local_pick_realign:
                    self.station['local_pick_realign'] = True
                if self.operation == 'pick':
                    pose = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
                    dx, dy, error = self.docking_error(target, pose)
                    if (not getattr(self, 'station_handoff_complete', False)
                            and not (getattr(self, 'real', False) and getattr(self, 'surveyed_field', False))):
                        if self.align_stopped_pick(dx, dy, error):
                            self.station = None
                            return True
                        if (abs(dx) > self.docking['position_tolerance'] or not straight_pick_fits(
                                dx, dy, error, self.docking['pick_distance'], self.pick_side_room)):
                            self.station = None
                            self.fail(f'停稳后直行未对准：纵向 {dx:.3f} m，横向 {dy:.3f} m，轴差 {math.degrees(error):+.1f}°')
                            return True
                    if getattr(self, 'pickup_handoff_tree', ''):
                        local = np.linalg.inv(pose) @ [*target['position'], 1.]
                        bearing = math.atan2(local[1], local[0])
                        self.get_logger().info(f'取物停车时车头相对物块中心的方位差 {math.degrees(bearing):+.2f}°')
                    else:
                        self.get_logger().info(f'停车时取物面轴线偏差 {math.degrees(error):+.2f}°')
                    bowl = self.field_targets.get('pickup_bowl') or self.field_targets.get('bowl')
                    if bowl is not None:
                        self.station['objects']['bowl'] = bowl
            publish_json(self.target_pub, self.station)
            client = self.arm_clients[self.operation]
            if client.service_is_ready() and self.arm_state.get('target_stamp') == self.station['stamp']:
                self.arm_future = self.owned_arm_request = client.call_async(Trigger.Request())
                self.transition('manipulate')
            return True
        return False

    def leave_field_pickup(self):
        position, angle = self.pose()
        odom_to_map = matrix(self.tf.lookup_transform('map', 'odom', Time()))
        observed = self.field_targets.get('pickup_bowl', self.station['objects']['workpiece'])
        bowl = (odom_to_map @ np.array([*observed['position'], 1.]))[:2]
        self.field_exit_heading = angle_difference(self.heading + math.pi / 2, 0.)
        forward = np.array([math.cos(self.field_exit_heading), math.sin(self.field_exit_heading)])
        clearance = self.docking['pickup_exit_clearance']
        distance = clearance + max(0., float((bowl - position) @ forward))
        goal = position + distance * forward
        self.transition('field_leave_pick')
        self.direct_goal(goal, self.field_exit_heading)

    def return_due(self):
        return self.course_stage == 'field_return' or super().return_due()

    def step(self):
        if not self.active:self.mode='hold';return
        if self.course_stage == 'retry_pick':
            self.mode = 'hold'
            if not self.arm_future.done():
                return
            result = self.arm_future.result()
            if result is None or not result.success:
                self.fail(result.message if result else '取物重试服务未回应')
            elif self.arm_state.get('pick_retry_id') == result.message:
                self.arm_future = None
                self.transition('manipulate')
            return
        if self.arm_state.get('phase') == 'failed':
            self.fail(str(self.arm_state.get('error') or 'Arm operation failed'));return
        if self.course_stage == 'startup_home':
            self.startup_home()
            return
        if self.course_stage == 'startup_stow':
            self.startup_stow()
            return
        if self.field and self.abort_check is not None:
            self.finish_abort_check()
            return
        if self.field and self.recovery is not None:
            self.recovery_step()
            return
        if ros_seconds(self) - self.arm_time > 1.:
            if not self.field:
                self.fail('Arm feedback stale');return
            carrying = 'pick' in self.completed and 'place' not in self.completed
            if self.course_stage in ('settle', 'manipulate') or carrying:
                self.mode='hold';self.dock_command=Twist();self.message='等待机械臂反馈';return
        if self.traffic.get('stop_required',True):
            self.mode='hold';self.dock_command=Twist()
            self.stage_time+=self.tick_dt
            if self.course_stage in ('outer', 'field_return') and not getattr(self, 'station_view_turn', None):
                super().step()
            return
        if getattr(self, 'station_view_turn', None):
            self.update_station_view_turn()
            return
        stage=self.course_stage
        if stage in ('pickup_view_drive', 'pickup_view_settle', 'pickup_view_search', 'pickup_bowl_view'):
            self.pickup_view_step(stage)
            return
        if stage == 'field_return':
            if self.sending is None and self.result is None:
                # A blocked return destination is not evidence that the
                # robot needs to move away from its current location.
                if self.start_blocked():
                    self.begin_recovery('outer')
                    return
                if self.endpoint_invalid(self.start_pose[:2]):
                    self.mode = 'hold'
                    return self.uncertain('返航终点在全局代价地图中禁行，保持停车并等待更新')
            self.mode = 'nav'
            super().step()
            return
        if stage=='outer':
            if self.field:
                # A visible tag must not mask a navigation failure that has already arrived.
                if self.sending is not None and self.sending.done():
                    handle = self.sending.result()
                    if handle is None or not handle.accepted:
                        super().step()
                        return
                if self.result is not None and self.result.done():
                    outcome = self.result.result()
                    if outcome is None or outcome.status != 4:
                        super().step()
                        return
                if self.begin_field_station():return
                departed = self.legs[:len(self.corners)]
                missing = [tag for leg in departed for tag in leg['events']
                           if tag in ('pick', 'place') and tag not in self.completed]
                if missing:self.fail('路段已结束，未完成作业：' + ', '.join(missing));return
                self.mode = 'nav'
                super().step()
                if self.phase == 'done' and 'return' not in self.completed:
                    self.completed.append('return')
                    self.mode = 'hold'
                    self.transition('complete')
                return
            kind='pick' if len(self.corners)==2 and 'pick' not in self.completed else 'place' if len(self.corners)==3 and 'pick' in self.completed and 'place' not in self.completed else None
            if kind and self.observed_target(kind) is not None:
                self.operation=kind;self.station=self.observation;self.pause_outer();return
            if 'place' in self.completed and 'park' not in self.completed:
                self.bay=observed_bay(self.grid,self.start_pose)
                if self.bay:self.operation='park';self.pause_outer();return
            if len(self.corners)>2 and 'pick' not in self.completed:self.fail('Pick station not observed before leaving its topological edge');return
            if len(self.corners)>3 and 'place' not in self.completed:self.fail('Place station not observed before leaving its topological edge');return
            if len(self.corners)==4 and 'park' not in self.completed:self.fail('Parking bay not reliably observed');return
            self.mode='nav';super().step();return
        elapsed = self.get_clock().now().nanoseconds/1e9 - self.stage_time
        if not self.field and elapsed > self.cfg['operation_timeout']:
            self.fail('Course stage timed out: '+stage);return
        if self.field and self.field_step(stage):return
        if stage=='drain_navigation':
            rolling = self.field and self.operation == 'pick' and not self.field_inspection and self.field_normal is not None
            if self.sending and self.sending.done():
                self.nav_handle=self.sending.result();self.sending=None
                if self.nav_handle and self.nav_handle.accepted:self.result=self.nav_handle.get_result_async();self.nav_handle.cancel_goal_async()
            if self.sending is not None or (self.result is not None and not self.result.done()):return
            self.result=self.nav_handle=self.sending=None;self.goal=None
            if (not rolling and self.speed>.01) or ros_seconds(self)-self.odom_time>.5:return
            if self.field:
                if self.field_inspection:
                    if self.acquire_dock_target():
                        return
                    if self.inspect_here:
                        self.field_inspection = None
                        self.inspect_here = False
                        self.mode = 'hold'
                        self.transition('field_identify')
                    else:
                        self.start_field_view()
                    return
                _, target = self.field_target()
                if self.operation == 'pick' and getattr(self, 'pickup_handoff_tree', ''):
                    self.transition('pick_handoff')
                    self.send_pick_handoff()
                    return
                if self.operation == 'place' and target is not None:
                    self.dock_command = Twist()
                    if getattr(self, 'pickup_handoff_tree', ''):
                        self.field_normal = None
                        self.transition('place_handoff')
                        self.send_pick_handoff()
                    else:
                        self.transition('dock')
                        self.field_dock()
                    return
                goal, heading = self.field_goal(target, self.field_normal, self.docking['approach_distance'],
                                                matrix(self.tf.lookup_transform('map', 'odom', Time())))
                position, angle = self.pose()
                close = np.linalg.norm(position - goal) < .10
                if self.operation == 'pick':
                    odom = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
                    dx, dy, _ = self.docking_error(target, odom)
                    close = close or (-.02 < dx < self.docking['approach_distance'] - self.docking['pick_distance']
                                      and abs(dy) < .04)
                if close:
                    self.dock_samples = 0
                    self.field_realign = False
                    self.transition('dock')
                    return
                self.transition('field_approach')
                self.direct_goal(goal, heading)
                return
            if self.operation=='park':self.transition('park_approach');self.direct_goal(self.bay['entry'],self.bay['yaw'])
            else:self.transition('dock')
        elif stage=='dock':
            if getattr(self, 'real', False) and not self.gyro_steering_ready():
                self.mode = 'hold'
                return
            self.mode='dock';p=self.observed_target(self.operation)
            if p is None:self.dock_command=Twist();return
            self.station=self.observation;angle=math.atan2(p[1],p[0])
            cube_confirmed=self.operation!='pick' or 'cube' in self.observation['objects']
            # Approach an observed support to inspect a small target, but never
            # begin a grasp from a box-only estimate or continue inside 0.5 m.
            distance=self.cfg['docking_cube_distance'] if cube_confirmed else .5
            error=p[0]-distance
            cmd=Twist();cmd.angular.z=self.yaw_pid.command(angle, self.measured_yaw_rate, ros_seconds(self), self.cfg['docking_yaw_speed'])
            if abs(angle)<.12:cmd.linear.x=float(np.clip(.5*error,-.025,self.cfg['docking_speed']))
            if not self.dock_safe(cmd):self.dock_command=Twist();self.message='Docking sweep blocked; holding';return
            self.dock_command=cmd
            if cube_confirmed and abs(error)<self.cfg['docking_tolerance'] and abs(p[1])<.006:
                self.dock_samples+=1
                if self.dock_samples>=3:self.mode='hold';self.transition('settle')
            else:self.dock_samples=0
        elif stage=='settle':
            self.mode='hold'
            if self.speed>.01 or ros_seconds(self)-self.odom_time>.5:return
            publish_json(self.target_pub,self.station)
            client=self.arm_clients[self.operation]
            if not client.service_is_ready():return
            self.arm_future = self.owned_arm_request = client.call_async(Trigger.Request())
            self.transition('manipulate')
        elif stage=='manipulate':
            self.mode='hold'
            if self.field:
                phase = self.arm_state.get('phase', 'queued')
                if (self.operation, phase) in (('pick','base_insert'), ('pick','pregrasp_retreat'),
                                                ('place','place_insert'), ('place','release_retreat')) and self.arm_state.get('base_insert'):
                    self.insert_with_base(self.arm_state['base_insert'])
                    return
                if phase == 'grasp_rise':
                    self.message = '取物：底盘已停车，夹爪正在上升'
                elif phase == 'grasp_wrist_settle':
                    self.message = '取物：等待机械臂连续稳定 3 秒，再复核夹爪高度'
                elif phase == 'grasp_wrist':
                    self.message = '取物：底盘保持停车，腕关节正在补偿夹爪高度'
                elif phase == 'grasp_rise_readback':
                    self.message = '取物：等待关节反馈确认夹爪已到抓取高度'
                elif phase == 'vision_align':
                    self.message = '取物：相机同帧观测标签和双指，闭环调整腰轴'
                elif phase == 'place_vision_align':
                    self.message = '置物：等待新画面中的碗心，用腰轴对准前插落点'
                elif phase == 'pickup_retry_stow':
                    self.message = self.arm_state.get('error') or '目标不可达，收臂后重新对准'
                else:
                    self.message = f'{self.operation}：{phase}'
            if self.arm_future and self.arm_future.done():
                if not self.arm_future.result().success:self.fail(self.arm_future.result().message);return
                self.arm_future=None
            expected='carrying' if self.operation=='pick' else 'released'
            if self.field and self.arm_future is None and self.arm_state.get('phase') == 'redock_required':
                self.owned_arm_request = None
                if self.consume_pick_realign(self.arm_state.get('pick_realign_stamp')):
                    return
                if self.pick_redocked:
                    self.fail(str(self.arm_state.get('error')))
                else:
                    self.pick_redocked = True
                    self.station = None
                    self.dock_samples = 0
                    if self.operation == 'pick' and getattr(self, 'pickup_handoff_tree', ''):
                        self.transition('pick_handoff')
                        self.send_pick_handoff()
                    else:
                        self.transition('dock')
                return
            if self.arm_future is None and self.arm_state.get('phase')==expected and not self.arm_state.get('busy',True):
                self.owned_arm_request = None
                if self.field and self.operation == 'place':
                    self.completed.append('place')
                    self.mode = 'hold'
                    self.transition('field_return')
                    return
                if self.operation=='pick':self.completed.append(self.operation)
                self.reverse_origin=matrix(self.tf.lookup_transform('odom','base_link',Time()))[:2,3]
                self.transition('back_from_station')
        elif stage=='back_from_station':
            self.mode='dock';p=matrix(self.tf.lookup_transform('odom','base_link',Time()))[:2,3]
            if np.linalg.norm(p-self.reverse_origin)>.18:
                self.mode='hold'
                if (self.field and self.fixed_corners is None and self.operation == 'pick'
                        and self.route['transitions'][len(self.corners)].get('after_pick')):
                    self.leave_field_pickup()
                else:
                    self.transition('verify_place' if self.operation=='place' else 'outer')
                return
            cmd=Twist();cmd.linear.x=-.035
            self.dock_command=cmd if self.dock_safe(cmd) else Twist()
        elif stage=='verify_place':
            self.mode='hold'
            if self.arm_future is not None:
                if not self.arm_future.done():return
                if self.arm_future.result().success:
                    self.completed.append('place');self.transition('outer')
                self.arm_future=None
            elif ros_seconds(self)-self.obs_time<.8:
                self.arm_future=self.arm_clients['confirm_place'].call_async(Trigger.Request())
        elif stage=='park_approach':
            self.mode='nav'
            if self.direct_done():self.transition('park_enter');self.direct_goal(self.bay['inside'],self.bay['yaw'])
        elif stage=='park_enter':
            self.mode='nav'
            if self.direct_done():self.mode='hold';self.transition('park_wait')
        elif stage=='park_wait':
            self.mode='hold'
            if self.get_clock().now().nanoseconds/1e9-self.stage_time>self.cfg['parking_wait']:self.transition('park_exit')
        elif stage=='park_exit':
            self.mode='dock';p,a=self.pose()
            if np.linalg.norm(p-self.bay['entry'])<.10:
                self.completed.append('park');self.mode='hold';self.transition('return_start')
                # Nav2 goes around the bay's north wall to the observed START.
                # Returning to the place station would add an unnecessary backtrack.
                self.direct_goal(self.start_pose[:2],self.start_pose[2])
            else:
                cmd=Twist();cmd.linear.x=-.035;cmd.angular.z=self.yaw_pid.command(angle_difference(self.bay['yaw'], a), self.measured_yaw_rate, ros_seconds(self), .15)
                self.dock_command=cmd if self.dock_safe(cmd) else Twist()
        elif stage=='return_start':
            self.mode='nav'
            if self.direct_done():
                distances,_=cKDTree(self.grid.map_occupied).query(self.start_structure)
                self.return_structure_match=float(np.mean(distances<.18))
                if self.return_structure_match<.6:self.fail('Start structure association failed after parking');return
                self.completed.append('return');self.mode='hold';self.active=False;self.phase='done'
                self.transition('complete');self.message='完整课程完成：取物、搬运、放置、停车进出并返回观测起点'
                self.get_logger().info('COURSE COMPLETE '+str(self.pose()[0].tolist()))
    def publish(self):
        super().publish()
        if not self.field or self.start_pose is None:return
        try: transform = matrix(self.tf.lookup_transform('map', 'odom', Time()))
        except TransformException:return
        markers = MarkerArray()
        for index, key in enumerate(('workpiece', 'bowl', 'pickup_bowl'), 1):
            target = self.field_targets.get(key)
            if target is None or (key == 'workpiece' and 'pick' in self.completed):continue
            current_bowl = self.field_targets.get('bowl')
            if key == 'pickup_bowl' and current_bowl and np.linalg.norm(
                    np.asarray(current_bowl['position'][:2]) - target['position'][:2]) < .12:
                continue
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.ns = 'field_targets'
            marker.id = index
            marker.type = Marker.ARROW if key == 'workpiece' else Marker.CYLINDER
            marker.action = Marker.ADD
            marker.lifetime.nanosec = 600000000
            p = transform @ np.array([*target['position'], 1.])
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = map(float, p[:3])
            angle = target.get('yaw', 0.) + math.atan2(transform[1, 0], transform[0, 0])
            marker.pose.orientation.z, marker.pose.orientation.w = math.sin(angle/2), math.cos(angle/2)
            marker.scale.x, marker.scale.y, marker.scale.z = (.17, .03, .03) if key == 'workpiece' else (.155, .155, .015)
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1., .75, .1, .9
            markers.markers.append(marker)
        if self.field_normal is not None and self.operation in ('pick', 'place') and self.course_stage in (
                'drain_navigation', 'field_approach', 'pick_handoff', 'place_handoff', 'handoff_align',
                'dock', 'settle', 'manipulate'):
            _, target = self.field_target()
            record = self.arm_state.get('pick_record') if self.operation == 'place' else None
            if target is not None and (self.operation == 'pick' or record):
                normal = (target['yaw'] + self.field_face * math.pi / 2
                          if self.operation == 'pick' and not getattr(self, 'pickup_handoff_tree', '')
                          else self.field_normal)
                distance = self.docking['pick_distance'] if self.operation == 'pick' else record['distance']
                if self.course_stage in ('pick_handoff', 'place_handoff', 'handoff_align') and self.direct_nominal is not None:
                    position, heading = self.direct_nominal
                else:
                    position, heading = self.field_goal(target, normal, distance, transform)
                marker = Marker()
                marker.header.frame_id = 'map'
                marker.ns = 'field_docking'
                marker.type = Marker.ARROW
                marker.action = Marker.ADD
                marker.lifetime.nanosec = 600000000
                marker.pose.position.x, marker.pose.position.y = map(float, position)
                marker.pose.position.z = .045
                marker.pose.orientation.z, marker.pose.orientation.w = math.sin(heading/2), math.cos(heading/2)
                marker.scale.x, marker.scale.y, marker.scale.z = .19, .035, .035
                marker.color.r, marker.color.g, marker.color.b, marker.color.a = .1, .9, .3, .9
                markers.markers.append(marker)
                if self.operation == 'pick':
                    if self.course_stage == 'dock' and self.pick_lookahead_odom is not None:
                        dot = Marker()
                        dot.header.frame_id = 'odom'
                        dot.ns, dot.type = 'pick_lookahead', Marker.SPHERE
                        dot.pose.position.x, dot.pose.position.y = map(float, self.pick_lookahead_odom)
                        dot.pose.position.z = .055
                        dot.pose.orientation.w = 1.
                        dot.scale.x = dot.scale.y = dot.scale.z = .028
                        dot.color.r, dot.color.b, dot.color.a = 1., 1., 1.
                        dot.lifetime.nanosec = 600000000
                        markers.markers.append(dot)
                    for index, frame in enumerate(('base_link', 'px100/ee_gripper_link')):
                        try:
                            pose = matrix(self.tf.lookup_transform('map', frame, Time()))
                            base = matrix(self.tf.lookup_transform('map', 'base_link', Time()))
                        except TransformException:
                            continue
                        arrow = Marker()
                        arrow.header.frame_id = 'map'
                        arrow.ns, arrow.id = 'straight_insertion', index
                        arrow.type = Marker.ARROW
                        arrow.lifetime.nanosec = 600000000
                        origin = pose[:3, 3]
                        arrow.pose.position.x, arrow.pose.position.y, arrow.pose.position.z = map(float, origin)
                        angle = math.atan2(base[1, 0], base[0, 0])
                        arrow.pose.orientation.z, arrow.pose.orientation.w = math.sin(angle/2), math.cos(angle/2)
                        arrow.scale.x, arrow.scale.y, arrow.scale.z = (.34, .01, .016)
                        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = (1., .2, .1, .9) if index else (.1,.5,1.,.9)
                        markers.markers.append(arrow)
        self.field_marks.publish(markers)

if __name__=='__main__':spin(CourseMission)
