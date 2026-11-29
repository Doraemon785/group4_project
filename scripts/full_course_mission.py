#!/usr/bin/env python3
"""Extend the observed outer-lap mission with sensor-driven stations and a bay detour."""
import json,math,time,uuid
from pathlib import Path
import numpy as np,yaml
from scipy.spatial import cKDTree
from visualization_msgs.msg import Marker, MarkerArray
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist,Polygon,PolygonStamped
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry,OccupancyGrid
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points_numpy
from std_msgs.msg import String
from std_srvs.srv import Trigger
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
from tony_slam_arm.finger_vision import finger_surfaces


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


class CourseMission(TopologicalMission):
    def __init__(self):
        super().__init__()
        share = Path(get_package_share_directory('tony_slam'))
        course_config = yaml.safe_load((share/'config/full_course.yaml').read_text())
        self.cfg = course_config['mission']
        self.real = self.declare_parameter('real', False).value
        self.motion = self.declare_parameter('enable_motion', True).value
        self.field = self.route.get('mission') == 'three_obstacle_field'
        self.travel_clearance = None
        self.chassis_clearance = padded_radius(chassis_footprint(), self.footprint_padding)
        field_config = yaml.safe_load((share/'config/field_task.yaml').read_text())
        self.docking = field_config['docking']
        self.yaw_pid = YawPID(self.docking['center_pid'])
        self.measured_yaw_rate = 0.
        if self.field:
            self.get_logger().info(f"Pickup docking: lookahead={self.docking['pick_lookahead']} m, "
                                   f"control period={self.docking['pick_control_period']} s")
            opening = course_config['manipulation']['open']
            left, right = finger_surfaces(share)
            self.pick_side_room = (opening + min(left[:, 1].min(), -right[:, 1].max())
                                   - .005 - field_config['arm']['alignment_clearance'])
            self.bowl_dimensions = field_config['bowl']
            self.create_subscription(PointCloud2, '/course/depth/obstacles', self.place_surface, qos_profile_sensor_data)
            self.square_side = field_config['tape']['real_side' if self.real else 'sim_side']
            self.escape_clients = {action: ActionClient(self, action, name) for action, name in
                                   [(Spin, '/spin'), (BackUp, '/backup'), (DriveOnHeading, '/drive_on_heading')]}
            self.clear_global = self.create_client(
                ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
            self.create_subscription(Log, '/rosout', self.planner_log, 100)
            self.keepout = FieldKeepout(self, field_config)
            self.gimbal_state = {}
            self.gimbal_time = 0.
            self.insert_done = self.create_publisher(String, '/course/base_insert_done', 5)
            self.field_marks = self.create_publisher(MarkerArray, '/course/field_targets', latched())
            self.create_subscription(String, '/course/tag_observation', self.tag_observed, 5)
            self.create_subscription(String, '/course/gimbal_state', self.gimbal_updated, latched())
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
        self.arm_clients={op:self.create_client(Trigger,'/course/arm/'+op) for op in ['pick','place','stow','cancel','confirm_place']}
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
            self.create_subscription(String, '/course/native_turn_result', self.pick_turn_result, 5)
            self.create_service(Trigger, '/mission/prepare_reset', self.prepare_reset)
        self.create_timer(.05,self.heartbeat)

    def clear_workstations(self):
        self.course_stage = 'outer'
        self.completed = []
        self.station = self.operation = self.arm_future = None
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
        self.pick_turn_done = False
        self.pick_turn_request = None
        self.align_point = self.tag_stamp = self.pick_lookahead_odom = self.finished_insert = None

    def prepare_reset(self, _, response):
        self.active = False
        self.phase = 'resetting'
        self.mode = 'hold'
        self.dock_command = Twist()
        self.message = '正在复位整套课程，等待重新建图'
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
        events = self.legs[min(len(self.corners), len(self.legs)-1)]['events']
        if 'pick' not in self.completed:
            return 'pick' if 'pick' in events else None
        if 'place' not in self.completed:
            return 'place'
        return None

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
                      and (kind != 'place' or not self.near_square(square, self.field_targets.get('pick_tape') or self.field_targets.get('restored_pick_site')))]
        if candidates:
            reference = old['position'][:2] if old else base
            self.field_targets[key] = min(candidates, key=lambda square:
                np.linalg.norm(np.asarray(square['position'][:2]) - reference))
        return self.field_targets.get(key)

    def observed(self,m):
        self.observation=json.loads(m.data);self.obs_time=ros_seconds(self)
        if not self.field or self.observation.get('frame') != 'odom':return
        objects = self.observation['objects']
        piece, bowl = objects.get('workpiece'), objects.get('bowl')
        kind = self.expected_station() if self.active else None
        square = (self.observe_squares(kind, objects.get('tapes', []), self.observation['observing_base'])
                  if kind else None)
        if kind == 'pick' and self.near_square(piece, square) and self.observation['stamp'] > (self.tag_stamp or -1):
            self.field_targets['workpiece'] = piece
            self.tag_stamp = self.observation['stamp']
        if kind == 'pick' and self.near_square(bowl, square):
            self.field_targets['pickup_bowl'] = bowl
        if bowl and kind == 'place':
            if not self.near_square(bowl, self.field_targets.get('pick_tape') or self.field_targets.get('restored_pick_site')):
                if square is None or self.near_square(bowl, square):
                    target = dict(bowl)
                    if square is not None:
                        target['position'] = [*square['position'][:2], bowl['position'][2]]
                    self.record_place_bowl(target, self.observation['stamp'])
        elif bowl and kind == 'pick':
            self.keepout.update(bowl, self.observation['stamp'], 'pick', self.grid)
            if self.near_square(bowl, square):
                self.update_bowl(bowl, self.observation['stamp'])

    def record_place_bowl(self, bowl, stamp):
        if stamp <= self.bowl_stamp:
            return
        self.update_bowl(bowl, stamp)
        if self.bowl_stamp == stamp:
            self.keepout.update(bowl, stamp, 'place', self.grid)
            self.field_targets['place_bowl'] = bowl

    def place_surface(self, msg):
        if not self.active or self.expected_station() != 'place' or self.course_stage not in (
                'outer', 'drain_navigation', 'field_view', 'field_identify', 'dock'):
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
        if 'pick' in self.completed:
            return
        obs = json.loads(msg.data)
        if not self.active or not self.near_square(obs['workpiece'], self.field_targets.get('pick_tape') or self.field_targets.get('restored_pick_site')):
            return
        if self.tag_stamp is not None and obs['stamp'] <= self.tag_stamp:
            return
        self.tag_stamp = obs['stamp']
        self.field_targets['workpiece'] = obs['workpiece']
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
    def arm_update(self,m):self.arm_state=json.loads(m.data);self.arm_time=ros_seconds(self)
    def odometry(self,m):
        self.measured_yaw_rate = m.twist.twist.angular.z
        self.speed=abs(m.twist.twist.linear.x)+abs(m.twist.twist.angular.z);self.odom_time=ros_seconds(self)
    def observe_center_stop(self, msg):
        if self.course_stage != 'settle':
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
        if getattr(self, 'real', False) and (not self.motion or not self.arm_state.get('ready', False) or
                                             (not self.active and self.arm_state.get('payload_offset') is not None)):
            return False
        if self.navigation_clearance is None:
            return False
        if self.field:
            # SLAM republishes a latched map; Nav2 owns costmap/TF currency.
            # Workcell stages consume their own observations and arm results.
            return (self.grid is not None and self.center_costmap is not None and self.nav_active and self.nav.server_is_ready()
                    and bool(self.traffic))
        return (super().ready() and self.arm_state.get('ready', False)
                and ros_seconds(self) - self.obs_time < 1. and self.local_pose_fresh())
    def start(self, request, response):
        response = super().start(request, response)
        if response.success and self.real and self.field:
            self.mode = 'hold'
            self.transition('startup_stow')
            self.message = '起步前收臂，底盘保持静止'
        return response

    def startup_stow(self):
        client = self.arm_clients['stow']
        if self.arm_future is None:
            if client.service_is_ready():
                self.arm_future = client.call_async(Trigger.Request())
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
            self.arm_future = None
            self.transition('outer')
            self.message = '收臂完成，开始外圈导航'
        elif self.arm_state.get('phase') == 'canceled':
            self.fail('起步收臂已取消')

    def uses_chassis_outline(self):
        return (self.field and self.operation in ('pick', 'place') and self.course_stage in
                ('drain_navigation', 'field_view', 'field_identify', 'field_cancel_view',
                 'field_approach', 'dock', 'pick_turn', 'settle', 'manipulate', 'back_from_station', 'verify_place'))

    def heartbeat(self):
        safe = self.active and not self.controller_timing and self.arm_state.get('phase') != 'failed'
        if not safe or self.mode == 'hold':
            self.yaw_pid.reset()
        control = {'mode': self.mode if safe else 'hold', 'chassis_only': self.uses_chassis_outline()}
        if safe and self.mode == 'dock' and self.course_stage == 'pick_turn':
            control['native_turn'] = self.pick_turn_request
        publish_json(self.control, control)
        self.dock_pub.publish(self.dock_command if safe and self.mode=='dock' else Twist())
        tracking = self.field and self.active and 'pick' not in self.completed and (
            self.operation == 'pick' or 'pick' in self.legs[min(len(self.corners), len(self.legs)-1)]['events'])
        track_place = (self.field and self.active and self.operation == 'place'
                       and self.course_stage in ('drain_navigation', 'field_approach', 'dock', 'settle'))
        kind = self.expected_station() if self.field and self.active else None
        searching = bool(kind and (self.course_stage == 'outer' or
                         (self.course_stage in ('drain_navigation', 'field_view', 'field_identify')
                          and self.field_normal is None)))
        square = self.field_targets.get(kind + '_tape') if searching else None
        seen_squares = (self.observation or {}).get('objects', {}).get('tapes', []) if square else []
        square_visible = any(self.near_square(item, square) for item in seen_squares)
        publish_json(self.course_state,dict(stage=self.course_stage,completed=self.completed,operation=self.operation,
            mode=self.mode,arm=self.arm_state,station=self.station,bay=self.bay,message=self.status_message(),
            gimbal_bowl=(self.field_targets.get('bowl', {}).get('position')
                         if track_place or (tracking and self.operation == 'pick') else None),
            gimbal_square=square['position'] if square else None, gimbal_find_square=searching,
            gimbal_square_visible=square_visible,
            gimbal_place=track_place,
            gimbal_track=searching or track_place or (tracking and self.arm_state.get('phase') not in ('recenter_after_stow','carry_pose','carrying')),
            gimbal_hold=tracking and self.course_stage == 'manipulate'))
    def stopped_on_odometry(self):
        return (self.still_since_ns is not None and self.still_last_ns - self.still_since_ns >= 300_000_000
                and ros_seconds(self) - self.still_received < .15)

    def set_mission_period(self, seconds):
        period_ns = round(seconds * 1e9)
        if self.mission_timer.timer_period_ns != period_ns:
            self.mission_timer.timer_period_ns = period_ns
            self.mission_timer.reset()

    def transition(self,stage):
        pick_docking = stage == 'dock' and self.field and self.operation == 'pick'
        self.set_mission_period(self.docking['pick_control_period'] if pick_docking else self.MISSION_PERIOD)
        if stage == 'settle':
            self.still_since_ns = self.still_last_ns = None
        self.yaw_pid.reset()
        self.course_stage=stage;self.stage_time=self.get_clock().now().nanoseconds/1e9;self.dock_command=Twist()
        self.get_logger().info('COURSE '+stage)
    def stop_children(self):
        self.set_mission_period(self.MISSION_PERIOD)
        if getattr(self, 'recovery', None) and self.recovery['action']:
            self.stopping_recovery = self.recovery['action']
            self.stopping_recovery.cancel()
        self.recovery = self.abort_check = None
        self.pending_direct_goal = None
        self.mode='hold';self.dock_command=Twist()
        if getattr(self,'direct_handle',None):self.direct_handle.cancel_goal_async()
        elif getattr(self,'direct_future',None):
            self.direct_future.add_done_callback(lambda f: f.result().cancel_goal_async()
                                                 if f.result() and f.result().accepted else None)
        if hasattr(self,'arm_clients') and self.arm_clients['cancel'].service_is_ready():self.arm_clients['cancel'].call_async(Trigger.Request())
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
        if self.course_stage=='outer':super().uncertain(error)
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
        pose = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
        position = pose[:2, 3]
        direction = request.get('direction', 1)
        remaining = direction * float((request['goal'] - position) @ request['axis'])
        if remaining <= 0. or self.finished_insert == request['token']:
            self.finished_insert = request['token']
            self.mode = 'hold'
            if self.speed <= .002:
                self.insert_done.publish(String(data=request['token']))
            return
        heading = math.atan2(pose[1, 0], pose[0, 0])
        if self.local_grid is None:
            return
        outline = self.footprint if self.arm_state.get('phase') == 'pregrasp_retreat' else chassis_footprint()
        if not swept_free(self.local_grid, outline, position, heading,
                          np.empty((0, 2)), travel=direction * remaining, padding=.006):
            self.fail('工位直行路径被局部代价地图阻挡，底盘保持停止')
            return
        self.mode = 'dock'
        self.dock_command.linear.x = direction * min(self.docking['insert_speed'], max(.003, remaining))

    def planner_log(self, msg):
        if msg.name.rsplit('.', 1)[-1] == 'planner_server' and 'starting point in lethal space' in msg.msg.lower():
            self.planner_rejection_ns = Time.from_msg(msg.stamp).nanoseconds

    def navigate(self, target, angle, kind):
        self.plan_started_ns = self.get_clock().now().nanoseconds
        return super().navigate(target, angle, kind)

    def navigate_mapped_corner(self):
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

    def finish_semantic_goal(self, goal):
        if goal['kind'] == 'rejoin_corner':
            self.corners[-1]['pose'] = [goal['x'], goal['y'], goal['yaw']]
            self.heading = goal['yaw']
            self.rejected_goals.clear()
            return
        super().finish_semantic_goal(goal)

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
            self.message = '停车，等待 Nav2 从 SLAM 地图重建全局代价地图'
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
        if self.start_blocked():
            self.pending_direct_goal = None
            self.begin_recovery('direct', dict(x=position[0], y=position[1]))
            return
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
            self.message = '等待工位附近出现可通行的替代目标'
            return
        self.controller_timing = ''
        self.plan_started_ns = self.get_clock().now().nanoseconds
        self.direct_yaw = angle
        self.direct_target = target
        self.canceling_direct_goal = False
        self.message = 'Nav2 正在前往工位目标'
        self.phase = 'running'
        self.pending_direct_goal = None
        if np.linalg.norm(target - self.pose()[0]) <= MIN_SEMANTIC_DISTANCE:
            self.direct_in_range = True
            self.mode = 'hold'
            self.message = '已在工位导航点 10 cm 内，转入下一阶段'
            return
        from geometry_msgs.msg import PoseStamped
        pose=PoseStamped();pose.header.frame_id='map';pose.header.stamp=self.get_clock().now().to_msg();pose.pose.position.x=float(target[0]);pose.pose.position.y=float(target[1]);pose.pose.orientation.z=math.sin(angle/2);pose.pose.orientation.w=math.cos(angle/2)
        self.direct_future=self.nav.send_goal_async(NavigateToPose.Goal(pose=pose));self.mode='nav'

    def reported_goal(self):
        if self.direct_target is not None and (self.direct_result is not None or
                self.direct_future is not None or self.course_stage in
                ('field_view', 'field_approach', 'field_leave_pick', 'park_enter', 'park_exit')):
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
        xy, heading = docking_pose(target['position'], normal, distance)
        p = transform @ np.array([*xy, 0., 1.])
        return p[:2], heading + math.atan2(transform[1, 0], transform[0, 0])

    def select_field_face(self, kind, target):
        p, _ = self.pose()
        odom_to_map = matrix(self.tf.lookup_transform('map', 'odom', Time()))
        center = (odom_to_map @ np.array([*target['position'], 1.]))[:2]
        if np.linalg.norm(center - p) > self.cfg['station_search_range']:return False
        dx, dy = p - center
        heading = math.atan2(dy, dx) - math.atan2(odom_to_map[1, 0], odom_to_map[0, 0])
        initial = target['yaw'] if kind == 'pick' else heading
        normals = [initial + i * math.pi / 2 for i in range(4)]
        candidates = []
        for normal in normals:
            near, _ = self.field_goal(target, normal, self.docking['approach_distance'], odom_to_map)
            if self.center_costmap is None or not self.center_costmap.free(near, allow_unknown=True)[0]:
                continue
            candidates.append((float(np.linalg.norm(near - p)), normal))
        if not candidates:return False
        self.operation = kind
        self.field_normal = min(candidates)[1]
        # Remember the selected face even if a square marker is viewed from another angle.
        self.field_face = round((self.field_normal - initial) / (math.pi / 2))
        return True

    def start_pick_dock(self):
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
        lead = self.docking['pick_lookahead']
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

    def begin_field_station(self):
        kind = self.expected_station()
        square = self.field_targets.get(kind + '_tape') if kind else None
        if kind == 'place' and 'place_bowl' in self.field_targets:
            self.operation = kind
            self.field_inspection = None
            self.pause_outer()
            return True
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
        self.message = '发现取物方框，开始对接' if kind == 'pick' else '发现放置方框，开始对接'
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
        normal = target['yaw'] + self.field_face * math.pi / 2
        base_from_odom = np.linalg.inv(odom_from_base)
        goal, heading = self.field_goal(target, normal, distance, base_from_odom)
        heading = angle_difference(heading, 0.)
        forward_axis = np.array([math.cos(heading), math.sin(heading)])
        dx = float(goal @ forward_axis)
        dy = float(goal @ np.array([-forward_axis[1], forward_axis[0]]))
        return dx, dy, heading

    def pick_turn_result(self, message):
        result = json.loads(message.data)
        if (not self.active or self.course_stage != 'pick_turn' or not self.pick_turn_request
                or result.get('token') != self.pick_turn_request['token']):
            return
        self.pick_turn_request = None
        self.mode = 'hold'
        self.get_logger().info('PICK_TURN_RESULT ' + json.dumps(result))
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
        if not target:
            self.yaw_pid.reset()
            self.message = '等待识别工位'
            return
        odom_from_base = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
        dx, dy, heading = self.docking_error(target, odom_from_base)
        if not picking:
            arrived = abs(dx) <= self.cfg['docking_tolerance']
            cmd = Twist()
            cmd.angular.z = self.yaw_pid.command(heading, self.measured_yaw_rate, ros_seconds(self), .2)
            if arrived and abs(heading) * self.arm_state['pick_record']['distance'] <= self.cfg['docking_tolerance']:
                self.mode = 'hold'
                self.station = dict(frame='odom', stage='place', stamp=self.get_clock().now().nanoseconds,
                                    objects={'bowl': target})
                self.get_logger().info(f"PLACE_DOCK radius error={dx:.4f} m, bearing={heading:.4f} rad")
                self.transition('settle')
            else:
                cmd.linear.x = float(np.clip(.7 * dx, -.025, .045)) * max(0., math.cos(heading))**4
                if self.dock_safe(cmd):
                    self.dock_command = cmd
            return
        fits = straight_pick_fits(dx, dy, heading, self.docking['pick_distance'], self.pick_side_room)
        can_align = getattr(self, 'real', False) and not self.pick_turn_done
        if (dx <= self.cfg['docking_tolerance'] or
                (can_align and not fits and (self.pick_straight or dx <= self.docking['position_tolerance']))):
            if (not fits and not can_align) or dx < -self.docking['position_tolerance']:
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
        if not fits and (self.pick_straight or dx <= self.docking['position_tolerance']):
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
        if dx <= self.docking['pick_lookahead'] and fits:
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
                               f'heading={heading:.4f} v={self.dock_command.linear.x:.4f} '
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
            self.acquire_dock_target()
            return True
        if stage == 'field_approach':
            self.mode = 'nav'
            if self.direct_done():
                self.dock_samples = 0
                self.field_realign = False
                self.transition('dock')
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
                key, target = self.field_target()
                if target is None:return True
                self.station = dict(frame='odom', stage=self.operation, stamp=self.get_clock().now().nanoseconds,
                                    objects={key:target})
                if self.operation == 'pick':
                    pose = matrix(self.tf.lookup_transform('odom', 'base_link', Time()))
                    dx, dy, error = self.docking_error(target, pose)
                    if self.real:
                        if self.align_stopped_pick(dx, dy, error):
                            self.station = None
                            return True
                    if (abs(dx) > self.docking['position_tolerance'] or not straight_pick_fits(
                            dx, dy, error, self.docking['pick_distance'], self.pick_side_room)):
                        self.station = None
                        self.fail(f'停稳后直行未对准：纵向 {dx:.3f} m，横向 {dy:.3f} m，轴差 {math.degrees(error):+.1f}°')
                        return True
                    self.get_logger().info(f'停车时取物面轴线偏差 {math.degrees(error):+.2f}°')
                    bowl = self.field_targets.get('pickup_bowl') or self.field_targets.get('bowl')
                    if bowl is not None:
                        self.station['objects']['bowl'] = bowl
            publish_json(self.target_pub, self.station)
            client = self.arm_clients[self.operation]
            if client.service_is_ready() and self.arm_state.get('target_stamp') == self.station['stamp']:
                self.arm_future = client.call_async(Trigger.Request())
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

    def step(self):
        if not self.active:self.mode='hold';return
        if self.arm_state.get('phase') == 'failed':
            self.fail(str(self.arm_state.get('error') or 'Arm operation failed'));return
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
            if self.course_stage=='outer':super().step()
            return
        stage=self.course_stage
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
                if self.operation == 'place' and target is not None:
                    self.dock_command = Twist()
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
            self.arm_future=client.call_async(Trigger.Request());self.transition('manipulate')
        elif stage=='manipulate':
            self.mode='hold'
            if self.field:
                phase = self.arm_state.get('phase', 'queued')
                if (self.operation, phase) in (('pick','base_insert'), ('pick','pregrasp_retreat'), ('place','release_retreat')) and self.arm_state.get('base_insert'):
                    self.insert_with_base(self.arm_state['base_insert'])
                    return
                self.message = ('取物：用相机更新工件位置，用同一时刻的 TF 核对双指对齐'
                                if phase == 'vision_align' else f'{self.operation}：{phase}')
            if self.arm_future and self.arm_future.done():
                if not self.arm_future.result().success:self.fail(self.arm_future.result().message);return
                self.arm_future=None
            expected='carrying' if self.operation=='pick' else 'released'
            if self.field and self.arm_future is None and self.arm_state.get('phase') == 'redock_required':
                if self.pick_redocked:
                    self.fail(str(self.arm_state.get('error')))
                else:
                    self.pick_redocked = True
                    self.station = None
                    self.dock_samples = 0
                    self.transition('dock')
                return
            if self.arm_future is None and self.arm_state.get('phase')==expected and not self.arm_state.get('busy',True):
                if self.field and self.operation == 'place':
                    self.completed.append('place')
                    self.transition('outer')
                    if self.start_blocked():
                        self.begin_recovery('outer')
                    return
                if self.operation=='pick':self.completed.append(self.operation)
                self.reverse_origin=matrix(self.tf.lookup_transform('odom','base_link',Time()))[:2,3]
                self.transition('back_from_station')
        elif stage=='back_from_station':
            self.mode='dock';p=matrix(self.tf.lookup_transform('odom','base_link',Time()))[:2,3]
            if np.linalg.norm(p-self.reverse_origin)>.18:
                self.mode='hold'
                if self.field and self.operation == 'pick' and self.route['transitions'][len(self.corners)].get('after_pick'):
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
                'drain_navigation', 'field_approach', 'dock', 'settle', 'manipulate'):
            _, target = self.field_target()
            record = self.arm_state.get('pick_record') if self.operation == 'place' else None
            if target is not None and (self.operation == 'pick' or record):
                normal = (target['yaw'] + self.field_face * math.pi / 2
                          if self.operation == 'pick' else self.field_normal)
                distance = self.docking['pick_distance'] if self.operation == 'pick' else record['distance']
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
