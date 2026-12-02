"""One map/TF-driven topology task node. No simulator or course geometry inputs."""
import json
import math
from pathlib import Path
import uuid
from collections import deque
import numpy as np
import yaml
from scipy.spatial import cKDTree
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from lifecycle_msgs.srv import GetState
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from nav2_msgs.msg import Costmap
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException
from visualization_msgs.msg import Marker, MarkerArray
from .common import ros_seconds, latched, publish_json, matrix
from .start_recovery import center_cost
from .topology_geometry import CenterCostmap, ObservedGrid, yaw, MIN_SEMANTIC_DISTANCE
from .footprint import padded_radius, projected_footprint
from ament_index_python.packages import get_package_share_directory


class TopologicalMission(Node):
    MISSION_PERIOD = 0.25
    fixed_corners = None
    fixed_start = None

    def __init__(self):
        super().__init__('topological_mission')
        self.declare_parameter('route_file', '')
        for key, value in dict(preferred_wall_clearance=.38, global_footprint_padding=0.0,
                               tracking_tf_tolerance=.5, tracking_stamp_lead=1.,
                               arrival_xy_tolerance=.1, autostart=False).items():
            self.declare_parameter(key, value)
        self.route = yaml.safe_load(Path(self.get_parameter('route_file').value).read_text())
        self.return_tree = self.declare_parameter('return_behavior_tree', '').value
        self.trust_start = self.route.get('start_wall') == 'nearest_right_obstacle'
        if self.route.get('boundary_side') != 'right' or not self.route.get('transitions') or any(
                item.get('exit') != 'left' or item.get('detect') != 'boundary_corner'
                for item in self.route['transitions']):
            raise ValueError('Supported topology is an ordered left-turn outer cycle with right boundary')
        if any(key in self.route for key in ['width', 'height', 'waypoints', 'coordinates']):
            raise ValueError('A topology route cannot contain surveyed metric geometry')
        self.legs = self.route.get('legs', [])
        if self.legs and len(self.legs) != len(self.route['transitions']) + 1:
            raise ValueError('Topology requires one leg before the first corner and one after each corner')
        landmarks_file = self.declare_parameter('landmarks_file', '').value
        self.fixed_start = None
        if landmarks_file:
            landmarks = yaml.safe_load(Path(landmarks_file).read_text())
            corners = landmarks['corners']
            expected = {step['id'] for step in self.route['transitions']}
            if landmarks['frame_id'] != 'map' or set(corners) != expected:
                raise ValueError('Fixed landmarks must be in map and match all route corner IDs')
            for name, pose in corners.items():
                if not isinstance(pose, list) or len(pose) != 3 or not all(
                        isinstance(v, (int, float)) and math.isfinite(v) for v in pose):
                    raise ValueError(f'Invalid map landmark {name}: expected [x, y, yaw_rad]')
            self.fixed_corners = corners
            if self.declare_parameter('use_fixed_start', False).value:
                self.fixed_start = landmarks['start']
        self.tf = Buffer(); self.listener = TransformListener(self.tf, self)
        self.grid = None; self.map_received = 0.; self.traffic = {}
        self.last_tick = None;self.tick_dt = 0.
        self.clear_navigation_run()
        self.footprint = projected_footprint(get_package_share_directory('tony_slam'))
        self.footprint_padding = self.get_parameter('global_footprint_padding').value
        self.travel_clearance = padded_radius(self.footprint, self.footprint_padding)
        self.filtered_queue = deque(maxlen=8)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.lifecycle = self.create_client(GetState, '/bt_navigator/get_state')
        self.ready_query = None; self.nav_active = False; self.next_query = 0.
        self.state_pub = self.create_publisher(String, '/mission/state', latched())
        self.markers_pub = self.create_publisher(MarkerArray, '/mission/markers', latched())
        self.center_costmap = None
        self.create_subscription(Costmap, '/global_costmap/costmap_raw', self.on_center_costmap, latched())
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched())
        self.create_subscription(LaserScan, '/scan_slam', self.filtered_queue.append, qos_profile_sensor_data)
        self.create_subscription(String, '/course/controller_timing', self.on_controller_timing, 1)
        self.create_subscription(String, '/mission/bt_event', self.on_bt_event, 20)
        self.create_subscription(String, '/traffic/state', self.on_traffic, latched())
        self.create_service(Trigger, '/mission/start', self.start)
        self.create_service(Trigger, '/mission/cancel', self.cancel)
        self.mission_timer = self.create_timer(self.MISSION_PERIOD, self.tick)

    def clear_navigation_run(self):
        self.pending_replies = set()
        self.phase = 'idle'; self.message = '等待开始绕圈'; self.run_id = ''
        self.start_pose = None; self.heading = None; self.corners = []; self.goal_count = 0
        self.start_structure = self.initial_wall = self.return_structure_match = None
        self.goal = None; self.sending = None; self.nav_handle = None; self.result = None
        self.rejected_goals = []
        self.controller_timing = ''
        self.canceling_invalid_goal = False
        self.active = False
        self.geometry_ready = False

    @property
    def navigation_clearance(self):
        return self.travel_clearance

    @property
    def navigation_outline(self):
        return self.footprint + np.sign(self.footprint)*self.footprint_padding

    def on_center_costmap(self, message):
        meta = message.metadata
        if message.header.frame_id != 'map' or meta.resolution <= 0 or not meta.size_x or not meta.size_y:
            self.center_costmap = None
            return
        costs = np.asarray(message.data, dtype=np.uint8).reshape(meta.size_y, meta.size_x)
        updated = CenterCostmap(costs, meta.resolution, [meta.origin.position.x, meta.origin.position.y])
        if self.rejected_goals and self.center_costmap is not None:
            reopened = ~self.center_costmap.free(self.rejected_goals) & updated.free(self.rejected_goals)
            self.rejected_goals = [p for p, free_again in zip(self.rejected_goals, reopened) if not free_again]
        self.center_costmap = updated

    def check_center_goal(self, target):
        if self.center_costmap is None:
            raise ValueError('等待 Nav2 全局车心代价地图')
        if not self.center_costmap.free(target, allow_unknown=self.fixed_corners is None)[0]:
            raise ValueError(f'车心目标 ({target[0]:.3f}, {target[1]:.3f}) 在全局代价地图中不可通行')

    def remember_rejection(self, target, reason):
        point = tuple(self.center_costmap.centers(target)[0] if self.center_costmap is not None else target)
        if point not in self.rejected_goals:
            self.rejected_goals.append(point)
        self.geometry_ready = False
        self.phase = 'waiting_geometry'
        self.message = f'{reason}；从最新地图重选目标'
        self.get_logger().warn(f'{self.message}，原目标 ({target[0]:.3f}, {target[1]:.3f})')

    def nearby_destination(self, nominal):
        """For a fixed semantic destination try its own cell, then immediate neighbors."""
        cm = self.center_costmap
        if cm is None:
            return None
        if cm.free(nominal, allow_unknown=True)[0]:
            return np.asarray(nominal)
        if not self.endpoint_invalid(nominal):
            return None  # No map cell at this location yet.
        offsets = np.array([(1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)])
        neighbors = cm.centers(nominal)[0] + offsets*cm.resolution
        neighbors = neighbors[np.argsort(np.linalg.norm(neighbors-nominal, axis=1), kind='stable')]
        valid = cm.free(neighbors, excluded=self.rejected_goals)
        return neighbors[valid][0] if valid.any() else None

    def endpoint_invalid(self, target):
        return self.center_costmap is not None and center_cost(self.center_costmap, target) in (253, 254)

    def reselect_outer_goal(self, reason):
        if not self.endpoint_invalid([self.goal['x'], self.goal['y']]):
            self.nav_handle = self.result = None
            self.fail(f'{reason}；终点未证实禁行，保留原目标并停车')
            return
        self.remember_rejection([self.goal['x'], self.goal['y']], '全局终点已变成禁行格')
        self.goal = self.nav_handle = self.result = None
        self.canceling_invalid_goal = False

    def on_map(self, message):
        if message.header.frame_id != 'map' or message.info.resolution <= 0 or not message.info.width or not message.info.height:
            self.grid = None
            return
        origin = message.info.origin
        self.grid = ObservedGrid(np.asarray(message.data).reshape(message.info.height, message.info.width),
                                 message.info.resolution, [origin.position.x, origin.position.y], yaw(origin.orientation))
        self.map_received = ros_seconds(self)

    def on_traffic(self, message):
        try:
            self.traffic = json.loads(message.data)
        except ValueError:
            pass

    def pose(self):
        transform = self.tf.lookup_transform('map', 'base_link', Time()).transform
        return np.array([transform.translation.x, transform.translation.y]), yaw(transform.rotation)

    def ready(self):
        map_current = self.fixed_corners is not None or ros_seconds(self)-self.map_received < 5
        return self.grid is not None and self.center_costmap is not None and map_current and self.nav_active and self.nav.server_is_ready() and bool(self.traffic)

    def start(self, request, response):
        if self.phase != 'idle':
            response.message = '请先复位整个测试，再开始新的一圈。'
        elif not self.ready():
            response.message = '等待地图、TF、传感器和 Nav2 就绪。'
        else:
            try:
                position, angle = self.pose()
                self.start_pose = list(self.fixed_start) if self.fixed_start is not None else [*position.tolist(), angle]
                self.heading = self.start_pose[2]
                if self.fixed_corners is None and self.trust_start:
                    self.refresh_boundary_observations()
                    try:
                        self.associate_start_wall()
                    except ValueError:
                        pass  # Save START now. Retry the wall association when a right return arrives.
                elif self.fixed_corners is None:
                    points=self.grid.map_occupied
                    self.start_structure=points[np.linalg.norm(points-position,axis=1)<1.8].copy()
                    if len(self.start_structure)<10:
                        raise ValueError('Waiting for an observed start structure')
                self.run_id = uuid.uuid4().hex[:8]
                self.pending_replies.clear()
                self.active = True; self.phase = 'running'
                self.message = '按固定地图地标导航' if self.fixed_corners is not None else '沿已观测外边界推进'
                response.success = True
                response.message = 'Topological lap started from the observed pose.'
                self.get_logger().info('MISSION START '+json.dumps(self.start_pose))
            except (TransformException,ValueError) as error:
                response.message = str(error)
        return response

    def cancel_owned_goal(self):
        if self.nav_handle is not None:
            self.nav_handle.cancel_goal_async()
        elif self.sending is not None:
            self.sending.add_done_callback(lambda future: future.result().cancel_goal_async()
                if future.result() and future.result().accepted else None)

    def cancel(self, request, response):
        if self.active:
            self.cancel_owned_goal(); self.active = False; self.phase = 'canceled'
            self.message = '任务已取消；不会自动续跑。'
            response.success = True
        else:
            response.success = False
        response.message = self.message
        return response

    def fail(self, message):
        self.cancel_owned_goal(); self.active = False; self.phase = 'failed'; self.message = message
        self.get_logger().error(message)

    def status_message(self):
        if self.active and self.pending_replies:
            return self.message + '；等待' + '、'.join(sorted(self.pending_replies))
        return self.message

    def reported_goal(self):
        return self.goal

    def publish(self):
        try:
            p, a = self.pose(); current = [*p.tolist(), a]
        except TransformException:
            current = None
        leg = self.legs[len(self.corners)] if self.legs and self.start_pose is not None else None
        publish_json(self.state_pub, dict(phase=self.phase, active=self.active, ready=self.ready(),
            run_id=self.run_id, corners_completed=len(self.corners),
            expected_corners=len(self.route['transitions']), learned_nodes=self.corners,
            leg=leg,
            start=self.start_pose, pose=current, goal=self.reported_goal(), goal_count=self.goal_count,
            return_structure_match=self.return_structure_match,
            navigation_clearance=self.navigation_clearance, geometry_ready=self.geometry_ready,
            message=self.status_message()))
        markers = MarkerArray()
        positions = [] if self.start_pose is None else [self.start_pose[:2]]
        positions += [item['pose'][:2] for item in self.corners]
        if self.phase=='done' and positions:
            positions.append(positions[0])
        if positions:
            marker = Marker(); marker.header.frame_id = 'map'; marker.ns = 'learned_topology'
            marker.id = 0; marker.type = Marker.LINE_STRIP; marker.action = Marker.ADD
            marker.scale.x = .035; marker.color.g = .9; marker.color.a = 1.
            marker.points = [Point(x=float(p[0]), y=float(p[1]), z=.06) for p in positions]
            markers.markers.append(marker)
        labels = ([(self.start_pose, 'START')] if self.start_pose is not None else [])
        if self.fixed_corners is None:
            labels.extend((item['pose'], item['id']) for item in self.corners)
        else:
            labels.extend((self.fixed_corners[step['id']], step['id']) for step in self.route['transitions'])
        for index,(p, name) in enumerate(labels, start=int(self.start_pose is None)):
            marker=Marker();marker.header.frame_id='map';marker.ns='topology_label';marker.id=index
            marker.type=Marker.TEXT_VIEW_FACING;marker.action=Marker.ADD
            marker.pose.position.x=float(p[0]);marker.pose.position.y=float(p[1]);marker.pose.position.z=.22
            marker.pose.orientation.w=1.;marker.scale.z=.16
            marker.color.r=marker.color.g=marker.color.b=marker.color.a=1.
            marker.text=name
            markers.markers.append(marker)
        if self.goal is not None:
            marker = Marker(); marker.header.frame_id = 'map'; marker.ns = 'observed_goal'
            marker.id = 1; marker.type = Marker.SPHERE; marker.action = Marker.ADD
            marker.pose.position.x = self.goal['x']; marker.pose.position.y = self.goal['y']; marker.pose.position.z = .08
            marker.pose.orientation.w = 1.; marker.scale.x = marker.scale.y = marker.scale.z = .13
            marker.color.r = 1.; marker.color.g = .8; marker.color.a = 1.
            markers.markers.append(marker)
        self.markers_pub.publish(markers)

    def goal_pose(self):
        request = PoseStamped(); request.header.frame_id = 'map'
        request.header.stamp = self.get_clock().now().to_msg()
        request.pose.position.x = self.goal['x']; request.pose.position.y = self.goal['y']
        request.pose.orientation.z = math.sin(self.goal['yaw']/2)
        request.pose.orientation.w = math.cos(self.goal['yaw']/2)
        return request

    def navigate_mapped_corner(self):
        if self.fixed_corners is None:
            return False
        name = self.route['transitions'][len(self.corners)]['id']
        x, y, heading = self.fixed_corners[name]
        self.navigate([x, y], heading, 'corner')
        return True

    def finish_semantic_goal(self, goal):
        if goal['kind'] == 'return':
            if self.fixed_corners is None and not self.trust_start:
                distances,_ = cKDTree(self.grid.map_occupied).query(self.start_structure)
                self.return_structure_match = float(np.mean(distances < .18))
                if self.return_structure_match < .6:
                    self.fail('Start pose reached, but original local structure is not sufficiently associated.')
                    return
            self.active = False
            self.phase = 'done'
            self.message = '已按拓扑完成外圈并返回本次观测起点。'
            self.get_logger().info('MISSION COMPLETE')
            return
        if goal['kind'] == 'corner':
            self.rejected_goals.clear()
            identity = self.route['transitions'][len(self.corners)]['id']
            self.heading = goal['yaw']
            self.corners.append(dict(id=identity, pose=[goal['x'], goal['y'], self.heading]))
            self.get_logger().info('CONFIRMED ' + identity)

    def navigate(self, target, angle, kind):
        self.check_center_goal(target)
        if not (kind == 'return' and self.return_tree) and np.linalg.norm(np.asarray(target) - self.pose()[0]) <= MIN_SEMANTIC_DISTANCE:
            self.goal = None
            if kind == 'advance':
                self.uncertain('前进候选距车心不超过 10 cm，等待其他目标')
            else:
                self.finish_semantic_goal(dict(x=float(target[0]), y=float(target[1]), yaw=angle, kind=kind))
            return
        self.canceling_invalid_goal = False
        self.controller_timing = ''
        self.goal = dict(x=float(target[0]), y=float(target[1]), yaw=float(angle), kind=kind)
        request = NavigateToPose.Goal(pose=self.goal_pose())
        if kind == 'return':
            request.behavior_tree = self.return_tree
        self.sending = self.nav.send_goal_async(request)
        self.goal_count += 1
        self.geometry_ready = True
        self.phase = 'running'
        self.message = 'Nav2 正在前往当前语义目标'
        self.get_logger().info('SEMANTIC GOAL '+json.dumps(dict(index=self.goal_count, **self.goal)))

    def on_bt_event(self, message):
        mode, event = message.data.split(':',1)
        reply = {'follow_path_reply': 'FollowPath 接收目标', 'compute_path_to_pose_reply': '路径规划应答',
                 'spin_reply': '原地转向应答', 'backup_reply': '倒车应答',
                 'local_clear_reply': '局部清图应答', 'global_clear_reply': '全局清图应答'}.get(mode)
        if reply:
            if event == 'pending' and self.active:
                self.pending_replies.add(reply)
            else:
                self.pending_replies.discard(reply)
            return

    def scan_points(self):
        transform = None
        for scan in reversed(self.filtered_queue):
            age = (self.get_clock().now()-Time.from_msg(scan.header.stamp)).nanoseconds/1e9
            if not 0 <= age < .8:
                continue
            try:
                transform = self.tf.lookup_transform_full('map', Time(), scan.header.frame_id,
                    Time.from_msg(scan.header.stamp), 'odom')
                break
            except TransformException:
                continue
        if transform is None:
            raise ValueError('Waiting for timestamp-matched scan TF')
        values=np.asarray(scan.ranges)
        angles=scan.angle_min+np.arange(len(values))*scan.angle_increment
        good=np.isfinite(values)&(values>scan.range_min)&(values<scan.range_max-.05)
        xyz=np.column_stack([values[good]*np.cos(angles[good]),values[good]*np.sin(angles[good]),np.zeros(good.sum())])
        tf=matrix(transform)
        return (xyz@tf[:3,:3].T+tf[:3,3])[:,:2]

    def refresh_boundary_observations(self):
        try:
            points = self.scan_points()
        except ValueError:
            points = np.empty((0, 2))
        self.grid.supplement_scan(points)

    def associate_start_wall(self):
        self.initial_wall = self.grid.nearest_right_wall(np.asarray(self.start_pose[:2]), self.start_pose[2])
        wall, self.heading = self.initial_wall
        self.get_logger().info(f'START RIGHT WALL {wall.first.tolist()}..{wall.second.tolist()} yaw={self.heading:.3f}')

    def uncertain(self, error):
        self.geometry_ready = False
        self.phase = 'waiting_geometry'
        self.message = str(error)

    def tick(self):
        now = ros_seconds(self)
        clock=self.get_clock().now().nanoseconds/1e9
        if self.last_tick is not None and clock<self.last_tick-.5 and self.active:
            self.fail('Simulation clock reset: use full test reset before a new lap.')
        self.tick_dt=max(0.,clock-self.last_tick) if self.last_tick is not None else 0.
        self.last_tick=clock
        if self.ready_query is not None and self.ready_query.done():
            try:
                self.nav_active = self.ready_query.result().current_state.id == 3
            except Exception:
                self.nav_active = False
            self.ready_query = None
        if now >= self.next_query and self.ready_query is None and self.lifecycle.service_is_ready():
            self.ready_query = self.lifecycle.call_async(GetState.Request()); self.next_query = now+1.
        if self.phase == 'idle' and self.get_parameter('autostart').value and self.ready():
            self.start(Trigger.Request(), Trigger.Response())
        try:
            if not self.hold_for_controller_time():
                self.step()
        except (TransformException, ValueError) as error:
            if self.active:
                self.uncertain(error)
        self.publish()

    def on_controller_timing(self, message):
        if self.active and (self.goal is not None or getattr(self, 'direct_future', None)
                            or getattr(self, 'direct_result', None)):
            self.controller_timing = message.data
            if not message.data and self.phase == 'timing_hold':
                self.phase = 'running'
                self.message = '控制器时间已恢复，继续跟踪原目标'

    def fresh_navigation_position(self):
        now = self.get_clock().now()
        tolerance = self.get_parameter('tracking_tf_tolerance').value
        odom = self.tf.lookup_transform('odom', 'base_link', Time())
        world = self.tf.lookup_transform('map', 'odom', Time())
        stamp = Time.from_msg(odom.header.stamp)
        for frame, measured, lead in (
                ('odom', stamp, 0.),
                ('map', Time.from_msg(world.header.stamp), self.get_parameter('tracking_stamp_lead').value)):
            age = (now - measured).nanoseconds / 1e9 + lead
            if not measured.nanoseconds or abs(age) > tolerance:
                raise ValueError(f'{frame} TF 源数据时间差 {age:.3f} s')
        pose = self.tf.lookup_transform('map', 'base_link', stamp).transform.translation
        return np.array([pose.x, pose.y])

    def hold_for_controller_time(self):
        if not self.active or not self.controller_timing:
            return False
        self.phase = 'timing_hold'
        self.message = '时间异常，停车并保留原目标；' + self.controller_timing
        # Keep the original action running at zero speed. If it terminates for
        # another reason while held, never advance the route using stale TF.
        for send, result in ((self.sending, self.result),
                             (getattr(self, 'direct_future', None), getattr(self, 'direct_result', None))):
            if send is not None and send.done():
                handle = send.result()
                if handle is None or not handle.accepted:
                    self.fail(self.message)
                    return True
                # Let the normal action handshake finish without evaluating a station or a goal.
                if send is self.sending:
                    self.sending, self.nav_handle = None, handle
                    self.result = result = handle.get_result_async()
                else:
                    self.direct_future, self.direct_handle = None, handle
                    self.direct_result = result = handle.get_result_async()
            if result is not None and result.done():
                try:
                    position = self.fresh_navigation_position()
                except (TransformException, ValueError) as error:
                    self.message += f'；等待定位恢复：{error}'
                    return True
                self.controller_timing = ''
                self.phase = 'running'
                outcome = result.result()
                if outcome is None or outcome.status != 4:
                    return False  # Process the actual Nav2 result in step().
                outer = result is self.result
                target = [self.goal['x'], self.goal['y']] if outer else self.direct_target
                if np.linalg.norm(position - target) <= self.get_parameter('arrival_xy_tolerance').value:
                    return False  # Consume the original success exactly once.
                if outer:
                    self.result = self.nav_handle = None
                    if self.endpoint_invalid(target):
                        self.reselect_outer_goal('时间恢复后原终点已禁行')
                    else:
                        self.navigate(target, self.goal['yaw'], self.goal['kind'])
                else:
                    self.direct_result = self.direct_handle = None
                    self.direct_goal(target, self.direct_yaw)
                return True
        return True

    def return_due(self):
        return len(self.corners) == len(self.route['transitions'])

    def step(self):
        if not self.active:
            return
        if self.sending is not None and self.sending.done():
            self.nav_handle = self.sending.result(); self.sending = None
            if self.nav_handle is None or not self.nav_handle.accepted:
                self.reselect_outer_goal('Nav2 拒收导航目标'); return
            self.result = self.nav_handle.get_result_async()
        if self.traffic.get('stop_required', True):
            self.phase = 'traffic_hold'
            self.message = '交通停车，保留语义目标'
            return
        if self.result is not None and self.result.done():
            outcome = self.result.result()
            self.result = self.nav_handle = None
            if self.canceling_invalid_goal or (outcome is not None and outcome.status == 6):
                self.reselect_outer_goal(f'Nav2 动作结束，状态 {getattr(outcome, "status", None)}'); return
            if outcome is None or outcome.status != 4:
                self.fail(f"Nav2 未能到达 {self.goal['kind']} 目标，动作状态 {getattr(outcome, 'status', None)}")
                return
            goal = self.goal
            self.goal = None
            self.finish_semantic_goal(goal)
            if not self.active:
                return
        if self.sending is not None or self.result is not None:
            if self.nav_handle is not None and self.endpoint_invalid([self.goal['x'], self.goal['y']]):
                if not self.canceling_invalid_goal:
                    self.nav_handle.cancel_goal_async()
                    self.canceling_invalid_goal = True
            if self.canceling_invalid_goal:
                self.message = '终点已失效，等待旧导航动作结束后重选'
                return
            self.phase = 'running'
            self.message = 'Nav2 正在前往当前语义目标'
            return
        if not self.ready():
            raise ValueError('Waiting for map and navigation readiness')
        if self.return_due():
            target = self.start_pose[:2] if self.return_tree else self.nearby_destination(self.start_pose[:2])
            if target is None:
                raise ValueError('等待起点附近出现可通行的替代目标')
            self.navigate(target, self.start_pose[2], 'return')
            return
        if self.navigate_mapped_corner():
            return
        position, _ = self.pose()
        self.refresh_boundary_observations()
        initial_wall = None
        if self.trust_start and not self.corners:
            if self.initial_wall is None:
                self.associate_start_wall()
            initial_wall = self.initial_wall
        geometry = self.grid.boundary(position, self.heading,
            self.get_parameter('preferred_wall_clearance').value, abs(self.navigation_outline[:, 1]).max(),
            self.center_costmap, goal_radius=self.navigation_clearance, excluded=self.rejected_goals,
            initial_wall=initial_wall)
        self.heading = geometry['heading']
        self.navigate(geometry['target'], geometry['yaw'], geometry['kind'])


def main():
    from .common import spin
    spin(TopologicalMission)
