"""One map/TF-driven topology task node. No simulator or course geometry inputs."""
import json
import math
from pathlib import Path
import time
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
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String, UInt8
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException
from visualization_msgs.msg import Marker, MarkerArray
from .common import latched, publish_json, matrix
from .topology_geometry import ObservedGrid, yaw, angle_difference
from .footprint import projected_footprint, swept_free
from ament_index_python.packages import get_package_share_directory


class TopologicalMission(Node):
    def __init__(self):
        super().__init__('topological_mission')
        self.declare_parameter('route_file', '')
        for key, value in dict(preferred_wall_clearance=.38, footprint_clearance=.19,
                               lookahead=.95, min_lookahead=.45, goal_update_distance=.12,
                               geometry_timeout=35., observe_delay=1.5,
                               recovery_attempts=2, autostart=False, behavior_tree='').items():
            self.declare_parameter(key, value)
        self.route = yaml.safe_load(Path(self.get_parameter('route_file').value).read_text())
        if self.route.get('boundary_side') != 'right' or not self.route.get('transitions') or any(
                item.get('exit') != 'left' or item.get('detect') != 'boundary_corner'
                for item in self.route['transitions']):
            raise ValueError('Supported topology is an ordered left-turn outer cycle with right boundary')
        if any(key in self.route for key in ['width', 'height', 'waypoints', 'coordinates']):
            raise ValueError('A topology route cannot contain surveyed metric geometry')
        self.tf = Buffer(); self.listener = TransformListener(self.tf, self)
        self.grid = None; self.map_received = 0.; self.traffic = {}; self.recent_scan = None
        self.last_tick = None;self.tick_dt = 0.
        self.phase = 'idle'; self.message = '等待开始绕圈'; self.run_id = ''
        self.start_pose = None; self.heading = None; self.corners = []; self.goal_count = 0
        self.start_structure = None;self.return_structure_match = None
        self.goal = None; self.sending = None; self.nav_handle = None; self.result = None
        self.geometry_since = None; self.active = False
        self.footprint = projected_footprint(get_package_share_directory('tony_slam'))
        self.raw_scan = None; self.geometry_ready = False; self.effective_lookahead = .95
        self.raw_queue=deque(maxlen=8); self.filtered_queue=deque(maxlen=8)
        self.recovery = None; self.recovery_count = 0; self.recovery_wait_until = 0.
        self.recovery_history = []; self.goal_updates = 0
        self.control_pub = self.create_publisher(UInt8, '/mission/control', 1)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_update', 1)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.lifecycle = self.create_client(GetState, '/bt_navigator/get_state')
        self.ready_query = None; self.nav_active = False; self.next_query = 0.
        self.state_pub = self.create_publisher(String, '/mission/state', latched())
        self.markers_pub = self.create_publisher(MarkerArray, '/mission/markers', latched())
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched())
        self.create_subscription(LaserScan, '/scan_slam', lambda message:self.on_scan(message,False), qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', lambda message:self.on_scan(message,True), qos_profile_sensor_data)
        self.create_subscription(String, '/mission/bt_event', self.on_bt_event, 20)
        self.create_subscription(String, '/traffic/state', self.on_traffic, latched())
        self.create_service(Trigger, '/mission/start', self.start)
        self.create_service(Trigger, '/mission/cancel', self.cancel)
        self.create_timer(.25, self.tick)

    def on_map(self, message):
        origin = message.info.origin
        self.grid = ObservedGrid(np.asarray(message.data).reshape(message.info.height, message.info.width),
                                 message.info.resolution, [origin.position.x, origin.position.y], yaw(origin.orientation))
        self.map_received = time.monotonic()

    def on_traffic(self, message):
        try:
            self.traffic = json.loads(message.data)
        except ValueError:
            pass

    def on_scan(self, message, raw):
        if raw:
            self.raw_scan=message; self.raw_queue.append(message)
        else:
            self.recent_scan=message; self.filtered_queue.append(message)

    def pose(self):
        transform = self.tf.lookup_transform('map', 'base_link', Time()).transform
        return np.array([transform.translation.x, transform.translation.y]), yaw(transform.rotation)

    def ready(self):
        return self.grid is not None and time.monotonic()-self.map_received < 5 and self.nav_active and self.nav.server_is_ready() and not self.traffic.get('vision_fault', True) and not self.traffic.get('scan_fault', True)

    def start(self, request, response):
        if self.phase != 'idle':
            response.message = '请先复位整个测试，再开始新的一圈。'
        elif not self.ready():
            response.message = '等待地图、TF、传感器和 Nav2 就绪。'
        else:
            try:
                position, angle = self.pose()
                self.start_pose = [*position.tolist(), angle]
                points=self.grid.map_occupied
                self.start_structure=points[np.linalg.norm(points-position,axis=1)<1.8].copy()
                if len(self.start_structure)<10:
                    raise ValueError('Waiting for an observed start structure')
                self.heading = angle; self.run_id = uuid.uuid4().hex[:8]
                self.active = True; self.phase = 'running'; self.message = '沿已观测外边界推进'
                self.geometry_since = None; response.success = True
                response.message = 'Topological lap started from the observed pose.'
                self.get_logger().info('MISSION START '+json.dumps(self.start_pose))
            except (TransformException,ValueError) as error:
                response.message = str(error)
        return response

    def cancel_owned_goal(self):
        self.control_pub.publish(UInt8(data=0))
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

    def publish(self):
        try:
            p, a = self.pose(); current = [*p.tolist(), a]
        except TransformException:
            current = None
        publish_json(self.state_pub, dict(phase=self.phase, active=self.active, ready=self.ready(),
            run_id=self.run_id, corners_completed=len(self.corners),
            expected_corners=len(self.route['transitions']), learned_nodes=self.corners,
            start=self.start_pose, pose=current, goal=self.goal, goal_count=self.goal_count,
            return_structure_match=self.return_structure_match,
            goal_updates=self.goal_updates, effective_lookahead=self.effective_lookahead,
            geometry_ready=self.geometry_ready, recovery=self.recovery,
            recovery_count=self.recovery_count, recovery_history=self.recovery_history,
            message=self.message))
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
        for index,p in enumerate(positions[:len(self.corners)+1]):
            marker=Marker();marker.header.frame_id='map';marker.ns='topology_label';marker.id=index
            marker.type=Marker.TEXT_VIEW_FACING;marker.action=Marker.ADD
            marker.pose.position.x=float(p[0]);marker.pose.position.y=float(p[1]);marker.pose.position.z=.22
            marker.pose.orientation.w=1.;marker.scale.z=.16
            marker.color.r=marker.color.g=marker.color.b=marker.color.a=1.
            marker.text='START' if index==0 else self.corners[index-1]['id']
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

    def navigate(self, target, angle, kind):
        if self.goal is not None and self.goal['kind']==kind and np.linalg.norm(
                target-np.array([self.goal['x'],self.goal['y']])) < self.get_parameter('goal_update_distance').value and abs(
                angle_difference(angle,self.goal['yaw']))<.12:
            return
        self.goal = dict(x=float(target[0]), y=float(target[1]), yaw=float(angle), kind=kind)
        self.goal_updates += 1
        self.goal_pub.publish(self.goal_pose())
        if self.sending is None and self.result is None:
            request = NavigateToPose.Goal(); request.pose = self.goal_pose()
            request.behavior_tree = self.get_parameter('behavior_tree').value
            self.sending = self.nav.send_goal_async(request)
            self.goal_count += 1
        self.get_logger().info('ROLLING GOAL '+json.dumps(dict(index=self.goal_updates, corners=len(self.corners), **self.goal)))

    def on_bt_event(self, message):
        mode, event = message.data.split(':',1)
        if not self.active or mode=='wait':
            return
        self.recovery_history.append(dict(mode=mode,event=event,
            stamp=self.get_clock().now().nanoseconds/1e9))
        self.recovery_history=self.recovery_history[-80:]
        if mode in ('observe','backup') and event in ('success','failure'):
            self.recovery = 'after_'+mode
            self.recovery_wait_until = self.get_clock().now().nanoseconds/1e9+1.
        if mode=='navigate' and event=='failure' and self.geometry_ready:
            self.fail('Nav2 planning/control failed after bounded recovery')

    def scan_points(self, scan):
        if scan is None:
            raise ValueError('Waiting for current laser scan')
        age=(self.get_clock().now()-Time.from_msg(scan.header.stamp)).nanoseconds/1e9
        if not 0 <= age < .8:
            raise ValueError('Laser scan is stale')
        # Latest sensor timestamps can lead the EKF TF by a few milliseconds.
        # Select a still-fresh earlier acquisition, never substitute latest TF
        # for the scan's acquisition time or classify it as geometry failure.
        pool=self.raw_queue if scan is self.raw_scan else self.filtered_queue
        transform=None
        for candidate in reversed(pool):
            age=(self.get_clock().now()-Time.from_msg(candidate.header.stamp)).nanoseconds/1e9
            if not 0 <= age < .8:
                continue
            try:
                transform=self.tf.lookup_transform_full('map',Time(),candidate.header.frame_id,
                    Time.from_msg(candidate.header.stamp),'odom')
                scan=candidate; break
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

    def uncertain(self, error):
        self.geometry_ready=False; self.message=str(error); self.phase='waiting_geometry'
        now=self.get_clock().now().nanoseconds/1e9
        if self.geometry_since is None:
            self.geometry_since=now
        if now-self.geometry_since > self.get_parameter('geometry_timeout').value:
            self.fail('Geometry remained uncertain after bounded observation: '+str(error)); return
        flags=16  # A fresh wait permission; no motion without a checked sweep.
        try:
            if not self.ready():
                self.control_pub.publish(UInt8(data=flags)); return
            self.scan_points(self.recent_scan)  # observation needs healthy filtered sensing too
            p,a=self.pose(); points=self.scan_points(self.raw_scan)
            if self.goal is None and self.sending is None and self.result is None:
                # Start the same BT even if the first boundary is uncertain.
                # Its navigation branch remains disabled; this anchor does not
                # command motion into unknown space.
                self.navigate(p,a,'observe')
            if now-self.geometry_since >= self.get_parameter('observe_delay').value and now>=self.recovery_wait_until:
                if self.recovery in (None,'after_backup') and self.recovery_count<self.get_parameter('recovery_attempts').value:
                    if all(swept_free(self.grid,self.footprint,p,a,points,turn=t) for t in [-.35,.35]):
                        self.recovery='observe'; self.recovery_count+=1
                elif self.recovery=='after_observe':
                    if swept_free(self.grid,self.footprint,p,a,points,travel=-.12):
                        self.recovery='backup'
                # Recheck current observations throughout each action. Native
                # behaviors additionally check their costmap at every cycle.
                if self.recovery=='observe' and all(swept_free(self.grid,self.footprint,p,a,points,turn=t) for t in [-.35,.35]):
                    flags|=2
                elif self.recovery=='backup' and swept_free(self.grid,self.footprint,p,a,points,travel=-.12):
                    flags|=4
        except (TransformException,ValueError):
            pass
        self.control_pub.publish(UInt8(data=flags))

    def tick(self):
        now = time.monotonic()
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
            self.step()
        except (TransformException, ValueError) as error:
            if self.active:
                self.uncertain(error)
        self.publish()

    def step(self):
        if not self.active:
            return
        if self.sending is not None and self.sending.done():
            self.nav_handle = self.sending.result(); self.sending = None
            if self.nav_handle is None or not self.nav_handle.accepted:
                self.fail('Navigation goal was rejected'); return
            self.result = self.nav_handle.get_result_async()
        if self.result is not None and self.result.done():
            outcome = self.result.result()
            self.result = self.nav_handle = None
            if outcome is None or outcome.status != 4:
                self.fail('Navigation interrupted or failed; topology was not advanced.'); return
            position, angle = self.pose()
            if self.goal['kind'] == 'return':
                distances,_=cKDTree(self.grid.map_occupied).query(self.start_structure)
                self.return_structure_match=float(np.mean(distances<.18))
                if self.return_structure_match<.6:
                    self.fail('Start pose reached, but original local structure is not sufficiently associated.');return
                self.active = False; self.phase = 'done'; self.message = '已按拓扑完成外圈并返回本次观测起点。'
                self.control_pub.publish(UInt8(data=0))
                self.get_logger().info('MISSION COMPLETE '+str(position.tolist())); return
            else:
                self.fail('Continuous navigation ended before the terminal goal'); return
        if self.traffic.get('stop_required', True):
            self.phase = 'traffic_hold'; self.message = '交通或传感器停车：保留当前目标与拓扑进度'
            if self.geometry_since is not None:self.geometry_since+=self.tick_dt
            self.control_pub.publish(UInt8(data=0))
            if self.goal is not None:
                self.goal_pub.publish(self.goal_pose())
            return
        if not self.ready():
            raise ValueError('Waiting for fresh map and navigation readiness')
        position, angle = self.pose()
        self.grid.supplement_scan(self.scan_points(self.recent_scan))
        points=self.scan_points(self.raw_scan)
        # A corner is a measured structure, not another public action. Keep its
        # pose until the heading transition is observed, then roll onto its exit.
        if self.goal is not None and self.goal['kind']=='corner':
            distance=np.linalg.norm(position-np.array([self.goal['x'],self.goal['y']]))
            if distance<.16 and abs(angle_difference(angle,self.goal['yaw']))<.30:
                identity=self.route['transitions'][len(self.corners)]['id']
                self.heading=self.goal['yaw']
                self.corners.append(dict(id=identity,pose=[*position.tolist(),angle]))
                self.get_logger().info('CONFIRMED '+identity+' '+str(position.tolist()))
                self.goal=None
            else:
                self.allow_navigation(); return
        if self.goal is not None and self.goal['kind']=='return':
            self.allow_navigation(); return
        if len(self.corners) == len(self.route['transitions']):
            target = np.array(self.start_pose[:2])
            if np.linalg.norm(target-position) <= self.get_parameter('lookahead').value+.35 and self.grid.reachable_straight(
                    position, target, self.get_parameter('footprint_clearance').value):
                self.navigate(target, self.start_pose[2], 'return'); self.allow_navigation(); return
        # Bound the rolling horizon by actually observed forward obstacles.
        forward=np.array([math.cos(self.heading),math.sin(self.heading)])
        relative=points-position
        ahead=relative@forward
        lateral=np.abs(relative@np.array([-forward[1],forward[0]]))
        candidates=ahead[(ahead>0)&(lateral<.23)]
        obstacle_distance=float(candidates.min()) if len(candidates) else self.get_parameter('lookahead').value+1.
        self.effective_lookahead=float(np.clip(obstacle_distance-.35,
            self.get_parameter('min_lookahead').value,self.get_parameter('lookahead').value))
        geometry = self.grid.boundary(position, self.heading,
            self.get_parameter('preferred_wall_clearance').value,
            self.get_parameter('footprint_clearance').value, self.effective_lookahead)
        if geometry['kind'] == 'corner' and len(self.corners) >= len(self.route['transitions']):
            raise ValueError('Start not recognized before an unexpected additional corner')
        self.heading = geometry['heading']
        self.phase = 'running'; self.message = '目标来自当前已观测地图'
        self.navigate(geometry['target'], geometry['yaw'], geometry['kind'])
        self.allow_navigation()

    def allow_navigation(self):
        self.geometry_ready=True; self.geometry_since=None; self.recovery=None; self.recovery_count=0
        self.phase='running'; self.message='连续更新已观测前视目标；Nav2 RPP 跟踪'
        self.control_pub.publish(UInt8(data=1 | (8 if self.goal['kind']=='return' else 0)))
        # Repeated stamps also give a resumed native BT the most recent target.
        self.goal_pub.publish(self.goal_pose())


def main():
    from .common import spin
    spin(TopologicalMission)
