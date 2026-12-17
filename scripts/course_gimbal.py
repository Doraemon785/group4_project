#!/usr/bin/env python3
"""Track the pickup tag with the movable camera and publish stamped odom poses."""
import json
import math
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import yaml
from scipy.spatial import ConvexHull
from tony_slam_arm.finger_vision import (FINGER_LINKS, finger_surfaces, fingertip_edges,
                                        match_finger, project, trained_finger_edges)
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.task import Future
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from tf2_ros import Buffer, TransformException, TransformListener

from tony_slam_arm.field_targets import bowl_geometry, detect_pickup_tag, marker_pose
from tony_slam_traffic.common import ros_seconds, latched, matrix, publish_json, spin, stamp_seconds

JOINTS = ('pan_tilt_yaw_joint', 'pan_tilt_pitch_joint')
TCP = 'px100/ee_gripper_link'


class CourseGimbal(Node):
    def __init__(self):
        super().__init__('course_gimbal')
        self.real = self.declare_parameter('real', False).value
        self.surveyed_field = self.declare_parameter('surveyed_field', self.real).value
        self.motion = self.declare_parameter('enable_motion', True).value
        self.last_real_command = None
        self.tag_overlay = None
        cv2.setNumThreads(1)
        share = Path(get_package_share_directory('tony_slam'))
        task = yaml.safe_load((share / 'config/field_task.yaml').read_text())
        self.cfg, self.marker = task['gimbal'], task['marker']
        self.finger_model = None
        if self.real:
            model_path = share/'config/field/finger_rgbd_rtrees.xml.gz'
            if model_path.is_file():
                self.finger_model = cv2.ml.RTrees_load(str(model_path))
                self.get_logger().info('Trained RGB-D finger segmentation model loaded')
        self.bridge = CvBridge()
        self.surfaces = finger_surfaces(share)
        self.hulls = []
        for surface in self.surfaces:
            distal = surface[surface[:, 0] >= 0.]
            self.hulls.append(distal[ConvexHull(distal).vertices])
        self.overlay = self.create_publisher(Image, '/course/grasp/image', qos_profile_sensor_data)
        self.grasp_obs = self.create_publisher(String, '/course/grasp_observation', 5)
        self.inspect = False
        self.metrics = {}
        self.drawn = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.info = None
        self.images = deque(maxlen=8)
        self.depths = deque(maxlen=8)
        self.samples = deque(maxlen=3)
        self.detector = cv2.aruco.DetectorParameters_create()
        self.detector.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector.cornerRefinementWinSize = 2
        self.angles = self.velocities = self.command = None
        self.joint_time = self.mission_time = 0.
        self.bowl_geometry = task['bowl']
        self.find_square = False
        self.scan_station = None
        self.scan_disabled = self.surveyed_field
        self.pickup_detect_after = None if self.surveyed_field else -1.
        self.scan_started = None
        self.square_visible = False
        self.square_hint = None
        self.place = False
        self.bowl_observation = None
        self.bowl_hint = None
        self.pick_hint = None
        self.live_pick_tag = None
        self.live_pickup = False
        self.live_pick_stamp = None
        self.aim_stamp = None
        self.track = False
        self.inserting_or_lifting = False
        self.image_goal = None
        self.last_image_stamp = None
        self.detections = {}
        controller = '/px100/gimbal_controller'
        if self.real:
            from pan_tilt_msgs.msg import PanTiltCmdDeg
            self.command_type = PanTiltCmdDeg
            self.commands = self.create_publisher(PanTiltCmdDeg, '/pan_tilt_cmd_deg', 1)
        else:
            self.commands = self.create_publisher(JointTrajectory, controller+'/joint_trajectory', 1)
            self.home_action = ActionClient(self, FollowJointTrajectory, controller+'/follow_joint_trajectory')
        self.saved_view = None
        self.last_pick_view = None
        self.pick_focus_odom = None
        self.pick_square = None
        self.home_requested = False
        self.pick_tag_map = None
        self.pick_tag_odom = None
        self.pick_tag_map_stamp = None
        self.pick_epoch = None
        self.pick_since = 0.
        self.pick_reacquire = False
        self.pick_corner_search = False
        self.pick_search_pitch = None
        self.arm_phase = None
        self.station_goal = None
        self.insertion_view = False
        self.homing = False
        pointing_group = MutuallyExclusiveCallbackGroup()
        self.create_service(Trigger, "/course/gimbal/hold_view", self.hold_view, callback_group=pointing_group)
        self.create_service(Trigger, "/course/gimbal/park_pick", self.park_pick, callback_group=pointing_group)
        self.create_service(Trigger, "/course/gimbal/look_up", self.look_up, callback_group=pointing_group)
        self.create_service(Trigger, "/course/gimbal/restore_view", self.restore_view, callback_group=pointing_group)
        self.create_service(Trigger, "/course/gimbal/observe_insert", self.observe_insert, callback_group=pointing_group)
        self.create_service(Trigger, "/course/gimbal/observe_place", self.observe_place, callback_group=pointing_group)
        self.create_service(Trigger, '/course/gimbal/home', self.home,
                            callback_group=pointing_group)
        self.status = self.create_publisher(String, '/course/gimbal_state', latched())
        self.observations = self.create_publisher(String, '/course/tag_observation', 5)
        self.create_subscription(CameraInfo, '/dock_camera/camera_info',
                                 lambda msg: setattr(self, 'info', msg), qos_profile_sensor_data)
        self.create_subscription(Image, '/dock_camera/image_raw', self.images.append, qos_profile_sensor_data)
        self.create_subscription(Image, '/dock_camera/depth/image_raw', self.depths.append, qos_profile_sensor_data)
        self.create_subscription(JointState, '/robot_joint_states', self.joints, qos_profile_sensor_data)
        self.create_subscription(String, '/course/state', self.mission, latched())
        self.create_timer(.05, self.update)

    def trajectory(self, angles, duration):
        point = JointTrajectoryPoint(positions=list(map(float, angles)),
                                     time_from_start=Duration(seconds=duration).to_msg())
        return JointTrajectory(joint_names=list(JOINTS), points=[point])

    def bounded_view(self, target):
        limit = self.cfg['angle_limit']
        return np.clip(target, (-limit, 0. if getattr(self, 'real', False) else -limit), (limit, limit))

    def aim_real(self, target):
        yaw, pitch = map(math.degrees, target)
        yaw, pitch = float(np.clip(yaw, -60., 60.)), float(np.clip(pitch, 0., 60.))
        speed = max(1, min(30, round(math.degrees(self.cfg['rate_limit']))))
        self.commands.publish(self.command_type(yaw=yaw, pitch=pitch, speed=speed))
        self.get_logger().info(
            f'GIMBAL_COMMAND source={getattr(self, "aim_source", "preset")} '
            f'yaw={yaw:.2f} pitch={pitch:.2f}')

    async def home_real(self, response, target=(0., 0.)):
        if not self.motion or self.angles is None or not self.commands.get_subscription_count():
            response.message = '真机云台控制不可用'
            return response
        self.homing = True
        result = Future()
        started = ros_seconds(self)

        attempt = 1
        travel_time = 1. + float(np.max(np.abs(self.angles - target))) / self.cfg['rate_limit']

        def observe_home():
            nonlocal attempt, started
            if result.done():
                return
            now = ros_seconds(self)
            if self.joint_time >= started and now - self.joint_time < .5 and np.max(np.abs(self.angles - target)) < math.radians(1):
                result.set_result(True)
            elif now - started > travel_time:
                yaw, pitch = np.degrees(self.angles)
                self.get_logger().warning(
                    f'Home attempt {attempt}: yaw={yaw:.2f}°, pitch={pitch:.2f}°, '
                    f'feedback age={now-self.joint_time:.3f}s')
                if attempt == 1 and self.commands.get_subscription_count():
                    attempt += 1
                    started = now
                    self.aim_real(target)
                else:
                    result.set_result(False)

        self.aim_real(target)
        timer = self.create_timer(.05, observe_home)
        try:
            response.success = await result
            response.message = '云台到达指定角度' if response.success else '未确认云台到位'
            return response
        finally:
            self.destroy_timer(timer)
            self.homing = False
            self.last_real_command = None

    def hold_view(self, request, response):
        """Latch actual pan/tilt, leaving frame processing active during manipulation."""
        if (self.angles is None or not np.isfinite(self.angles).all()
                or not 0. <= ros_seconds(self) - self.joint_time < .5):
            response.message = '缺少新鲜的云台角度反馈，无法保持观察位'
            return response
        self.insertion_view = self.pick_reacquire = False
        self.station_goal = self.angles.copy()
        self.command = self.station_goal.copy()
        self.last_real_command = None
        self.scan_started = None
        response.success = True
        yaw, pitch = np.degrees(self.station_goal)
        response.message = f'保持观察位 yaw={yaw:.2f}° pitch={pitch:.2f}°'
        self.get_logger().info(response.message)
        return response

    async def park_pick(self, request, response):
        if self.angles is None or ros_seconds(self) - self.joint_time >= .5:
            response.message = '无法保存取物时的云台角度'
            return response
        # A retry may start while the camera is still parked looking up.
        # Preserve the real observing angle instead of saving the parked angle.
        if self.saved_view is None:
            if self.last_pick_view is not None:
                self.saved_view = self.last_pick_view.copy()
            elif abs(self.angles[1] + self.cfg['angle_limit']) > math.radians(1):
                self.saved_view = self.angles.copy()
            else:
                self.saved_view = np.array([0., self.cfg['search_pitch']])
        return await self.look_up(request, response)

    async def look_up(self, request, response):
        self.insertion_view = False
        # Keep the existing manipulation service handshake. On real hardware
        # the clearance pose is now level rather than looking up.
        return await self.point_to(np.array([0., 0. if self.real else -self.cfg['angle_limit']]), response)

    async def restore_view(self, request, response):
        if self.saved_view is None:
            response.message = '本次取物观察角未记录'
            return response
        target = self.saved_view
        if self.angles is not None:
            projected = CourseGimbal.pickup_focus_direction(self)
            if projected is not None:
                target = np.clip(projected, -self.cfg['angle_limit'], self.cfg['angle_limit'])
        target = CourseGimbal.bounded_view(self, target)
        if getattr(self, 'real', False):
            target = CourseGimbal.pickup_down_view(self, target)
        result = await self.point_to(target, response)
        if result.success and self.live_pickup:
            self.last_pick_view = target.copy()
            self.station_goal = None  # Hand pointing control back to live vision.
            self.command = self.angles.copy()
            self.pick_since = ros_seconds(self)  # Ignore frames captured during the return slew.
            self.pick_reacquire = True
            self.pick_search_pitch = float(self.angles[1])
            self.scan_started = None
        return result

    def pickup_down_view(self, target):
        target = np.array(target, dtype=float, copy=True)
        target[1] = max(target[1], self.cfg['search_pitch'])
        return CourseGimbal.bounded_view(self, target)

    async def observe_insert(self, request, response):
        if self.angles is None:
            response.message = '未收到云台角度，不能下看前插'
            return response
        tag = getattr(self, 'pick_tag_odom', None)
        target = self.aim_at_odom(tag, wide_angle=True) if tag is not None else None
        target = CourseGimbal.pickup_down_view(self, self.angles if target is None else target)
        result = await self.point_to(target, response)
        if result.success:
            self.insertion_view = True
            self.station_goal = None
            self.command = target.copy()
        return result

    async def observe_place(self, request, response):
        if self.angles is None:
            response.message = '未收到云台反馈'
            return response
        hint = self.bowl_hint
        target = self.aim_at_odom(np.asarray(hint), wide_angle=True) if hint is not None else None
        target = CourseGimbal.pickup_down_view(self, self.angles if target is None else target)
        result = await self.point_to(target, response)
        if result.success:
            self.station_goal = None  # Hand pointing back to the live bowl tracker.
            self.command = target.copy()
        return result

    async def home(self, request, response):
        self.insertion_view = False
        result = await self.point_to(np.zeros(2), response)
        if result.success:
            self.saved_view = self.last_pick_view = None
        return result

    async def point_to(self, target, response):
        target = self.station_goal = CourseGimbal.bounded_view(self, target)
        self.aim_source = 'preset'
        if self.real:
            return await self.home_real(response, target)
        if self.angles is None or not self.home_action.server_is_ready():
            response.message = 'Gimbal controller unavailable'
            return response
        self.homing = True
        try:
            # Motion duration follows the axis speed. Completion comes from JTC.
            duration = max(.001, float(np.max(np.abs(self.angles - target))) / self.cfg['rate_limit'])
            goal = FollowJointTrajectory.Goal(trajectory=self.trajectory(target, duration))
            handle = await self.home_action.send_goal_async(goal)
            if handle.accepted:
                result = await handle.get_result_async()
                response.success = result.status == 4 and result.result.error_code == 0
                response.message = result.result.error_string
            else:
                response.message = 'Gimbal home trajectory rejected'
            self.command = self.angles.copy()
            return response
        finally:
            self.homing = False

    def mission(self, msg):
        state = json.loads(msg.data)
        self.course_stage = state.get('stage')
        self.scan_disabled = bool(state.get('gimbal_scan_disabled', getattr(self, 'scan_disabled', False)))
        self.pickup_detect_after = state.get('pickup_detect_after', -1.)
        if state.get('stage') not in ('settle', 'retry_pick', 'manipulate'):
            self.station_goal = None
        self.find_square = bool(state.get('gimbal_find_square'))
        station = state.get('gimbal_scan_station')
        if station != self.scan_station:
            self.scan_started = None
        self.scan_station = station
        self.square_hint = state.get('gimbal_square')
        self.square_visible = bool(state.get('gimbal_square_visible'))
        place = bool(state.get('gimbal_place'))
        if place != getattr(self, 'place', False):
            self.image_goal = None
            self.detections.clear()
            self.bowl_observation = None
            self.last_bowl_depth = None
            self.bowl_pixel_error = None
        self.place = place
        place_prior = place and bool(state.get('gimbal_place_prior'))
        if place_prior and not getattr(self, 'place_prior', False):
            self.image_goal = None
        self.place_prior = place_prior
        self.track = bool(state.get('gimbal_track'))
        self.pick_corner_search = bool(state.get('gimbal_pick_corner_search'))
        self.home_requested = bool(state.get('gimbal_home'))
        arm = state.get('arm') or {}
        self.bowl_hint = state.get('gimbal_bowl')
        self.live_pick_tag = state.get('gimbal_pick_tag')
        pickup = bool(state.get('gimbal_live_pickup'))
        epoch = state.get('gimbal_pick_run') if pickup else None
        if pickup != self.live_pickup or epoch != self.pick_epoch:
            self.insertion_view = False
            self.pick_focus_odom = self.last_pick_view = self.saved_view = None
            self.pick_square = None
            self.pick_tag_map = None
            self.pick_tag_odom = None
            self.pick_tag_map_stamp = None
            self.pick_since = ros_seconds(self)
            self.scan_started = None
            self.pick_reacquire = False
            self.pick_search_pitch = None
        self.pick_epoch, self.live_pickup = epoch, pickup
        self.live_pick_stamp = state.get('gimbal_pick_observation_stamp')
        station = state.get('station') or {}
        self.pick_hint = ((station.get('objects') or {}).get('workpiece')
                          if station.get('frame') == 'odom' and station.get('stage') == 'pick' else None)
        at_station = bool(state.get('gimbal_hold'))
        phase = arm.get('phase')
        self.arm_phase = phase
        self.inspect = at_station and phase in ('pregrasp', 'leveling', 'vision_align', 'vision_correct', 'base_insert')
        self.inserting_or_lifting = at_station and phase in ('grasp', 'lifting')
        self.metrics = arm.get('alignment') or {}
        self.mission_time = ros_seconds(self)

    def joints(self, msg):
        if any(name not in msg.name for name in JOINTS):
            return
        indices = [msg.name.index(name) for name in JOINTS]
        self.angles = np.asarray([msg.position[i] for i in indices])
        self.velocities = np.asarray([msg.velocity[i] for i in indices])
        self.joint_time = ros_seconds(self)

    def inspect_grasp(self, stamp, header, gray, depth, k, camera, top, rotation, quad, *, bgr=None):
        try:
            bases = [matrix(self.tf.lookup_transform('base_link', link, stamp)) for link in FINGER_LINKS]
            tcp = matrix(self.tf.lookup_transform('base_link', TCP, stamp))
        except TransformException:
            return
        fingers = [dict(link=link, transform=base.tolist(), points=(hull @ base[:3, :3].T + base[:3, 3]).tolist())
                   for link, hull, base in zip(FINGER_LINKS, self.hulls, bases)]
        center = top - rotation[:, 2] * self.marker['workpiece_height']/2
        payload = dict(stamp=stamp.nanoseconds/1e9, frame='base_link', center=center.tolist(),
                       yaw=math.atan2(rotation[1, 0], rotation[0, 0]), fingers=fingers,
                       finger_source='tf', tcp_origin=tcp[:3, 3].tolist(), tcp_axis=tcp[:3, 0].tolist())
        publish_json(self.grasp_obs, payload)
        show = bool(self.overlay.get_subscription_count())
        # Real grasp feedback must also run with no RViz image subscriber.
        measure = getattr(self, 'real', False) and self.arm_phase in (
            'pregrasp', 'vision_align', 'vision_correct', 'base_insert')
        if not (show or measure):
            return
        camera_inv = np.linalg.inv(camera)
        if show:
            display = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            cv2.polylines(display, [np.rint(quad).astype('int32')], True, (0, 255, 255), 1)
        measured_edges = None
        if measure and bgr is not None:
            args = depth, k, np.asarray(self.info.d), camera, tcp
            if self.finger_model is not None:
                measured_edges = trained_finger_edges(self.finger_model, bgr, *args)
                method = 'trained'
            if measured_edges is None:
                measured_edges = fingertip_edges(gray, *args)
                method = 'tips'
        if measured_edges is not None:
            side_axis, edges, pixels = measured_edges
            nominal = [np.asarray(finger['points']) @ side_axis for finger in fingers]
            translations = [(edge-ref)*side_axis for edge,ref in zip(edges,(nominal[0].min(),nominal[1].max()))]
        else:
            pixels, translations = [], []
            method = 'contour'
            for surface, base in zip(self.surfaces,bases):
                fit = match_finger(surface, camera_inv @ base, k, gray, depth)
                pixels.append(None if fit is None else fit[1])
                if fit is not None:
                    translations.append(camera[:3,:3] @ fit[0])
        visible = len(translations)
        if show:
            for points, side, color in zip(pixels,('L','R'),((0,255,0),(255,170,50))):
                if points is None:
                    continue
                display[points[:,1],points[:,0]] = color
                x,y = points[np.argmin(points[:,1])]
                cv2.putText(display,side,(x,y-3),cv2.FONT_HERSHEY_SIMPLEX,.45,color,1)
        if measure and visible == 2:
            measured = []
            for finger, delta in zip(fingers, translations):
                frame = np.asarray(finger['transform']).copy()
                frame[:3, 3] += delta
                measured.append(dict(link=finger['link'], transform=frame.tolist(),
                                     points=(np.asarray(finger['points']) + delta).tolist()))
            publish_json(self.grasp_obs, dict(payload, finger_source='rgbd', finger_method=method, fingers=measured,
                         tcp_origin=(tcp[:3, 3] + np.mean(translations, axis=0)).tolist()))
        if not show:
            return
        # Draw the face nearest the arm and the planned insertion direction.
        axis = rotation[:2, :2]
        index = np.argmax(np.abs(axis.T @ center[:2]))
        forward = np.r_[axis[:, index] * np.sign(axis[:, index] @ center[:2]), 0.]
        side = np.cross([0., 0., 1.], forward)
        front = top - .025 * forward
        for a, b, color in [(front-.025*side, front+.025*side, (0, 0, 255)),
                            (center-.065*forward, center, (255, 180, 0))]:
            line = np.array([a,b]) @ camera_inv[:3,:3].T + camera_inv[:3,3]
            if np.all(line[:,2] > .05):
                x, y = np.rint(project(line,k)).astype(int)
                cv2.line(display, tuple(x), tuple(y), color, 2)
        label = f'jaw pose: {method if measure and visible == 2 else "TF only"}   outlines: {visible}/2'
        if self.metrics:
            label += '  ' + '  '.join(f'{key} {1000*self.metrics[key]:.1f}' for key in
                                      ('lateral','height','upper','lower')) + ' mm'
        cv2.putText(display, label, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, .50, (50, 220, 255), 1)
        self.drawn = (header, display)

    def observe_place_bowl(self, intrinsics):
        # The fixed RGB-D supplies the station identity and last odom centre.
        # Fit that same top surface in the moving camera for image feedback.
        self.last_image_stamp = stamp_seconds(self.images[-1].header.stamp)
        if self.bowl_hint is None:
            self.image_goal = None
            return
        for depth in reversed(self.depths):
            stamp = Time.from_msg(depth.header.stamp)
            if self.last_bowl_depth is not None and stamp.nanoseconds <= self.last_bowl_depth:
                break
            try:
                base = matrix(self.tf.lookup_transform('base_link', depth.header.frame_id, stamp))
                odom = matrix(self.tf.lookup_transform('base_link', 'odom', stamp))
            except TransformException:
                continue
            self.last_bowl_depth = stamp.nanoseconds
            self.bowl_pixel_error = None
            self.image_goal = None
            d = self.bridge.imgmsg_to_cv2(depth, 'passthrough')[::3, ::3]
            if depth.encoding == '16UC1':
                d = d * .001
            v, u = np.nonzero(np.isfinite(d) & (d > .08) & (d < 2.))
            z = d[v, u]
            optical = np.column_stack(((3*u-intrinsics[0,2])*z/intrinsics[0,0],
                                       (3*v-intrinsics[1,2])*z/intrinsics[1,1], z))
            points = optical @ base[:3,:3].T + base[:3,3]
            hint = odom[:3,:3] @ self.bowl_hint + odom[:3,3]
            near = np.linalg.norm(points[:,:2] - hint[:2], axis=1) < self.bowl_geometry['diameter']
            fit = bowl_geometry(points[near], **self.bowl_geometry)
            if fit is not None and self.angles is not None:
                self.bowl_observation = dict(stamp=stamp_seconds(depth.header.stamp),
                    position=(odom[:3,:3].T @ (fit[0] - odom[:3,3])).tolist(), radius=float(fit[1]))
                center = base[:3,:3].T @ (fit[0] - base[:3,3])
                self.bowl_pixel_error = (intrinsics.diagonal()[:2] * center[:2] / center[2]).tolist()
                if getattr(self, 'place_prior', False):
                    return
                self.image_goal = self.angles + np.array([
                    -math.atan2(center[0], center[2]), math.atan2(center[1], center[2])])
            return

    def observe(self):
        if self.info is None or not self.images:
            return
        intrinsics = np.asarray(self.info.k).reshape(3, 3)
        if self.place:
            self.observe_place_bowl(intrinsics)
            return
        image = self.images[-1]
        newest = stamp_seconds(image.header.stamp)
        detect_after = getattr(self, 'pickup_detect_after', -1.)
        if detect_after is None or newest <= detect_after:
            # Keep the live preview, but don't decode or reuse a pre-stop tag.
            self.last_image_stamp = newest
            self.image_goal = self.tag_overlay = None
            self.detections.clear()
            self.samples.clear()
            return
        if newest != self.last_image_stamp:
            self.last_image_stamp = newest
            self.image_goal = None
            bgr = self.bridge.imgmsg_to_cv2(image, 'bgr8')
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            detections = detect_pickup_tag(gray, self.detector, bgr=bgr, white_plate=self.surveyed_field)
            quads, ids, _ = detections
            if self.real:
                preview = bgr.copy()
                if ids is not None:
                    cv2.aruco.drawDetectedMarkers(preview, quads, ids)
                self.tag_overlay = (image.header, preview)
            if ids is not None:
                center = intrinsics[:2, 2]
                index = min(range(len(quads)), key=lambda i: np.linalg.norm(quads[i].reshape(4, 2).mean(axis=0) - center))
                quad = quads[index].reshape(4, 2)
                u, v = quad.mean(axis=0) - [intrinsics[0, 2], intrinsics[1, 2]]
                deadband = self.cfg['deadband_pixels']
                error = np.asarray([
                    -math.atan2(u, intrinsics[0, 0]) if abs(u) > deadband else 0.,
                    math.atan2(v, intrinsics[1, 1]) if abs(v) > deadband else 0.])
                if self.angles is not None:
                    self.image_goal = self.angles + self.cfg['gain'] * error
                self.detections[newest] = (image.header, gray, ([quads[index]], ids[index:index+1], []), bgr)
            cutoff = self.get_clock().now().nanoseconds / 1e9 - self.cfg['observation_timeout']
            self.detections = {stamp: entry for stamp, entry in self.detections.items() if stamp >= cutoff}
        pairs = {stamp_seconds(depth.header.stamp): depth for depth in self.depths}
        if self.real and pairs:
            depth_stamps = list(pairs)
            for stamp in self.detections:
                nearest = min(depth_stamps, key=lambda value: abs(value - stamp))
                if abs(stamp - nearest) <= .04:
                    pairs[stamp] = pairs[nearest]
        ready = [(seconds, entry) for seconds, entry in self.detections.items() if seconds in pairs
                 and stamp_seconds(pairs[seconds].header.stamp) > detect_after and self.tf.can_transform(
                     'odom', entry[0].frame_id, Time.from_msg(entry[0].stamp))]
        if not ready:
            return
        seconds, (header, gray, detections, bgr) = ready[-1]
        self.detections = {key: entry for key, entry in self.detections.items() if key > seconds}
        depth = pairs[seconds]
        stamp = Time.from_msg(header.stamp)
        try:
            camera = matrix(self.tf.lookup_transform('base_link', header.frame_id, stamp))
            odom = matrix(self.tf.lookup_transform('odom', 'base_link', stamp))
        except TransformException:
            return
        depth_image = self.bridge.imgmsg_to_cv2(depth, 'passthrough')
        if depth.encoding == '16UC1':
            depth_image = depth_image * .001
        pose = marker_pose(gray, intrinsics, np.asarray(self.info.d), self.marker['real_black_side' if self.surveyed_field else 'black_side'],
                           camera, detections=detections, depth=depth_image)
        if pose is None:
            return
        _, top, rotation = pose
        center = odom[:3, :3] @ (top - rotation[:, 2] * self.marker['workpiece_height'] / 2) + odom[:3, 3]
        if self.inspect and (not getattr(self, 'pick_reacquire', False) or self.pick_square is None
                             or self.near_pick_square(center)):
            quad = detections[0][0].reshape(4, 2)
            self.inspect_grasp(stamp, header, gray, depth_image, intrinsics, camera, top, rotation, quad, bgr=bgr)
        axis = odom[:3, :3] @ rotation[:, 0]
        if self.samples and seconds - self.samples[-1][0] > self.cfg['observation_timeout']:
            self.samples.clear()
        self.samples.append((seconds, center, axis[:2]))
        median = np.median([sample[1] for sample in self.samples], axis=0)
        heading = np.mean([sample[2] for sample in self.samples], axis=0)
        publish_json(self.observations, dict(frame='odom', stamp=seconds,
                     observing_base=odom[:2, 3].tolist(), workpiece=dict(
                         position=median.tolist(), yaw=math.atan2(heading[1], heading[0]))))

    def remembered_direction(self):
        if self.bowl_hint is not None:
            top = np.asarray(self.bowl_hint)
        elif getattr(self, 'find_square', False) and self.square_hint is not None:
            top = np.asarray(self.square_hint)
        elif not self.place and not getattr(self, 'find_square', False) and self.samples:
            top = self.samples[-1][1] + [0., 0., self.marker['workpiece_height'] / 2]
        elif not self.place and getattr(self, 'pick_hint', None) is not None:
            top = np.asarray(self.pick_hint['position']) + [0., 0., self.marker['workpiece_height'] / 2]
        else:
            return None
        return CourseGimbal.aim_at_odom(self, top, wide_angle=getattr(self, 'place_prior', False))

    def aim_at_odom(self, top, wide_angle=False, *, source='odom'):
        try:
            frame = self.info.header.frame_id if getattr(self, 'info', None) and self.info.header.frame_id else 'camera_color_optical_frame'
            camera = matrix(self.tf.lookup_transform(frame, source, Time()))
        except TransformException:
            return None
        point = camera[:3, :3] @ top + camera[:3, 3]
        if wide_angle:
            # Undo pitch in the optical forward/down plane before solving yaw.
            # This also works when the observation is behind the raised camera.
            yaw, pitch = self.angles
            right, down, forward = point
            horizontal = forward * math.cos(pitch) - down * math.sin(pitch)
            vertical = forward * math.sin(pitch) + down * math.cos(pitch)
            pan = yaw - math.atan2(right, horizontal)
            return np.array([math.atan2(math.sin(pan), math.cos(pan)),
                             math.atan2(vertical, math.hypot(right, horizontal))])
        if point[2] <= .05:
            return None
        return self.angles + np.array([-math.atan2(point[0], point[2]), math.atan2(point[1], point[2])])

    def pickup_focus_direction(self):
        tag = getattr(self, 'pick_tag_map', None)
        if tag is not None:
            target = self.aim_at_odom(tag, wide_angle=True, source='map')
            if target is not None:
                return target
        tag = getattr(self, 'pick_tag_odom', None)
        if tag is not None:
            return self.aim_at_odom(tag, wide_angle=True)
        if self.pick_focus_odom is not None:
            return self.aim_at_odom(self.pick_focus_odom, wide_angle=True)
        return None

    def live_pickup_direction(self, now):
        timeout = self.cfg['observation_timeout']
        def fresh(stamp):
            return stamp is not None and stamp >= self.pick_since and 0. <= now - stamp <= timeout

        # RGB centering stays immediate. A valid depth tag is remembered even
        # when the station tape was not recognized.
        pixel_goal = self.image_goal if self.image_goal is not None and fresh(self.last_image_stamp) else None
        def associated(point):
            return self.pick_square is None or CourseGimbal.near_pick_square(self, point)
        hints = []
        if fresh(self.live_pick_stamp) and self.square_hint is not None and self.pick_square is None:
            self.pick_square = np.asarray(self.square_hint)
        if fresh(self.live_pick_stamp):
            if self.live_pick_tag is not None and associated(self.live_pick_tag):
                hints.append(('tag', np.asarray(self.live_pick_tag) + [0., 0., self.marker['workpiece_height'] / 2]))
            if self.bowl_hint is not None and (self.pick_square is None
                    or CourseGimbal.near_pick_square(self, self.bowl_hint)):
                hints.append(('bowl', np.asarray(self.bowl_hint)))
            if self.square_hint is not None and CourseGimbal.near_pick_square(self, self.square_hint):
                hints.append(('tape', np.asarray(self.square_hint)))
        tag_top = next((point for kind, point in hints if kind == 'tag'), None)
        tag_stamp = self.live_pick_stamp
        if self.samples and fresh(self.samples[-1][0]) and associated(self.samples[-1][1]) and (
                tag_top is None or self.samples[-1][0] >= self.live_pick_stamp):
            tag_stamp, center, _ = self.samples[-1]
            tag_top = center + np.array([0., 0., self.marker['workpiece_height'] / 2])
        if tag_top is not None:
            self.pick_tag_odom = self.pick_focus_odom = tag_top
            mapped_stamp = getattr(self, 'pick_tag_map_stamp', None)
            if mapped_stamp is None or tag_stamp > mapped_stamp:
                try:
                    map_from_odom = matrix(self.tf.lookup_transform('map', 'odom', Time()))
                    self.pick_tag_map = map_from_odom[:3, :3] @ tag_top + map_from_odom[:3, 3]
                    self.pick_tag_map_stamp = tag_stamp
                except TransformException:
                    pass
        if pixel_goal is not None:
            return 'tag', pixel_goal
        if tag_top is not None:
            hints = [('tag', tag_top)]
        if getattr(self, 'pick_tag_odom', None) is not None and (not hints or hints[0][0] != 'tag'):
            return None, None  # Reacquire the mapped tag before following a weaker detection.
        if hints:
            kind, self.pick_focus_odom = hints[0]
            angle = CourseGimbal.aim_at_odom(self, self.pick_focus_odom, wide_angle=True)
            return kind, angle if angle is not None else (
                self.last_pick_view if self.last_pick_view is not None else self.angles)
        return None, None

    def near_pick_square(self, point):
        return self.pick_square is not None and np.linalg.norm(np.asarray(point[:2]) - self.pick_square[:2]) <= .15

    def scan_direction(self, now, *, pitch=None):
        limit = self.cfg['angle_limit']
        if self.scan_started is None or now < self.scan_started[0]:
            # Start the initial search at the measured yaw.
            yaw = float(np.clip(self.angles[0], -limit, limit)) if self.scan_station == 'pick' or getattr(
                self, 'pick_reacquire', False) else 0.
            self.scan_started = (now, yaw)
        start, yaw = self.scan_started
        distance = ((now - start) * self.cfg['rate_limit'] + limit - yaw) % (4 * limit)
        yaw = abs(distance - 2 * limit) - limit
        return np.asarray([yaw, self.cfg['search_pitch'] if pitch is None else pitch])

    def update(self):
        now = ros_seconds(self)
        self.drawn = None
        self.observe()
        if self.images and self.overlay.get_subscription_count():
            if self.drawn is not None:
                header, display = self.drawn
                msg = self.bridge.cv2_to_imgmsg(display, encoding='bgr8')
                msg.header = header
                self.overlay.publish(msg)
            elif getattr(self, 'last_overlay', None) != self.last_image_stamp:
                if self.real and self.tag_overlay is not None and not self.place:
                    header, display = self.tag_overlay
                    self.overlay.publish(self.bridge.cv2_to_imgmsg(display, 'bgr8', header=header))
                else:
                    self.overlay.publish(self.images[-1])
            self.last_overlay = self.last_image_stamp
        ready = self.angles is not None and now - self.joint_time < .5
        tracking = self.track and now - self.mission_time < .6
        visible = self.image_goal is not None or (self.find_square and self.square_visible)
        live_target, live_goal = None, None
        live_pickup = getattr(self, 'live_pickup', False)
        reacquiring = live_pickup and getattr(self, 'pick_reacquire', False) and self.arm_phase == 'vision_align'
        insist_on_tag = reacquiring or getattr(self, 'pick_corner_search', False)
        if live_pickup:
            # A fixed view can still see and measure a tag without following it.
            visible = self.station_goal is not None and self.image_goal is not None
            if visible:
                live_target = 'tag'
            if tracking and ready and self.station_goal is None and not self.homing and not self.inserting_or_lifting:
                live_target, live_goal = CourseGimbal.live_pickup_direction(self, now)
                if insist_on_tag and live_target != 'tag':
                    live_target, live_goal = None, None
                visible = live_target is not None
                have_tag = getattr(self, 'pick_tag_odom', None) is not None
                allow_reproject = not insist_on_tag or (getattr(self, 'scan_disabled', False) and have_tag)
                if visible:
                    self.last_pick_view = CourseGimbal.bounded_view(self, live_goal)
                elif allow_reproject and (self.last_pick_view is not None or have_tag):
                    live_target = 'pickup_hold'
                    live_goal = CourseGimbal.pickup_focus_direction(self)
                    if live_goal is None:
                        live_goal = self.last_pick_view
                    else:
                        self.last_pick_view = CourseGimbal.bounded_view(self, live_goal)
        acquired_from_scan = live_target is not None and self.scan_started is not None
        scanning = (not getattr(self, 'scan_disabled', False)
                    and ready and tracking and not visible and not self.homing and self.station_goal is None
                    and not self.inserting_or_lifting and
                    ((live_pickup and (self.scan_station == 'pick' or reacquiring) and live_goal is None) or
                     (not live_pickup and self.scan_station == 'place' and self.square_hint is None)))
        if scanning and live_pickup:
            live_target = 'scan'
            live_goal = (self.scan_direction(now, pitch=self.pick_search_pitch)
                         if reacquiring else self.scan_direction(now))
        elif (getattr(self, 'real', False) and getattr(self, 'scan_disabled', False) and live_pickup
              and tracking and ready and self.station_goal is None and not self.homing
              and not self.inserting_or_lifting and live_goal is None):
            live_target, live_goal = 'pickup_look_down', np.array([self.angles[0], self.cfg['search_pitch']])
        if not scanning:
            self.scan_started = None
        aimed = False
        if ready and not self.homing:
            if self.command is None:
                self.command = self.angles.copy()
            home_requested = getattr(self, 'home_requested', False)
            if self.station_goal is not None:
                desired = self.station_goal
            elif getattr(self, 'insertion_view', False):
                tag = getattr(self, 'pick_tag_odom', None)
                fallback = self.aim_at_odom(tag, wide_angle=True) if tag is not None else None
                target = live_goal if live_target == 'tag' and live_goal is not None else fallback
                desired = CourseGimbal.pickup_down_view(self, self.command if target is None else target)
            elif home_requested:
                desired = np.zeros(2)
            elif tracking and self.inserting_or_lifting:
                desired = self.command
            elif live_pickup and tracking:
                desired = self.angles if live_goal is None else live_goal
            elif tracking and self.image_goal is not None:
                desired = self.image_goal
            elif tracking:
                desired = self.remembered_direction()
                if desired is None:
                    desired = (self.scan_direction(now) if scanning
                               else np.asarray([0., self.cfg['search_pitch']]))
            elif live_pickup and self.track and self.last_pick_view is not None:
                desired = self.command
            else:
                desired = np.zeros(2)
            goal = CourseGimbal.bounded_view(self, desired)
            if tracking and self.bowl_hint is not None and self.info is not None and (
                    not live_pickup or live_target == 'bowl'):
                # Use the same optical deadband as tag tracking. Require a frame
                # acquired after the camera reached its pointing direction.
                tol = math.atan2(self.cfg['deadband_pixels'], max(self.info.k[0], self.info.k[4]))
                aimed = (visible or self.remembered_direction() is not None) and bool(np.max(abs(goal-self.angles)) <= tol)
            step = self.cfg['rate_limit'] * .05
            self.command += np.clip(goal - self.command, -step, step)
            if self.real:
                has_target = (self.station_goal is not None or getattr(self, 'insertion_view', False) or home_requested
                              or (tracking and (not live_pickup or live_goal is not None)))
                if has_target and self.motion and (not home_requested or self.commands.get_subscription_count()) and (
                        self.last_real_command is None or
                        acquired_from_scan or
                        (home_requested and np.any(self.last_real_command != 0.)) or
                        np.max(np.abs(goal - self.last_real_command)) >= math.radians(1)):
                    source = f'{getattr(self, "course_stage", None)}/{live_target or "hold"}'
                    self.aim_source = f'{source} requested_pitch={math.degrees(desired[1]):.2f}'
                    self.aim_real(goal)
                    self.last_real_command = goal.copy()
                elif not tracking and self.station_goal is None:
                    self.last_real_command = None
            else:
                self.commands.publish(self.trajectory(self.command, .05))
        if not aimed:
            self.aim_stamp = None
        elif self.aim_stamp is None:
            self.aim_stamp = self.get_clock().now().nanoseconds / 1e9
        inspected = aimed and (self.last_image_stamp or 0.) > self.aim_stamp
        target = (live_target or 'none') if live_pickup else (
                  'tag' if not self.place and self.image_goal is not None else
                  'bowl' if self.bowl_hint is not None else 'tape' if self.find_square else 'tag')
        publish_json(self.status, dict(inspected=inspected, ready=ready, frame_stamp=self.last_image_stamp or 0., tracking=tracking, target=target,
                                      bowl_observation=self.bowl_observation if self.place else None,
                                      bowl_pixel_error=self.bowl_pixel_error if self.place and visible else None, visible=visible, position=None if not ready else self.angles.tolist(),
                                      velocity=None if not ready else self.velocities.tolist()))


if __name__ == '__main__':
    spin(CourseGimbal)
