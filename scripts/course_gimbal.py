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
from tony_slam_arm.finger_vision import FINGER_LINKS, finger_surfaces, match_finger, project
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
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
        cv2.setNumThreads(1)
        share = Path(get_package_share_directory('tony_slam'))
        task = yaml.safe_load((share / 'config/field_task.yaml').read_text())
        self.cfg, self.marker = task['gimbal'], task['marker']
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
        self.place = False
        self.bowl_observation = None
        self.bowl_hint = None
        self.aim_stamp = None
        self.track = False
        self.inserting_or_lifting = False
        self.image_goal = None
        self.last_image_stamp = None
        self.detections = {}
        controller = '/px100/gimbal_controller'
        self.commands = self.create_publisher(JointTrajectory, controller+'/joint_trajectory', 1)
        self.home_action = ActionClient(self, FollowJointTrajectory, controller+'/follow_joint_trajectory')
        self.homing = False
        self.create_service(Trigger, '/course/gimbal/home', self.home,
                            callback_group=MutuallyExclusiveCallbackGroup())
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

    async def home(self, request, response):
        if self.angles is None or not self.home_action.server_is_ready():
            response.message = 'Gimbal controller unavailable'
            return response
        self.homing = True
        try:
            # Motion duration follows the axis speed. Completion comes from JTC.
            duration = max(.001, float(np.max(np.abs(self.angles))) / self.cfg['rate_limit'])
            goal = FollowJointTrajectory.Goal(trajectory=self.trajectory([0., 0.], duration))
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
        place = bool(state.get('gimbal_place'))
        if place != getattr(self, 'place', False):
            self.image_goal = None
            self.detections.clear()
            self.bowl_observation = None
            self.last_bowl_depth = None
            self.bowl_pixel_error = None
        self.place = place
        self.track = bool(state.get('gimbal_track'))
        arm = state.get('arm') or {}
        self.bowl_hint = state.get('gimbal_bowl')
        at_station = bool(state.get('gimbal_hold'))
        phase = arm.get('phase')
        self.inspect = at_station and phase in ('pregrasp', 'leveling', 'vision_align', 'vision_correct')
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

    def inspect_grasp(self, stamp, header, gray, depth, k, camera, top, rotation, quad):
        try:
            bases = [matrix(self.tf.lookup_transform('base_link', link, stamp)) for link in FINGER_LINKS]
            tcp = matrix(self.tf.lookup_transform('base_link', TCP, stamp))
        except TransformException:
            return
        fingers = [dict(link=link, points=(hull @ base[:3, :3].T + base[:3, 3]).tolist())
                   for link, hull, base in zip(FINGER_LINKS, self.hulls, bases)]
        center = top - rotation[:, 2] * self.marker['workpiece_height']/2
        payload = dict(stamp=stamp.nanoseconds/1e9, frame='base_link', center=center.tolist(),
                       yaw=math.atan2(rotation[1, 0], rotation[0, 0]), fingers=fingers,
                       finger_source='tf', tcp_origin=tcp[:3, 3].tolist(), tcp_axis=tcp[:3, 0].tolist())
        publish_json(self.grasp_obs, payload)
        if not self.overlay.get_subscription_count():
            return
        camera_inv = np.linalg.inv(camera)
        display = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        cv2.polylines(display, [np.rint(quad).astype('int32')], True, (0, 255, 255), 1)
        visible = 0
        for surface, base, side, color in zip(self.surfaces, bases, ('L', 'R'),
                                              ((0, 255, 0), (255, 170, 50))):
            fit = match_finger(surface, camera_inv @ base, k, gray, depth)
            if fit is not None:
                visible += 1
                _, pixels, _ = fit
                display[pixels[:, 1], pixels[:, 0]] = color
                x, y = pixels[np.argmin(pixels[:, 1])]
                cv2.putText(display, side, (x, y-3), cv2.FONT_HERSHEY_SIMPLEX, .45, color, 1)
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
        label = f'jaw pose: TF   RGB-D outlines: {visible}/2'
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
        if newest != self.last_image_stamp:
            self.last_image_stamp = newest
            self.image_goal = None
            bgr = self.bridge.imgmsg_to_cv2(image, 'bgr8')
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            detections = detect_pickup_tag(gray, self.marker['id'], self.detector, bgr=bgr)
            quads, ids, _ = detections
            if ids is not None and self.marker['id'] in ids:
                index = list(ids.ravel()).index(self.marker['id'])
                quad = quads[index].reshape(4, 2)
                u, v = quad.mean(axis=0) - [intrinsics[0, 2], intrinsics[1, 2]]
                deadband = self.cfg['deadband_pixels']
                error = np.asarray([
                    -math.atan2(u, intrinsics[0, 0]) if abs(u) > deadband else 0.,
                    math.atan2(v, intrinsics[1, 1]) if abs(v) > deadband else 0.])
                if self.angles is not None:
                    self.image_goal = self.angles + self.cfg['gain'] * error
                self.detections[newest] = (image.header, gray, detections)
            cutoff = self.get_clock().now().nanoseconds / 1e9 - self.cfg['observation_timeout']
            self.detections = {stamp: entry for stamp, entry in self.detections.items() if stamp >= cutoff}
        pairs = {stamp_seconds(depth.header.stamp): depth for depth in self.depths}
        ready = [(seconds, header, gray, detections) for seconds, (header, gray, detections)
                 in self.detections.items() if seconds in pairs and self.tf.can_transform(
                     'odom', header.frame_id, Time.from_msg(header.stamp))]
        if not ready:
            return
        seconds, header, gray, detections = ready[-1]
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
        pose = marker_pose(gray, intrinsics, np.asarray(self.info.d), self.marker['black_side'],
                           camera, self.marker['id'], detections=detections, depth=depth_image)
        if pose is None or pose[0] > self.cfg['reprojection_limit']:
            return
        error, top, rotation = pose
        if self.inspect:
            quads, ids, _ = detections
            quad = quads[list(ids.ravel()).index(self.marker['id'])].reshape(4, 2)
            self.inspect_grasp(stamp, header, gray, depth_image, intrinsics, camera, top, rotation, quad)
        center = odom[:3, :3] @ (top - rotation[:, 2] * self.marker['workpiece_height'] / 2) + odom[:3, 3]
        axis = odom[:3, :3] @ rotation[:, 0]
        if self.samples and seconds - self.samples[-1][0] > self.cfg['observation_timeout']:
            self.samples.clear()
        self.samples.append((seconds, center, axis[:2]))
        median = np.median([sample[1] for sample in self.samples], axis=0)
        heading = np.mean([sample[2] for sample in self.samples], axis=0)
        publish_json(self.observations, dict(frame='odom', stamp=seconds,
                     observing_base=odom[:2, 3].tolist(), workpiece=dict(
                         position=median.tolist(), yaw=math.atan2(heading[1], heading[0]),
                         reprojection_error=error)))

    def remembered_direction(self):
        if self.place:
            if self.bowl_hint is None:
                return None
            top = np.asarray(self.bowl_hint)
        elif self.samples:
            top = self.samples[-1][1] + [0., 0., self.marker['workpiece_height'] / 2]
        elif self.bowl_hint is not None:
            top = np.asarray(self.bowl_hint) + [0., 0., self.marker['workpiece_height']]
        else:
            return None
        try:
            camera = matrix(self.tf.lookup_transform('camera_color_optical_frame', 'odom', Time()))
        except TransformException:
            return None
        point = camera[:3, :3] @ top + camera[:3, 3]
        if point[2] <= .05:
            return None
        return self.angles + np.array([-math.atan2(point[0], point[2]), math.atan2(point[1], point[2])])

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
                self.overlay.publish(self.images[-1])
            self.last_overlay = self.last_image_stamp
        ready = self.angles is not None and now - self.joint_time < .5
        tracking = self.track and now - self.mission_time < .6
        visible = self.image_goal is not None
        aimed = False
        if ready and not self.homing:
            if self.command is None:
                self.command = self.angles.copy()
            if tracking and self.inserting_or_lifting:
                desired = self.command
            elif tracking and visible:
                desired = self.image_goal
            elif tracking:
                desired = self.remembered_direction()
                if desired is None:
                    desired = np.asarray([0., self.cfg['search_pitch']])
            else:
                desired = np.zeros(2)
            limit = self.cfg['angle_limit']
            goal = np.clip(desired, -limit, limit)
            if tracking and self.bowl_hint is not None and self.info is not None:
                # Use the same optical deadband as tag tracking. Require a frame
                # acquired after the camera reached its pointing direction.
                tol = math.atan2(self.cfg['deadband_pixels'], max(self.info.k[0], self.info.k[4]))
                aimed = (visible or self.remembered_direction() is not None) and bool(np.max(abs(goal-self.angles)) <= tol)
            step = self.cfg['rate_limit'] * .05
            self.command += np.clip(goal - self.command, -step, step)
            self.commands.publish(self.trajectory(self.command, .05))
        if not aimed:
            self.aim_stamp = None
        elif self.aim_stamp is None:
            self.aim_stamp = self.get_clock().now().nanoseconds / 1e9
        inspected = aimed and (self.last_image_stamp or 0.) > self.aim_stamp
        publish_json(self.status, dict(inspected=inspected, ready=ready, frame_stamp=self.last_image_stamp or 0., tracking=tracking, target="bowl" if self.place else "tag",
                                      bowl_observation=self.bowl_observation if self.place else None,
                                      bowl_pixel_error=self.bowl_pixel_error if self.place and visible else None, visible=visible, position=None if not ready else self.angles.tolist(),
                                      velocity=None if not ready else self.velocities.tolist()))


if __name__ == '__main__':
    spin(CourseGimbal)
