#!/usr/bin/env python3
"""MoveIt/GripperCommand task adapter. Targets come from RGB-D, never Gazebo poses."""
import json,math,time
from collections import deque
from copy import deepcopy
from uuid import uuid4
from pathlib import Path
import numpy as np,yaml,rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from tf2_ros import Buffer,TransformListener
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import GripperCommand
from controller_manager_msgs.srv import ListHardwareComponents
from builtin_interfaces.msg import Duration, Time as TimeMsg
from geometry_msgs.msg import Pose
from sensor_msgs.msg import Imu, JointState
from gazebo_msgs.msg import ContactsState
from nav_msgs.msg import Odometry,OccupancyGrid
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.srv import (GetCartesianPath,GetMotionPlan,ApplyPlanningScene,GetPositionIK,
                            GetPositionFK,GetPlanningScene)
from moveit_msgs.msg import (CollisionObject,AttachedCollisionObject,Constraints,JointConstraint,
    PlanningSceneComponents,AllowedCollisionEntry)
from shape_msgs.msg import SolidPrimitive
from scipy.optimize import brentq
from scipy.spatial.transform import Rotation
from tony_slam_arm.finger_vision import FINGER_LINKS, alignment_metrics, insertion_alignment_ok, jaw_station
from tony_slam_arm.geometry import CollisionModel
from tony_slam_traffic.common import ros_seconds, matrix,latched,publish_json

JOINTS=['waist','shoulder','elbow','wrist_angle']
FINGERS=['px100/left_finger_link','px100/right_finger_link']
TCP = 'px100/ee_gripper_link'
PREGRASP_BOUNDARY = 'field_pregrasp_boundary'
WORKPIECE_PARTS = ((-.0225, (.05, .05, .005)), (0., (.01, .01, .04)),
                   (.0225, (.05, .05, .005)))


def plan_waist_placement(bowl, payload, pivot, waist, limits):
    """Find the closest waist angle that lets a forward-only move centre the load."""
    arm = np.asarray(payload[:2]) - pivot[:2]
    radius = np.linalg.norm(arm)
    lateral = float(bowl[1] - pivot[1])
    if radius <= 0. or abs(lateral) > radius:
        raise ArmPlanUnavailable('置物碗中心超出腰轴可对准范围')
    angle = math.atan2(arm[1], arm[0])
    bearing = math.asin(lateral / radius)  # Keep the carried piece on the forward side of the waist.
    lower, upper = limits
    options = []
    travel = float(bowl[0] - (pivot[0] + radius * math.cos(bearing)))
    if travel > 0.:
        candidate = waist + bearing - angle
        for k in range(math.ceil((lower - candidate) / math.tau), math.floor((upper - candidate) / math.tau) + 1):
            goal = candidate + k * math.tau
            options.append((abs(goal - waist), goal))
    if not options:
        raise ArmPlanUnavailable('置物没有可用的腰轴角度与前插距离')
    _, goal = min(options)
    return goal, travel


def straight_grasp_plan(center, rotation, jaw, observation, *, rise=0.):
    """Predict the gap at the endpoint of the vertical rise and base +X motion."""
    direction = np.asarray(observation['tcp_axis'])[:2]
    alpha = math.atan2(direction[1], direction[0])
    if direction[0] <= 1.e-9:
        raise ArmPlanUnavailable('实测夹爪轴线不朝前')
    delta = center[:2] - jaw[:2]
    travel = float(delta @ direction / direction[0])
    lateral_axis = np.array([-math.sin(alpha), math.cos(alpha), 0.])
    depth_axis = np.array([math.cos(alpha), math.sin(alpha), 0.])
    motion = np.array([travel, 0., rise])
    left, right = [np.asarray(f['points']) + motion - center for f in observation['fingers']]
    stem_axes = rotation.as_matrix()
    half_sizes = np.asarray(WORKPIECE_PARTS[1][1]) / 2.
    half_width = np.abs(lateral_axis @ stem_axes) @ half_sizes
    half_depth = np.abs(depth_axis @ stem_axes) @ half_sizes
    half_height = np.abs(stem_axes[2]) @ half_sizes
    clearance = min((left @ lateral_axis).min(), (-right @ lateral_axis).min()) - half_width
    left_depth, right_depth = left @ depth_axis, right @ depth_axis
    depth_overlap = (min(half_depth, left_depth.max(), right_depth.max())
                     - max(-half_depth, left_depth.min(), right_depth.min()))
    height_overlap = (min(half_height, left[:, 2].max(), right[:, 2].max())
                      - max(-half_height, left[:, 2].min(), right[:, 2].min()))
    if (not np.isfinite([travel, clearance, height_overlap, depth_overlap]).all() or travel <= 0.
            or min(clearance, height_overlap, depth_overlap) < 0.):
        raise ArmPlanUnavailable(f'直行插入不可达：夹爪相对车头 {math.degrees(alpha):+.2f}°，'
                                 f'前进量 {travel*1000:.1f} mm，夹指净空 {clearance*1000:.1f} mm，'
                                 f'中柱进深重叠 {depth_overlap*1000:.1f} mm，'
                                 f'抬升后中柱高度重叠 {height_overlap*1000:.1f} mm')
    return travel, alpha, float(clearance)


def plan_waist_insertion(center, rotation, observation, pivot, current, limits, *, offset, rise):
    """Centre the jaws at the end of the unchanged rise and straight base motion."""
    jaw = jaw_station(observation, offset)
    arm = jaw[:2] - pivot[:2]
    radius = np.linalg.norm(arm)
    lateral = float(center[1] - pivot[1])
    if radius <= 1.e-9 or abs(lateral) > radius:
        raise ArmPlanUnavailable('物块中心超出腰轴对中范围')
    bearing = math.asin(lateral / radius)
    start = math.atan2(arm[1], arm[0])
    lower, upper = limits
    candidates = set()
    for angle in (bearing, math.pi - bearing):
        joint = current + angle - start
        for k in range(math.ceil((lower-joint)/math.tau), math.floor((upper-joint)/math.tau)+1):
            candidates.add(joint + k*math.tau)
    failures = []
    for goal in sorted(candidates, key=lambda q: (abs(q-current), q)):
        turn = Rotation.from_euler('z', goal - current)
        predicted = dict(tcp_axis=turn.apply(observation['tcp_axis']),
                         fingers=[dict(points=turn.apply(np.asarray(f['points']) - pivot) + pivot)
                                  for f in observation['fingers']])
        try:
            plan = straight_grasp_plan(center, rotation, turn.apply(jaw-pivot) + pivot,
                                       predicted, rise=rise)
        except ArmPlanUnavailable as error:
            failures.append(str(error))
        else:
            return goal, plan
    detail = '。' + '；'.join(failures) if failures else '：腰轴关节限位内无对中解'
    raise ArmPlanUnavailable(f'找不到抬升 {rise*1000:.1f} mm 后可直行对中的腰姿{detail}')


def wrist_height_target(model, positions, target_z, reference, limit):
    """Solve wrist pitch using the same base_link TCP and the measured arm posture."""
    bounds = next(j for j in model.joints if j.get('name') == 'wrist_angle').find('limit')
    low = max(float(bounds.get('lower')), reference - limit)
    high = min(float(bounds.get('upper')), reference + limit)
    def error(angle):
        return model.transforms(dict(positions, wrist_angle=angle))[TCP][2, 3] - target_z
    if not low <= positions['wrist_angle'] <= high or error(low) * error(high) > 0:
        raise ArmPlanUnavailable('腕关节补偿范围内无法达到抓取高度')
    return brentq(error, low, high)


def hold_other_arm_axes(trajectory, state, axis='waist'):
    """Expand a single-axis MoveIt solution for the four-axis hardware controller."""
    joints = trajectory.joint_trajectory
    if list(joints.joint_names) != [axis] or not joints.points:
        raise RuntimeError(f'MoveIt 未返回单轴轨迹 {axis}')
    held = dict(zip(state.name, state.position))
    joints.joint_names = JOINTS.copy()
    for point in joints.points:
        point.positions = [point.positions[0] if j == axis else held[j] for j in JOINTS]
        for field in ('velocities', 'accelerations', 'effort'):
            values = getattr(point, field)
            if len(values):
                setattr(point, field, [values[0] if j == axis else 0. for j in JOINTS])


def four_position_interfaces_claimed(components):
    required = {f'{joint}/position' for joint in JOINTS}
    return any(row.name == 'InterbotixArm' and row.state.label == 'active' and required <= {
        i.name for i in row.command_interfaces if i.is_available and i.is_claimed
    } for row in components)


class RedockRequired(RuntimeError):
    pass


class ArmPlanUnavailable(RuntimeError):
    pass


class ArmFeedbackInterrupted(RuntimeError):
    pass


def plan_field_cartesian(arm, joints, goal, phase, *, preview=False, scaling=None):
    request = GetCartesianPath.Request(group_name='arm', link_name=TCP,
                                       waypoints=[goal], max_step=.002,
                                       avoid_collisions=True)
    request.header.frame_id = 'base_link'
    request.start_state.joint_state = joints
    scaling = arm.cfg['velocity_scaling'] if scaling is None else scaling
    if not 0. < scaling <= 1.:
        raise ArmPlanUnavailable(f'{phase}: invalid Cartesian scaling {scaling}')
    native_scaling = all(hasattr(request, key) for key in
                         ('max_velocity_scaling_factor', 'max_acceleration_scaling_factor'))
    if native_scaling:
        request.max_velocity_scaling_factor = scaling
        request.max_acceleration_scaling_factor = scaling
    service = '/course/preview_insertion' if preview else '/compute_cartesian_path'
    result = arm.call(GetCartesianPath, service, request)
    if result.error_code.val != 1 or result.fraction < 1.:
        raise ArmPlanUnavailable(f'{phase}: collision-free Cartesian path incomplete '
                                 f'({result.fraction:.1%}, code {result.error_code.val})')
    if not native_scaling and not preview:
        # moveit_msgs 2.2.1 has no scaling fields. Stretch the returned time
        # law without changing the checked path. Acceleration scales quadratically.
        for point in result.solution.joint_trajectory.points:
            stamp = point.time_from_start
            sec, ns = divmod(round((stamp.sec * 10**9 + stamp.nanosec) / scaling), 10**9)
            point.time_from_start = Duration(sec=sec, nanosec=ns)
            point.velocities = [v * scaling for v in point.velocities]
            point.accelerations = [a * scaling**2 for a in point.accelerations]
    return result.solution


def reverse_arm_trajectory(trajectory):
    """Time-reverse the executed arm commands, including their original segment durations."""
    replay = deepcopy(trajectory)
    joints = replay.joint_trajectory
    joints.header.stamp = TimeMsg()
    end = joints.points[-1].time_from_start
    total_ns = end.sec * 10**9 + end.nanosec
    joints.points.reverse()
    for point in joints.points:
        stamp = point.time_from_start
        sec, ns = divmod(total_ns - (stamp.sec * 10**9 + stamp.nanosec), 10**9)
        point.time_from_start = Duration(sec=sec, nanosec=ns)
        point.velocities = [-v for v in point.velocities]
        # Acceleration keeps its sign under time reversal.
    return replay


def level_orientation(yaw, up):
    """Keep the tool X axis perpendicular to gravity for this radial yaw."""
    radial = np.array([math.cos(yaw), math.sin(yaw)])
    pitch = math.atan2(up[:2] @ radial, up[2])
    return Rotation.from_euler('ZYX', [yaw, pitch, 0.])


def workpiece_front(center, rotation, normal):
    """Nearest support plane of the workpiece boxes along the approach axis."""
    projections = normal @ rotation.as_matrix()
    return float(center @ normal + min(
        z * projections[2] - np.abs(projections) @ (np.asarray(size) / 2)
        for z, size in WORKPIECE_PARTS))


class Manipulation(Node):
    def __init__(self):
        super().__init__('course_manipulation')
        share=Path(get_package_share_directory('tony_slam'));self.cfg=yaml.safe_load((share/'config/full_course.yaml').read_text())['manipulation']
        self.field = (yaml.safe_load((share/'config/field_task.yaml').read_text())
                      if self.declare_parameter('field_task', False).value else None)
        self.real = self.declare_parameter('real', False).value
        self.surveyed_field = self.declare_parameter('surveyed_field', self.real).value
        self.motion = self.declare_parameter('enable_motion', True).value
        self.real_squeeze = self.declare_parameter('real_squeeze', .015).value
        self.hardware_ready = not self.real
        self.hardware_claimed = not self.real
        self.claim_probe = None
        self.claim_check_at = 0.
        self.hardware_epoch = 0
        self.sdk_receipt = 0.
        self.sdk_stamp = -1
        self.sdk_joints = None
        self.feedback_recovery_pending = None
        self.feedback_retry_at = 0.
        self.feedback_recovery_issue = ''
        if self.real:
            from interbotix_xs_msgs.msg import JointSingleCommand
            self.gripper_command_type = JointSingleCommand
            self.real_gripper = self.create_publisher(JointSingleCommand, '/px100/commands/joint_single', 1)
            self.create_subscription(Bool, '/arm_real/hardware_ready', self.on_hardware_ready, latched())
            self.create_subscription(JointState, '/px100/joint_states', self.on_sdk_joints, qos_profile_sensor_data)
            self.feedback_recovery = self.create_client(Trigger, '/arm_debug/recover_feedback')
            self.hardware_components = self.create_client(ListHardwareComponents,
                '/px100/controller_manager/list_hardware_components')
        self.visual_grasp = self.declare_parameter('visual_grasp', False).value
        self.pick_paths = None
        self.payload_rotation = None
        self.grasp_observation = None
        self.rgbd_grasp_observation = None
        self.alignment = None
        self.pickup_prepared = False
        self.operation_id = None
        self.stow_id = None
        self.pick_retry_id = None
        self.pick_record = None
        self.pick_realign_stamp = None
        self.tf=Buffer();self.listener=TransformListener(self.tf,self);self.joints=None;self.joint_time=0.;self.target=None;self.velocity=99.;self.odom_time=0.;self.map=None;self.map_time=0.
        self.contacts={'left':False,'right':False};self.contact_times={'left':0.,'right':0.};self.last_touch=0.;self.observation=None;self.observed_time=0.;self.payload=None;self.phase='ready';self.error='';self.request=None;self.busy=False;self.aborted=False
        self.pub=self.create_publisher(String,'/course/arm_state',latched());self.stop_pub=self.create_publisher(String,'/trajectory_execution_event',10)
        self.execute=ActionClient(self,ExecuteTrajectory,'/execute_trajectory')
        self.grippers=[ActionClient(self,GripperCommand,f'/px100/{s}_gripper/gripper_cmd') for s in ['left','right']]
        self.create_subscription(JointState,'/robot_joint_states',self.on_joints,20)
        self.create_subscription(Odometry,'/odometry/filtered',self.odom,20)
        if self.field:
            self.imu = None
            self.arm_model = CollisionModel(share, moving_gimbal=True)
            waist = next(j for j in self.arm_model.joints if j.get('name') == 'waist').find('limit')
            self.waist_limits = (float(waist.get('lower')), float(waist.get('upper')))
            forward = np.array([1., 0., 0.])
            self.finger_reach = (self.arm_model.forward_extent({}, forward, FINGERS)
                                 - self.arm_model.transforms({})[TCP][0, 3])
            self.pregrasp_boundary = None
            self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)
        self.insert_request = None
        self.rise_endpoint = None
        self.insert_ack = None
        if self.visual_grasp:
            self.create_subscription(String, '/course/base_insert_done',
                lambda msg: setattr(self, 'insert_ack', msg.data), 5)
            self.create_subscription(String, '/course/grasp_observation', self.observe_grasp, 5)
        self.create_subscription(String,'/course/target',lambda m:setattr(self,'target',json.loads(m.data)),latched())
        self.create_subscription(String,'/course/observations',self.observed,5)
        self.create_subscription(OccupancyGrid,'/map',self.mapped,latched())
        for side in self.contacts if not self.real else ():
            self.create_subscription(ContactsState,f'/pick_demo/{side}_contacts',lambda m,s=side:self.contact(m,s),20)
        operations = ['pick','place','stow'] + (['prepare', 'pick_from_current'] if self.visual_grasp else [])
        for operation in operations:
            self.create_service(Trigger,'/course/arm/'+operation,lambda q,r,op=operation:self.start(op,r))
        self.create_service(Trigger,'/course/arm/cancel',self.cancel)
        self.create_service(CancelGoal, '/course/arm/cancel_goal', self.cancel_goal)
        self.create_service(Trigger,'/course/arm/confirm_place',self.confirm_place)
        self.create_timer(.1,self.publish)
        if self.real and self.motion:
            self.create_timer(.25, self.poll_feedback_recovery)
    def on_joints(self,m):
        self.joints=m;self.joint_time=ros_seconds(self)
    def on_hardware_ready(self, msg):
        if self.hardware_ready and not msg.data:
            self.hardware_epoch += 1
        if not msg.data:
            self.hardware_claimed = False
        self.hardware_ready = msg.data

    def on_sdk_joints(self, msg):
        positions = dict(zip(msg.name, msg.position))
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        now = time.monotonic()
        if (stamp > 0 and (stamp > self.sdk_stamp or (stamp < self.sdk_stamp and now - self.sdk_receipt > .5))
                and all(math.isfinite(positions.get(j, math.nan)) for j in JOINTS)):
            self.sdk_stamp, self.sdk_receipt = stamp, now
            self.sdk_joints = msg

    def feedback_available(self):
        return not self.real or (self.hardware_ready and self.hardware_claimed and
                                 time.monotonic() - self.sdk_receipt <= .5
                                 and self.joints is not None and ros_seconds(self) - self.joint_time <= .5)

    def poll_arm_claim(self, now):
        result = self.claim_probe
        if result is not None:
            pending, started, epoch = result
            if pending.done() or now - started >= 3.:
                self.claim_probe = None
                if not pending.done():
                    pending.cancel()
                elif self.hardware_ready and epoch == self.hardware_epoch:
                    try:
                        self.hardware_claimed = four_position_interfaces_claimed(pending.result().component)
                    except Exception:
                        self.hardware_claimed = False
                self.claim_check_at = now + 1.
        if (self.claim_probe is None and self.hardware_ready and now >= self.claim_check_at
                and (not self.hardware_claimed or not self.busy) and self.hardware_components.service_is_ready()):
            self.claim_probe = (self.hardware_components.call_async(ListHardwareComponents.Request()),
                                now, self.hardware_epoch)

    def poll_feedback_recovery(self):
        now = time.monotonic()
        self.poll_arm_claim(now)
        pending = self.feedback_recovery_pending
        if pending is not None:
            future, started = pending
            if not future.done() and now - started < 90.:
                return
            if not future.done():
                future.cancel()
                issue = '恢复服务没有返回'
            else:
                try:
                    reply = future.result()
                    issue = '' if reply.success else reply.message
                except Exception as exc:
                    issue = str(exc)
            if issue and issue != self.feedback_recovery_issue:
                self.get_logger().warning('Arm feedback recovery remains on hold: ' + issue)
            self.feedback_recovery_issue = issue
            self.feedback_recovery_pending = None
            self.feedback_retry_at = now + 1.
            return
        if (not self.hardware_ready and now >= self.feedback_retry_at
                and now - self.sdk_receipt <= .5 and self.velocity <= .015
                and ros_seconds(self) - self.odom_time <= .5
                and self.feedback_recovery.service_is_ready()):
            self.get_logger().info('Fresh SDK joint frames received; requesting feedback-only arm recovery')
            self.feedback_recovery_pending = (self.feedback_recovery.call_async(Trigger.Request()), now)

    def await_arm_feedback(self, label):
        if self.feedback_available() and self.feedback_recovery_pending is None:
            return
        self.phase = 'feedback_hold'
        self.error = '等待机械臂 SDK 的新反馈：' + label
        self.publish()
        while rclpy.ok() and not self.aborted:
            if self.feedback_recovery_pending is None and self.feedback_available():
                self.error, self.phase = '', label
                self.get_logger().info('SDK feedback resumed; replanning ' + label)
                self.publish()
                return
            rclpy.spin_once(self, timeout_sec=.05)
        raise RuntimeError('Canceled' if self.aborted else 'ROS stopped')
    def odom(self,m):self.velocity=abs(m.twist.twist.linear.x)+abs(m.twist.twist.angular.z);self.odom_time=ros_seconds(self)
    def observed(self,m):self.observation=json.loads(m.data);self.observed_time=ros_seconds(self)
    def mapped(self,m):self.map=m;self.map_time=ros_seconds(self)
    def contact(self,m,s):
        name = 'pick_workpiece' if self.field else 'pick_cube'
        self.contacts[s] = any(name in x.collision1_name or name in x.collision2_name for x in m.states)
        self.contact_times[s] = ros_seconds(self)
    def touching(self):
        return all(self.contacts.values()) and (bool(self.field) or all(ros_seconds(self)-t<.5 for t in self.contact_times.values()))

    def publish(self):
        if self.touching():self.last_touch=ros_seconds(self)
        if not self.field and not self.busy and self.phase=='carrying' and ros_seconds(self)-self.last_touch>.4:
            self.phase='failed';self.error='Payload contact lost while carrying'
        publish_json(self.pub,dict(phase=self.phase,busy=self.busy,error=self.error,payload_offset=self.payload,stow_id=self.stow_id,
            pick_retry_id=self.pick_retry_id, rise_endpoint=self.rise_endpoint,
            pick_realign_stamp=self.pick_realign_stamp,
            target_stamp=(self.target or {}).get('stamp') if self.field else None,
            pick_record=self.pick_record,base_insert=self.insert_request,pickup_prepared=self.pickup_prepared,alignment=self.alignment,contact=self.contacts,
            ready=self.joints is not None and ros_seconds(self)-self.joint_time<.5 and
                self.feedback_available() and self.feedback_recovery_pending is None,
            feedback_error=self.feedback_recovery_issue))
    def start(self,op,r):
        if self.real and not self.motion:
            r.success = False
            r.message = '真机观察模式'
            return r
        r.success=not self.busy and self.request is None and self.joints is not None
        if op in ('pick','pick_from_current','prepare') and self.payload is not None:r.success=False
        if op=='place' and self.payload is None:r.success=False
        if op not in ('stow','prepare') and self.target is None:r.success=False
        if not r.success:
            r.message = 'Arm busy, target missing or payload state incompatible'
            return r
        self.request = op
        self.phase, self.error, self.aborted = 'queued', '', False
        self.pick_realign_stamp = None
        self.operation_id = uuid4().hex
        r.message = self.operation_id
        if op == 'stow':
            self.stow_id = self.operation_id
        elif op == 'pick_from_current':
            self.pick_retry_id = self.operation_id
        return r

    def cancel_goal(self, request, response):
        # Only the exact queued/running operation may be interrupted. No wildcard.
        if bytes(request.goal_info.goal_id.uuid).hex() != self.operation_id:
            response.return_code = CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID
        elif not self.busy and self.request is None:
            response.return_code = CancelGoal.Response.ERROR_GOAL_TERMINATED
        else:
            self.aborted = True
            response.goals_canceling = [request.goal_info]
            response.return_code = CancelGoal.Response.ERROR_NONE
        return response

    def cancel(self, q, r):
        # Explicit operator cancellation, independent of mission ownership.
        if self.busy or self.request is not None:
            self.aborted = True
        r.success = True
        r.message = 'Arm stop requested; fingers remain engaged' if self.busy or self.request else 'Arm idle'
        return r

    def confirm_place(self,q,r):
        objects=(self.observation or {}).get('objects',{})
        r.success=False;r.message='Waiting for a fresh view of cube on the destination box'
        if self.busy or self.phase!='released' or ros_seconds(self)-self.observed_time>.8:return r
        if 'cube' not in objects or 'box' not in objects:return r
        c=np.array(objects['cube']['position']);b=np.array(objects['box']['position'])
        if abs(c[0]-b[0])<.11 and abs(c[1]-b[1])<.11 and abs(c[2]-b[2]-.125)<.02:
            r.success=True;r.message='Camera confirms cube resting on box';self.phase='placed';self.publish()
        return r
    def until(self, complete, *, abortable=True, deadline=None):
        while rclpy.ok():
            if abortable and self.aborted:raise RuntimeError('Canceled')
            if complete():return
            if deadline is not None and ros_seconds(self) >= deadline:
                raise TimeoutError('ROS operation timed out')
            rclpy.spin_once(self, timeout_sec=.02)
        raise RuntimeError('ROS stopped')

    def wait(self,f,timeout=45,abortable=True):
        self.until(f.done, abortable=abortable, deadline=None if self.field else ros_seconds(self)+timeout)
        return f.result()

    def call(self,kind,name,req,abortable=True):
        c=self.create_client(kind,name)
        try:
            self.until(c.service_is_ready, abortable=abortable,
                       deadline=None if self.field else ros_seconds(self)+10.)
            return self.wait(c.call_async(req),abortable=abortable)
        finally:self.destroy_client(c)
    def settle(self,seconds):
        end=self.get_clock().now().nanoseconds+int(seconds*1e9)
        while self.get_clock().now().nanoseconds<end:
            rclpy.spin_once(self,timeout_sec=.02)
            if self.aborted:raise RuntimeError('Canceled')
    def object(self,name,center,size,frame='base_link'):
        obj=CollisionObject(id=name,operation=CollisionObject.ADD);obj.header.frame_id=frame
        pose=Pose();pose.position.x,pose.position.y,pose.position.z=map(float,center);pose.orientation.w=1.
        obj.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=size)];obj.primitive_poses=[pose];return obj
    def apply(self,objects=None,attachment=None,abortable=True):
        req=ApplyPlanningScene.Request();req.scene.is_diff=True;req.scene.robot_state.is_diff=True
        if objects:req.scene.world.collision_objects=objects
        if attachment:req.scene.robot_state.attached_collision_objects=[attachment]
        if not self.call(ApplyPlanningScene,'/apply_planning_scene',req,abortable=abortable).success:raise RuntimeError('Planning scene update failed')
    def latest_transform(self, target, source):
        stamp = Time()
        if self.field:
            self.until(lambda: self.tf.can_transform(target, source, stamp))
        return matrix(self.tf.lookup_transform(target, source, stamp))

    def surrounding_walls(self):
        """Extrude nearby observed SLAM wall cells for this stationary arm task.

        The course contains vertical walls reaching above the lidar. Their
        surveyed positions are never used; low supports are separate RGB-D shapes.
        """
        if self.field:
            self.until(lambda: self.map is not None)
        elif self.map is None or ros_seconds(self)-self.map_time>5.:
            raise RuntimeError('Fresh SLAM map required for arm surroundings')
        m=self.map;r=m.info.resolution;y,x=np.where(np.array(m.data).reshape(m.info.height,m.info.width)>=65)
        p=np.c_[(x+.5)*r,(y+.5)*r,np.zeros(len(x))]
        o=m.info.origin;q=o.orientation;rotation=Rotation.from_quat([q.x,q.y,q.z,q.w])
        p=rotation.apply(p)+[o.position.x,o.position.y,o.position.z]
        # The base is stationary during arm operations. Combine the latest SLAM
        # correction and wheel pose even when their startup buffers do not overlap.
        base_from_odom = self.latest_transform('base_link', 'odom')
        odom_from_map = self.latest_transform('odom', m.header.frame_id)
        t = base_from_odom @ odom_from_map
        p = p @ t[:3, :3].T + t[:3, 3]
        p=p[np.linalg.norm(p[:,:2],axis=1)<.65]
        obj=CollisionObject(id='observed_walls',operation=CollisionObject.ADD);obj.header.frame_id='base_link'
        for point in p:
            pose=Pose();pose.position.x=float(point[0]);pose.position.y=float(point[1]);pose.position.z=.4;pose.orientation.w=1.
            obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[r+.01,r+.01,.8]));obj.primitive_poses.append(pose)
        if not len(p):obj.operation=CollisionObject.REMOVE
        return obj
    def fk(self,joints,link=TCP, *, sdk=False):
        if sdk:
            # The SDK's gripper encoder is not an active variable in this URDF.
            positions = dict(zip(joints.name, joints.position))
            joints = JointState(header=joints.header, name=JOINTS,
                                position=[positions[joint] for joint in JOINTS])
        req=GetPositionFK.Request(fk_link_names=[link]);req.header.frame_id='base_link';req.robot_state.joint_state=joints
        result=self.call(GetPositionFK,'/compute_fk',req)
        if result.error_code.val!=1:raise RuntimeError('FK failed')
        return result.pose_stamped[0].pose
    def ik(self,xyz,seed):
        yaw=math.atan2(xyz[1],xyz[0]);best=None
        for perturb in [0.,-.15,.15,-.3,.3]:
            req=GetPositionIK.Request();ik=req.ik_request;ik.group_name='arm';ik.ik_link_name='px100/ee_gripper_link';ik.avoid_collisions=True
            ik.timeout.sec=1;ik.robot_state.joint_state=deepcopy(self.joints)
            for name,value in zip(JOINTS,[yaw,seed[1],seed[2],seed[3]+perturb]):
                ik.robot_state.joint_state.position[ik.robot_state.joint_state.name.index(name)]=value
            ik.pose_stamped.header.frame_id='base_link';p=ik.pose_stamped.pose
            p.position.x,p.position.y,p.position.z=map(float,xyz)
            q=Rotation.from_euler('z',yaw).as_quat();p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=map(float,q)
            result=self.call(GetPositionIK,'/compute_ik',req)
            if result.error_code.val!=1:continue
            fk=self.fk(result.solution.joint_state);q=fk.orientation
            pitch=abs(Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz')[1])
            values=dict(zip(result.solution.joint_state.name,result.solution.joint_state.position))
            candidate=(pitch,[values[n] for n in JOINTS])
            if best is None or pitch<best[0]:best=candidate
            if pitch<.035:break
        if best is None or best[0]>.14:raise RuntimeError('No collision-free horizontal grasp IK; reposition base')
        return best[1]

    def on_imu(self, message):
        q = message.orientation
        quaternion = np.array([q.x, q.y, q.z, q.w])
        if (message.orientation_covariance[0] < 0 or not np.isfinite(quaternion).all()
                or np.linalg.norm(quaternion) < 1.e-6):
            self.imu = None
            return
        self.imu = (message.header.frame_id, quaternion)

    def field_up(self):
        self.until(lambda: self.imu is not None)
        frame, quaternion = self.imu
        base_from_imu = self.latest_transform('base_link', frame)
        return base_from_imu[:3, :3] @ Rotation.from_quat(quaternion).inv().apply([0., 0., 1.])

    def grasp_poses(self, center, recipe, up, workpiece_rotation):
        # The four-axis arm can keep a fixed yaw while translating radially.
        mount = self.fk(self.joints, 'px100/shoulder_link').position
        yaw = math.atan2(center[1] - mount.y, center[0] - mount.x)
        orientation = level_orientation(yaw, up)
        direction = orientation.as_matrix()[:, 0]
        front = workpiece_front(center, workpiece_rotation, direction)
        grasp_center = center + recipe['grasp_height_offset'] * up
        grasp = grasp_center - recipe['grasp_tcp_offset'] * direction
        # Reserve room for the open fingertips and a small IK goal clearance.
        approach = grasp_center + (front - grasp_center @ direction - self.finger_reach
                                   - recipe['pregrasp_plane_clearance'] - .002) * direction
        quat = orientation.as_quat()
        poses = []
        for point in (approach, grasp):
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = map(float, point)
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, quat)
            poses.append(pose)
        return yaw, *poses, direction, front

    def field_boundary_object(self, center, orientation, normal, front, clearance):
        # Cover the arm workspace on the far side so the planner cannot go around the plane.
        depth = .65
        position = center + (front - center @ normal - clearance + depth / 2) * normal
        boundary = self.object(PREGRASP_BOUNDARY, position, [depth, 1.2, 1.4])
        boundary.primitive_poses[0].orientation = orientation
        return boundary

    def field_pregrasp_joints(self, pose, yaw, seed):
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name = 'arm'
        ik.ik_link_name = TCP
        ik.avoid_collisions = True
        ik.timeout.sec = 1
        ik.robot_state.joint_state = deepcopy(self.joints)
        for name, value in zip(JOINTS, [yaw, *seed[1:]]):
            index = ik.robot_state.joint_state.name.index(name)
            ik.robot_state.joint_state.position[index] = float(value)
        ik.pose_stamped.header.frame_id = 'base_link'
        ik.pose_stamped.pose = pose
        result = self.call(GetPositionIK, '/compute_ik', request)
        if result.error_code.val != 1:
            raise RuntimeError(f'pregrasp: collision-free pose IK failed ({result.error_code.val})')
        joints = dict(zip(result.solution.joint_state.name, result.solution.joint_state.position))
        return [joints[name] for name in JOINTS]

    def level_at_pregrasp(self):
        """Rotate at the current TCP before releasing the workpiece front boundary."""
        self.phase = 'leveling'
        self.publish()
        joints = deepcopy(self.joints)
        goal = self.fk(joints)
        q = goal.orientation
        forward = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()[:,0]
        q.x, q.y, q.z, q.w = map(float, level_orientation(
            math.atan2(forward[1],forward[0]), self.field_up()).as_quat())
        self.cartesian_arm(goal, 'leveling')

    def field_insert(self, pose, release_boundary=None):
        self.require_stationary()
        joints = deepcopy(self.joints)
        start = self.fk(joints)
        q = start.orientation
        tool = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        yaw = math.atan2(tool[1, 0], tool[0, 0])
        level = level_orientation(yaw, self.field_up())
        forward = level.as_matrix()[:, 0]
        start_xyz = np.array([start.position.x, start.position.y, start.position.z])
        target = np.array([pose.position.x, pose.position.y, pose.position.z])
        travel = (target - start_xyz) @ forward
        if travel <= 0.:
            raise RuntimeError('grasp: level insertion target is behind the pregrasp pose')
        # Translate in the arm's settled radial plane at constant gravity height
        # and keep the already level tool orientation for the entire insertion.
        goal = deepcopy(start)
        goal.orientation.x, goal.orientation.y, goal.orientation.z, goal.orientation.w = map(float, level.as_quat())
        goal.position.x, goal.position.y, goal.position.z = map(float, start_xyz + travel * forward)
        if release_boundary is not None:
            if self.visual_grasp:
                plan_field_cartesian(self, joints, goal, 'confirmed insertion preview', preview=True)
            release_boundary()
        self.phase = 'grasp'
        self.publish()
        self.cartesian_arm(goal, 'grasp')

    def verify_insertion(self, positions, goal):
        start = deepcopy(self.joints)
        for name, value in zip(JOINTS, positions):
            start.position[start.name.index(name)] = value
        plan_field_cartesian(self, start, goal, 'grasp preview', preview=True)

    def field_lift(self, height):
        self.phase = 'lifting'
        self.publish()
        self.require_stationary()
        joints = deepcopy(self.joints)
        goal = self.fk(joints)
        up = self.field_up()
        q = goal.orientation
        forward = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()[:2, 0]
        forward /= np.linalg.norm(forward)
        # The PX100 has pitch joints and a waist, so keep the lift in its radial plane.
        lift = np.r_[forward * (up[:2] @ forward), up[2]]
        lift *= height / (lift @ up)
        goal.position.x += float(lift[0])
        goal.position.y += float(lift[1])
        goal.position.z += float(lift[2])
        return self.cartesian_arm(goal, 'lifting')

    def cartesian_arm(self, goal, label, *, scaling=None):
        return self.resumable_arm(label, lambda: plan_field_cartesian(
            self, deepcopy(self.joints), goal, label, scaling=scaling))

    def require_stationary(self):
        self.until(lambda: self.velocity <= .015 and ros_seconds(self)-self.odom_time <= .5)

    def arm(self,values,label, *, waist_only=False):
        return self.resumable_arm(label, lambda: self.plan_arm(values, label, waist_only=waist_only))

    def resumable_arm(self, label, plan):
        while True:
            self.await_arm_feedback(label)
            trajectory = plan()
            try:
                self.execute_arm(trajectory, label)
                return trajectory
            except ArmFeedbackInterrupted:
                pass  # Rebuild the motion from the latest encoder state, never replay the stale start.

    def plan_arm(self,values,label, *, waist_only=False, wrist_state=None):
        self.phase=label;self.publish()
        axis = 'wrist_angle' if wrist_state is not None else 'waist' if waist_only else None
        req=GetMotionPlan.Request();p=req.motion_plan_request
        p.group_name = {'waist': 'pick_waist', 'wrist_angle': 'pick_wrist', None: 'arm'}[axis]
        p.pipeline_id='ompl';p.planner_id='RRTConnectkConfigDefault'
        p.start_state.joint_state = wrist_state if wrist_state is not None else self.joints
        p.allowed_planning_time=5.;p.num_planning_attempts=5
        p.max_velocity_scaling_factor=self.cfg['velocity_scaling'];p.max_acceleration_scaling_factor=self.cfg['velocity_scaling']
        p.goal_constraints=[Constraints(joint_constraints=[JointConstraint(joint_name=n,position=float(v),tolerance_above=.002,tolerance_below=.002,weight=1.) for n,v in zip([axis] if axis else JOINTS,values,strict=True)])]
        plan=self.call(GetMotionPlan,'/plan_kinematic_path',req).motion_plan_response
        if plan.error_code.val!=1:raise ArmPlanUnavailable(f'{label}: planning failed {plan.error_code.val}')
        if axis:
            hold_other_arm_axes(plan.trajectory, p.start_state.joint_state, axis)
        return plan.trajectory

    def execute_arm(self, trajectory, label):
        if label not in ('grasp_rise', 'grasp_wrist') or not self.real:
            return self.send_arm_trajectory(trajectory, label)
        # ExecuteTrajectory does not carry the course phase to the controller.
        path = trajectory.joint_trajectory
        self.rise_endpoint = dict(zip(path.joint_names, path.points[-1].positions, strict=True))
        try:
            self.publish()
            return self.send_arm_trajectory(trajectory, label)
        finally:
            self.rise_endpoint = None
            self.publish()

    def send_arm_trajectory(self, trajectory, label):
        if not self.feedback_available():
            raise ArmFeedbackInterrupted(label)
        epoch = self.hardware_epoch
        self.until(self.execute.server_is_ready, deadline=None if self.field else ros_seconds(self)+5.)
        pending = self.execute.send_goal_async(ExecuteTrajectory.Goal(trajectory=trajectory))
        try:
            h = self.wait(pending)
        except Exception:
            def cancel_when_accepted(future):
                handle = future.result()
                if handle is not None and handle.accepted:
                    handle.cancel_goal_async()
            pending.add_done_callback(cancel_when_accepted)
            raise
        if not h.accepted:
            if not self.feedback_available() or self.hardware_epoch != epoch:
                raise ArmFeedbackInterrupted(label)
            raise RuntimeError('Arm trajectory rejected')
        result = h.get_result_async()
        try:
            self.until(lambda: result.done() or not self.feedback_available() or self.hardware_epoch != epoch,
                       deadline=None if self.field else ros_seconds(self)+120.)
        except Exception:
            if not result.done():
                h.cancel_goal_async()
            raise
        if not self.feedback_available() or self.hardware_epoch != epoch:
            if not result.done():
                h.cancel_goal_async()
                self.stop_pub.publish(String(data='stop'))
                self.until(result.done, abortable=False)
            raise ArmFeedbackInterrupted(label)
        r = result.result()
        if r.status != GoalStatus.STATUS_SUCCEEDED or r.result.error_code.val != 1:
            raise RuntimeError(f'{label}: execution failed {r.result.error_code.val} (action status {r.status})')
        if not self.field:self.settle(.4)
    def grip(self,position,effort=None,wait_for_motion=True):
        if self.real:
            self.grip_real(position, wait_for_motion)
            return
        requests = []
        for client,q in zip(self.grippers,[position,-position]):
            self.until(client.server_is_ready, deadline=None if self.field else ros_seconds(self)+5.)
            goal=GripperCommand.Goal();goal.command.position=float(q)
            goal.command.max_effort=self.cfg['max_effort'] if effort is None else effort
            requests.append(client.send_goal_async(goal))
        handles = [self.wait(request) for request in requests]
        if not all(handle.accepted for handle in handles):
            raise RuntimeError('Gripper goal rejected')
        if not wait_for_motion:
            return
        pending = [handle.get_result_async() for handle in handles]
        results = [self.wait(f, 30) for f in pending]
        if any(result.status != 4 for result in results):raise RuntimeError('Gripper failed')
        if not self.field:self.settle(.4)
    def grip_real(self, position, wait_for_motion):
        phase = self.phase
        self.await_arm_feedback(phase)
        from interbotix_xs_msgs.srv import RegisterValues, RobotInfo
        args = {'cmd_type': 'single', 'name': 'gripper'}
        info = self.call(RobotInfo, '/px100/get_robot_info', RobotInfo.Request(**args))
        if info.mode != 'position' or len(info.joint_lower_limits) != 1 or len(info.joint_upper_limits) != 1:
            raise RuntimeError('PX100 夹爪位置模式不可用')
        if not info.joint_lower_limits[0] - 1.e-6 <= position <= info.joint_upper_limits[0] + 1.e-6:
            raise RuntimeError(f'夹爪目标 {position:.3f} m 超出真机范围，需标定夹取物')
        for register, expected in [('Torque_Enable', 1), ('Hardware_Error_Status', 0)]:
            value = self.call(RegisterValues, '/px100/get_motor_registers',
                              RegisterValues.Request(reg=register, **args))
            if list(value.values) != [expected]:
                raise RuntimeError(f'夹爪 {register} 读回为 {list(value.values)}')
        # PX100 vendor horn/link geometry. Position mode takes horn radians.
        horn, link = .014, .024
        angle = math.asin((horn**2 + position**2 - link**2) / (2 * horn * position))
        self.real_gripper.publish(self.gripper_command_type(name='gripper', cmd=angle))
        if wait_for_motion:
            def close_enough():
                if self.joints is None:
                    return False
                positions = dict(zip(self.joints.name, self.joints.position))
                return abs(positions.get('left_finger', math.inf) - position) <= .001
            self.until(close_enough, deadline=ros_seconds(self)+5.)

    def run(self,op):
        self.busy=True
        try:
            if self.aborted:
                raise RuntimeError('Canceled')
            if self.field:
                self.run_field(op)
                return
            if op=='stow':self.arm(self.cfg['carry_joints'],'stowing');self.phase='carrying' if self.payload else 'stowed';return
            if self.target['frame']!='odom':raise RuntimeError('Target must be an observed odom pose')
            t=matrix(self.tf.lookup_transform('base_link','odom',Time()))
            target=self.target['objects'];box=t[:3,:3]@np.array(target['box']['position'])+t[:3,3]
            cube=t[:3,:3]@np.array(target['cube']['position'])+t[:3,3] if op=='pick' else box+np.array([-.05,0,.125])
            # Local collision geometry is frozen only while the stationary base operates.
            self.apply([self.object('station_box',box,[.15,.20,.22]),self.surrounding_walls()])
            if op=='pick':self.apply([self.object('pick_cube',cube,[.03]*3)])
            req=GetPlanningScene.Request(components=PlanningSceneComponents(components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX))
            acm=self.call(GetPlanningScene,'/get_planning_scene',req).scene.allowed_collision_matrix
            for n in ['pick_cube',*FINGERS]:
                if n not in acm.entry_names:
                    for row in acm.entry_values:row.enabled.append(False)
                    acm.entry_names.append(n);acm.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(acm.entry_names)))
            for finger in FINGERS:
                i,j=acm.entry_names.index('pick_cube'),acm.entry_names.index(finger);acm.entry_values[i].enabled[j]=acm.entry_values[j].enabled[i]=True
            allow=ApplyPlanningScene.Request();allow.scene.is_diff=True;allow.scene.allowed_collision_matrix=acm
            if not self.call(ApplyPlanningScene,'/apply_planning_scene',allow).success:raise RuntimeError('Touch policy failed')
            ee=cube-np.array([.0125,0,-.0015]);seed=[0,.112615889,.777799656,-.890415545]
            if op=='pick':
                self.grip(self.cfg['open'])
                self.arm(self.ik(ee-np.array([.045,0,0]),[0,-.17626,1.2292,-1.0529]),'pregrasp')
                self.arm(self.ik(ee,seed),'grasp');self.grip(self.cfg['squeeze']);self.settle(.5)
                if not self.touching():raise RuntimeError('No bilateral cube contact')
                fk=self.fk(self.joints);q=fk.orientation;r=Rotation.from_quat([q.x,q.y,q.z,q.w])
                offset=r.inv().apply(cube-np.array([fk.position.x,fk.position.y,fk.position.z]));self.payload=offset.tolist()
                attach=AttachedCollisionObject(link_name='px100/ee_gripper_link',touch_links=FINGERS)
                attach.object=self.object('pick_cube',offset,[.03]*3,'px100/ee_gripper_link');self.apply(attachment=attach)
                self.arm(self.ik(ee+np.array([0,0,self.cfg['lift']]),[0,-.1848,.5641,-.3793]),'lifting')
                if not self.touching():raise RuntimeError('Contact lost on lift')
                self.arm(self.cfg['carry_joints'],'carry_pose');self.settle(1.)
                if not self.touching():raise RuntimeError('Contact lost entering carry pose')
                self.phase='carrying'
            else:
                self.arm(self.ik(ee+np.array([0,0,.06]),[0,-.1848,.5641,-.3793]),'preplace')
                # Let the carried cube touch only the support during the final descent.
                acm.entry_names.append('station_box') if 'station_box' not in acm.entry_names else None
                for row in acm.entry_values:
                    while len(row.enabled)<len(acm.entry_names):row.enabled.append(False)
                while len(acm.entry_values)<len(acm.entry_names):acm.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(acm.entry_names)))
                i,j=acm.entry_names.index('pick_cube'),acm.entry_names.index('station_box');acm.entry_values[i].enabled[j]=acm.entry_values[j].enabled[i]=True
                allow.scene.allowed_collision_matrix=acm;self.call(ApplyPlanningScene,'/apply_planning_scene',allow)
                self.arm(self.ik(ee,seed),'placing');self.settle(.6);self.grip(self.cfg['open'])
                attach=AttachedCollisionObject(link_name='px100/ee_gripper_link');attach.object.id='pick_cube';attach.object.operation=CollisionObject.REMOVE
                self.apply(attachment=attach);self.payload=None
                self.apply([self.object('pick_cube',cube,[.03]*3)])
                self.arm(self.ik(ee-np.array([.05,0,0]),[0,-.17626,1.2292,-1.0529]),'retracting')
                self.arm(self.cfg['carry_joints'],'stowing');self.phase='released'
            remove=CollisionObject(id='station_box',operation=CollisionObject.REMOVE);self.apply([remove])
        except RedockRequired as error:
            self.error = str(error)
            self.phase = 'redock_required'
            self.get_logger().warn(self.error)
        except Exception as error:
            # execute_arm cancels its own MoveIt goal, including late acceptance.
            # Broadcasting stop here would also interrupt independent RViz motion.
            task = {'pick':'取物', 'pick_from_current':'取物', 'place':'放物',
                    'prepare':'取物准备', 'stow':'收臂'}.get(op, op)
            if self.aborted:
                self.phase, self.error = 'canceled', ''
                self.get_logger().info(f'{task}已取消')
            else:
                self.phase = 'failed'
                self.error = f'{task}未完成：{error}' if self.field else str(error)
                self.get_logger().error(self.error)
        finally:self.busy=False;self.publish()

    def field_object(self, center, rotation, frame='base_link'):
        obj = CollisionObject(id='field_workpiece', operation=CollisionObject.ADD)
        obj.header.frame_id = frame
        for z, size in WORKPIECE_PARTS:
            pose = Pose()
            p = center + rotation.apply([0, 0, z])
            pose.position.x, pose.position.y, pose.position.z = map(float, p)
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, rotation.as_quat())
            obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=size))
            obj.primitive_poses.append(pose)
        return obj

    def field_allow_contacts(self, pairs):
        request = GetPlanningScene.Request(components=PlanningSceneComponents(
            components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX))
        acm = self.call(GetPlanningScene, '/get_planning_scene', request).scene.allowed_collision_matrix
        for name in sorted({name for pair in pairs for name in pair}):
            if name not in acm.entry_names:
                for row in acm.entry_values:row.enabled.append(False)
                acm.entry_names.append(name)
                acm.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(acm.entry_names)))
        for a, b in pairs:
            i, j = acm.entry_names.index(a), acm.entry_names.index(b)
            acm.entry_values[i].enabled[j] = acm.entry_values[j].enabled[i] = True
        update = ApplyPlanningScene.Request()
        update.scene.is_diff = True
        update.scene.allowed_collision_matrix = acm
        if not self.call(ApplyPlanningScene, '/apply_planning_scene', update).success:
            raise RuntimeError('Field contact policy could not be sent to MoveIt')

    def set_front_boundary(self, center, normal, front):
        pose = Pose()
        quat = Rotation.from_euler('z', math.atan2(normal[1], normal[0])).as_quat()
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = quat
        self.apply([self.field_boundary_object(center, pose.orientation, normal, front,
                                               self.field['arm']['pregrasp_plane_clearance'])])
        self.pregrasp_boundary = normal, front

    def release_front_boundary(self):
        if self.pregrasp_boundary is not None:
            self.apply([CollisionObject(id=PREGRASP_BOUNDARY, operation=CollisionObject.REMOVE)],
                       abortable=False)
            self.pregrasp_boundary = None

    def pregrasp_candidates(self, level_pose, yaw, seed, failures):
        # Pitch changes only the approach. Preview the in-place rotation with
        # the workpiece front boundary still present before selecting a tilt.
        limit = self.field['arm']['pregrasp_pitch_limit_deg']
        level = level_pose.orientation
        orientation = Rotation.from_quat([level.x, level.y, level.z, level.w])
        pitches = [0.]
        for step in range(1, math.ceil(limit / 5.) + 1):
            tilt = min(5. * step, limit)
            pitches.extend((tilt, -tilt))
        for pitch in pitches:
            pose = deepcopy(level_pose)
            quat = (orientation * Rotation.from_euler('y', pitch, degrees=True)).as_quat()
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, quat)
            try:
                positions = self.field_pregrasp_joints(pose, yaw, seed)
                leveled = positions
                if pitch:
                    start = deepcopy(self.joints)
                    for name, value in zip(JOINTS, positions):
                        start.position[start.name.index(name)] = value
                    path = plan_field_cartesian(self, start, level_pose, 'leveling preview')
                    trajectory = path.joint_trajectory
                    endpoint = dict(zip(trajectory.joint_names, trajectory.points[-1].positions))
                    leveled = [endpoint[name] for name in JOINTS]
            except RuntimeError as exc:
                if self.aborted:
                    raise
                failures.append(f'pitch={pitch:+g}°: {exc}')
                continue
            yield positions, leveled, pitch

    def pick_candidate(self, center, rotation, recipe, up):
        failures = []
        mount = self.fk(self.joints, 'px100/shoulder_link').position
        forward = level_orientation(0., up).as_matrix()[:, 0]
        for height in recipe['visual_heights']:
            candidate = dict(recipe, grasp_height_offset=height)
            _, approach, _, _, _ = self.grasp_poses(center, candidate, up, rotation)
            near = np.array([approach.position.x, approach.position.y, approach.position.z])
            for retreat in recipe['base_insert_retreats']:
                point = near - retreat * forward
                approach.position.x, approach.position.y, approach.position.z = map(float, point)
                yaw = math.atan2(point[1]-mount.y, point[0]-mount.x)
                quat = level_orientation(yaw, up).as_quat()
                approach.orientation.x, approach.orientation.y, approach.orientation.z, approach.orientation.w = quat
                for q, _, pitch in self.pregrasp_candidates(approach, yaw, recipe['pregrasp_seed'], failures):
                    self.get_logger().info(f'Base insertion pregrasp: TCP x={point[0]:.3f}, pitch={pitch:+g}')
                    return candidate, q
        raise RedockRequired('No reachable base insertion pregrasp. ' + ' | '.join(failures))

    def station_translation(self, travel, phase):
        start = self.latest_transform('odom', 'base_link')
        axis = start[:2, 0].copy()
        axis /= np.linalg.norm(axis)
        target = start[:2, 3] + travel * axis
        token = str(self.get_clock().now().nanoseconds)
        self.phase = phase
        self.insert_request = dict(token=token, axis=axis.tolist(), direction=int(np.sign(travel)), goal=target.tolist())
        try:
            self.publish()
            self.until(lambda: self.insert_ack == token)
        finally:
            self.insert_request = None
            self.publish()
        return self.latest_transform('base_link', 'odom') @ start

    def grasp_joint_sample(self):
        return self.sdk_joints if self.real else self.joints

    def stable_grasp_sample(self):
        """Require a continuous, stationary window before using a wrist correction."""
        recipe = self.field['arm']
        window = round(recipe['grasp_wrist_stable_seconds'] * 1e9)
        span = recipe['grasp_wrist_stable_span']
        self.phase = 'grasp_wrist_settle'
        self.publish()
        samples = deque()
        previous = self.grasp_joint_sample()
        epoch = self.hardware_epoch
        while True:
            self.await_arm_feedback('grasp_wrist_settle')
            self.until(lambda: self.grasp_joint_sample() is not previous or not self.feedback_available())
            if not self.feedback_available():
                samples.clear()
                continue
            previous = self.grasp_joint_sample()
            stamp = Time.from_msg(previous.header.stamp).nanoseconds
            now = self.get_clock().now().nanoseconds
            received = time.monotonic_ns() if self.real else now
            q = dict(zip(previous.name, previous.position))
            angles = tuple(q.get(j, math.nan) for j in JOINTS)
            if not 0 <= now - stamp < 500_000_000 or not all(map(math.isfinite, angles)):
                samples.clear()
                continue
            if self.hardware_epoch != epoch or (samples and
                    (not 0 < stamp - samples[-1][0] < 500_000_000 or
                     not 0 <= received - samples[-1][1] < 500_000_000)):
                samples.clear()
            epoch = self.hardware_epoch
            samples.append((stamp, received, angles))
            # Keep the longest suffix in which no axis has drifted beyond the limit.
            while any(max(axis) - min(axis) >= span for axis in zip(*(s[2] for s in samples))):
                samples.popleft()
            if stamp - samples[0][0] >= window and received - samples[0][1] >= window:
                return previous

    def correct_grasp_wrist(self, positions, target_z, reference):
        limit = math.radians(self.field['arm']['grasp_wrist_limit_deg'])
        target = wrist_height_target(self.arm_model, positions, target_z, reference, limit)
        state = deepcopy(self.joints)
        for name in JOINTS:
            state.position[state.name.index(name)] = positions[name]
        self.require_stationary()
        epoch = self.hardware_epoch
        path = self.plan_arm([target], 'grasp_wrist', wrist_state=state)
        if not self.feedback_available() or self.hardware_epoch != epoch:
            raise ArmFeedbackInterrupted('grasp_wrist')
        self.get_logger().info(f"Grasp wrist correction {math.degrees(target - positions['wrist_angle']):+.3f} deg")
        self.execute_arm(path, 'grasp_wrist')

    def confirm_grasp_height(self, target_z):
        self.phase = 'grasp_rise_readback'
        self.publish()
        recipe = self.field['arm']
        tolerance = recipe['grasp_rise_tolerance']
        attempts = 0
        reference = None
        previous = self.grasp_joint_sample()
        after = self.get_clock().now().nanoseconds if self.real else 0
        last_angles = None
        while True:
            self.await_arm_feedback('grasp_rise_readback')
            self.until(lambda: self.grasp_joint_sample() is not previous or not self.feedback_available())
            if not self.feedback_available():
                continue
            previous = self.grasp_joint_sample()
            if self.real and Time.from_msg(previous.header.stamp).nanoseconds <= after:
                continue
            positions = dict(zip(previous.name, previous.position))
            angles = tuple(positions[joint] for joint in JOINTS)
            if angles != last_angles:
                # Equal encoder angles imply equal TCP height in base_link.
                height = self.fk(previous, sdk=self.real).position.z
                last_angles = angles
            if not self.feedback_available():
                continue
            if abs(height - target_z) < tolerance - 1.e-12:
                self.get_logger().info(f'Grasp rise confirmed: TCP z={height:.4f} m, target={target_z:.4f} m')
                return
            previous = self.stable_grasp_sample()
            positions = dict(zip(previous.name, previous.position))
            epoch = self.hardware_epoch
            height = self.fk(previous, sdk=self.real).position.z
            last_angles = None
            if not self.feedback_available() or self.hardware_epoch != epoch:
                continue
            self.get_logger().info(f'Settled grasp TCP z={height:.4f} m, target={target_z:.4f} m')
            if abs(height - target_z) < tolerance - 1.e-12:
                return
            if attempts >= recipe['grasp_wrist_attempts']:
                raise RuntimeError(f'腕关节补偿后高度仍偏差 {(height-target_z)*1000:+.1f} mm，未前插')
            if reference is None:
                reference = positions['wrist_angle']
            self.get_logger().info(f'Grasp rise height error {(height-target_z)*1000:+.2f} mm')
            try:
                self.correct_grasp_wrist(positions, target_z, reference)
                attempts += 1
            except ArmFeedbackInterrupted:
                pass  # Recompute from new feedback, never replay the previous wrist target.
            self.phase = 'grasp_rise_readback'
            self.publish()
            previous = self.grasp_joint_sample()
            after = self.get_clock().now().nanoseconds if self.real else 0
            last_angles = None

    def base_insert(self, center, rotation, travel, support, *, rise=0.):
        if travel <= 0.:
            raise RuntimeError('Insertion endpoint is behind the open fingers')
        self.release_front_boundary()
        if rise:
            self.phase = 'grasp_rise'
            self.publish()
            self.require_stationary()
            self.await_arm_feedback(self.phase)
            goal = self.fk(self.grasp_joint_sample(), sdk=self.real)
            goal.position.z += rise
            self.apply([support, self.field_object(center, rotation), self.surrounding_walls()])
            scaling = self.field['arm']['grasp_rise_scaling']
            self.cartesian_arm(goal, 'grasp_rise', scaling=scaling)
            self.confirm_grasp_height(goal.position.z)
            self.get_logger().info(f'Cartesian rise {rise*1000:.1f} mm completed; '
                                   f'requesting base advance {travel*1000:.1f} mm')
        change = self.station_translation(travel, 'base_insert')
        center = change[:3, :3] @ center + change[:3, 3]
        rotation = Rotation.from_matrix(change[:3, :3]) * rotation
        p = support.primitive_poses[0].position
        p.x, p.y, p.z = map(float, change[:3, :3] @ [p.x,p.y,p.z] + change[:3, 3])
        self.apply([support, self.surrounding_walls(), self.field_object(center, rotation)])
        return center, rotation

    def choose_pregrasp(self, pose, yaw, seed, *, level_goal=False):
        failures = []
        for positions, leveled, _ in self.pregrasp_candidates(pose, yaw, seed, failures):
            return leveled if level_goal else positions
        raise RuntimeError('No feasible prealignment: ' + ' | '.join(failures))

    def retreat_for_preset(self, center, rotation, support, recipe):
        # Project the OPEN jaws at the commanded joint pose onto the near face.
        axes = rotation.as_matrix()[:, :2]
        normal = axes[:, np.argmax(abs(center @ axes))].copy()
        normal *= np.sign(center @ normal)
        if normal[0] <= 0:
            raise ArmPlanUnavailable('取物面不在底盘倒车可让开的方向')
        joints = dict(zip(self.joints.name, self.joints.position))
        joints.update(zip(JOINTS, recipe['pregrasp_seed']))
        joints.update(left_finger=self.cfg['open'], right_finger=-self.cfg['open'])
        extent = self.arm_model.forward_extent(joints, normal, FINGERS)
        gap = workpiece_front(center, rotation, normal) - extent
        clearance = recipe['pregrasp_plane_clearance'] + recipe['preset_retreat_margin']
        retreat = max(0., (clearance - gap) / normal[0])
        self.get_logger().info(f'Preset clearance: gap={gap:.4f} m, retreat={retreat:.4f} m')
        if retreat == 0.:
            return center, rotation
        change = self.station_translation(-retreat, 'pregrasp_retreat')
        center = (change @ [*center, 1.])[:3]
        rotation = Rotation.from_matrix(change[:3, :3]) * rotation
        point = support.primitive_poses[0].position
        point.x, point.y, point.z = map(float, (change @ [point.x, point.y, point.z, 1.])[:3])
        self.apply([support, self.surrounding_walls()])
        return center, rotation

    def preset_visual_pickup(self, center, rotation, recipe, support, from_current):
        # A trajectory action can report success before the physical arm
        # reaches the preset. Do not derive a waist target from that pose.
        preset = np.asarray(recipe['pregrasp_seed'], dtype=float)
        tolerance = math.radians(3.)  # Real controller's configured goal tolerance.
        current = lambda: np.array([self.joints.position[self.joints.name.index(j)] for j in JOINTS])
        if not from_current or not np.all(np.abs(current() - preset) <= tolerance):
            self.arm(preset.tolist(), 'pregrasp')
            finished = ros_seconds(self)
            self.until(lambda: self.joint_time > finished)
        actual = current()
        error = np.abs(actual - preset)
        if not np.all(error <= tolerance):
            details = ', '.join(f'{joint}={math.degrees(delta):.1f}°' for joint, delta in zip(JOINTS, error))
            raise RuntimeError('实测关节未到预抓取位，不进入腰轴对正：' + details)
        self.get_logger().info('Pregrasp confirmed from joint feedback: ' + json.dumps(actual.tolist()))
        self.phase = 'vision_align'
        self.publish()
        if self.real is True:
            center, rotation, travel = self.visual_waist_servo(recipe)
            # The base only acknowledges once stopped. Use the propagated
            # target for lifting; do not require a second image before closing.
            return self.base_insert(center, rotation, travel, support,
                                    rise=recipe.get('grasp_rise', 0.))
        obs = self.fresh_jaw_observation()
        center = np.array(obs['center'])
        rotation = Rotation.from_euler('z', obs['yaw'])
        self.apply([self.field_object(center, rotation)])
        axes = rotation.as_matrix()[:, :2]
        normal = axes[:, np.argmax(abs(center @ axes))].copy()
        normal *= np.sign(center @ normal)
        self.set_front_boundary(center, normal, workpiece_front(center, rotation, normal))
        pivot = self.latest_transform('base_link', 'px100/shoulder_link')[:3, 3]
        current = self.joints.position[self.joints.name.index('waist')]
        rise = recipe.get('grasp_rise', 0.)
        goal, (travel, alpha, clearance) = plan_waist_insertion(
            center, rotation, obs, pivot, current, self.waist_limits,
            offset=recipe['grasp_tcp_offset'], rise=rise)
        self.get_logger().info(f'Stem insertion prediction: waist correction={math.degrees(goal-current):+.2f} deg, '
                               f'rise={rise*1000:.1f} mm, advance={travel*1000:.1f} mm, '
                               f'jaw yaw={math.degrees(alpha):+.2f} deg, clearance={clearance*1000:.1f} mm')
        if goal != current:
            self.arm([goal], 'vision_correct', waist_only=True)
        # The base stayed still. Keep the observed stem, even if a moving finger
        # now occludes it. Update both jaws from post-motion encoder feedback.
        finished = ros_seconds(self)
        self.until(lambda: self.joint_time > finished)
        frames = self.arm_model.transforms(dict(zip(self.joints.name, self.joints.position)))
        fingers = []
        for finger in obs['fingers']:
            frame = frames[finger['link']]
            change = frame @ np.linalg.inv(finger['transform'])
            points = np.asarray(finger['points']) @ change[:3,:3].T + change[:3,3]
            fingers.append(dict(transform=frame, points=points))
        tcp = frames[TCP]
        obs = dict(fingers=fingers, tcp_origin=tcp[:3,3], tcp_axis=tcp[:3,0])
        jaw = jaw_station(obs, recipe['grasp_tcp_offset'])
        travel, alpha, clearance = straight_grasp_plan(center, rotation, jaw, obs, rise=rise)
        final_jaw = jaw + np.array([travel, 0., rise])
        lateral_error = (center - final_jaw) @ [-math.sin(alpha), math.cos(alpha), 0.]
        stem_angle = math.degrees(math.acos(np.clip(
            np.asarray(obs['tcp_axis']) @ rotation.as_matrix()[:, 2], -1., 1.)))
        self.get_logger().info('Stem insertion readback: '
                               f'final lateral={lateral_error*1000:+.1f} mm, '
                               f'jaw-to-stem angle={stem_angle:.2f} deg, jaw-to-base yaw={math.degrees(alpha):+.2f} deg, '
                               f'stem clearance after {rise*1000:.1f} mm rise={clearance*1000:.1f} mm, '
                               f'advance={travel:.3f} m')
        if rise:
            return self.base_insert(center, rotation, travel, support, rise=rise)
        return self.base_insert(center, rotation, travel, support)

    def observe_grasp(self, message):
        observation = json.loads(message.data)
        if observation.get('finger_source') == 'rgbd':
            self.rgbd_grasp_observation = observation
        else:
            self.grasp_observation = observation

    def visual_waist_servo(self, recipe):
        phase = 'vision_align'
        rise = recipe.get('grasp_rise', 0.)
        self.require_stationary()
        self.phase = phase
        self.publish()
        self.get_logger().info(f'{phase}: waiting for fresh RGB-D tag and both fingers')
        while True:
            obs = self.fresh_jaw_observation(source='rgbd')
            center = np.asarray(obs['center'])
            rotation = Rotation.from_euler('z', obs['yaw'])
            jaw = jaw_station(obs, recipe['grasp_tcp_offset'])
            axis = np.asarray(obs['tcp_axis'][:2], dtype=float)
            axis_length = np.linalg.norm(axis)
            if axis_length <= 1.e-9:
                raise ArmPlanUnavailable('视觉对中：夹爪没有水平进给分量')
            axis = axis / axis_length
            if axis[0] <= 1.e-9:
                raise ArmPlanUnavailable('视觉对中：夹爪没有朝前')
            side = np.array([-axis[1], axis[0]])
            delta = center[:2] - jaw[:2]
            advance = float(delta @ axis / axis[0])
            error = (delta - [advance, 0.]) @ side
            self.get_logger().info(f'{phase}: image lateral={error*1000:+.1f} mm, '
                                   f'advance={advance*1000:.1f} mm, stamp={obs["stamp"]:.6f}')
            self.apply([self.field_object(center, rotation)])
            axes = rotation.as_matrix()[:, :2]
            normal = axes[:, np.argmax(abs(center @ axes))].copy()
            normal *= np.sign(center @ normal)
            self.set_front_boundary(center, normal, workpiece_front(center, rotation, normal))
            if abs(error) <= recipe['visual_waist_center_tolerance']:
                travel, _, _ = straight_grasp_plan(center, rotation, jaw, obs, rise=rise)
                return center, rotation, travel
            pivot = self.latest_transform('base_link', 'px100/shoulder_link')[:3, 3]
            current = self.joints.position[self.joints.name.index('waist')]
            goal, _ = plan_waist_insertion(center, rotation, obs, pivot, current,
                                          self.waist_limits, offset=recipe['grasp_tcp_offset'], rise=rise)
            correction = goal - current
            # Use bounded corrections with the active MoveIt collision scene.
            goal = current + float(np.clip(correction, -math.radians(2.), math.radians(2.)))
            if not self.waist_limits[0] <= goal <= self.waist_limits[1]:
                raise ArmPlanUnavailable('视觉对中：腰轴修正超过关节限位')
            self.get_logger().info(f'{phase}: commanding waist {math.degrees(goal-current):+.2f} deg')
            self.arm([goal], 'vision_correct', waist_only=True)
            finished = ros_seconds(self)
            self.until(lambda: self.joint_time > finished)
            self.phase = phase
            self.publish()

    def fresh_jaw_observation(self, *, source='tf'):
        after = ros_seconds(self)
        def matched():
            obs = self.rgbd_grasp_observation if source == 'rgbd' else self.grasp_observation
            return (obs and obs['stamp'] > after and obs['frame'] == 'base_link'
                    and obs.get('finger_source') == source
                    and [f['link'] for f in obs['fingers']] == list(FINGER_LINKS))
        self.until(matched)
        return self.rgbd_grasp_observation if source == 'rgbd' else self.grasp_observation

    def gimbal_move(self, operation):
        result = self.call(Trigger, '/course/gimbal/' + operation, Trigger.Request())
        if not result.success:
            raise RuntimeError(result.message)

    def visual_pickup(self, center, rotation, recipe, support, *, from_current=False):
        up = self.field_up()
        # Select the physical plate face seen by the base, independent of arm IK.
        def face(r, p):
            axes = r.as_matrix()[:, :2]
            idx = int(np.argmax(np.abs(p @ axes)))
            return axes[:, idx] * np.sign(p @ axes[:, idx])

        normal = face(rotation, center)
        self.set_front_boundary(center, normal, workpiece_front(center, rotation, normal))
        if self.surveyed_field:
            return self.preset_visual_pickup(center, rotation, recipe, support, from_current)
        candidate = recipe
        if not from_current:
            candidate, q = self.pick_candidate(center, rotation, recipe, up)
            self.arm(q, 'pregrasp')
        while True:
            self.phase = 'vision_align'
            self.publish()
            center, rotation, metrics = self.measured_alignment(normal, candidate)
            up = self.field_up()
            normal = face(rotation, center)
            front = workpiece_front(center, rotation, normal)
            self.set_front_boundary(center, normal, front)
            self.apply([self.field_object(center, rotation)])
            self.alignment = metrics
            self.publish()
            self.get_logger().info('Tag / TF alignment before insertion (mm): ' + ', '.join(
                f'{key}={value*1000:.1f}' for key,value in metrics.items()))
            if from_current or insertion_alignment_ok(metrics, recipe):
                return self.base_insert(center, rotation, metrics['travel'], support)
            # Correct from the actual TCP in the plate plane. With four axes,
            # lateral correction changes waist yaw and requires a new level IK.
            _, approach, _, _, _ = self.grasp_poses(center, candidate, up, rotation)
            current = self.fk(self.joints)
            tcp = np.array([current.position.x, current.position.y, current.position.z])
            side = np.cross(up, normal)
            side /= np.linalg.norm(side)
            lateral = metrics['lateral']
            dz = metrics['height']
            forward_bias = max(0., recipe['pregrasp_plane_clearance']+.002-metrics['front'])
            adjusted = tcp - side*lateral - up*dz - normal*forward_bias
            approach.position.x, approach.position.y, approach.position.z = adjusted
            mount = self.fk(self.joints, 'px100/shoulder_link').position
            yaw = math.atan2(adjusted[1]-mount.y, adjusted[0]-mount.x)
            quat = level_orientation(yaw, up).as_quat()
            approach.orientation.x, approach.orientation.y, approach.orientation.z, approach.orientation.w = quat
            seed = dict(zip(self.joints.name, self.joints.position))
            q = self.choose_pregrasp(approach, yaw, [seed[j] for j in JOINTS], level_goal=True)
            self.arm(q, 'vision_correct')

    def measured_alignment(self, normal, recipe):
        self.require_stationary()
        after = self.get_clock().now().nanoseconds/1e9
        def matched():
            obs = self.grasp_observation
            return (obs is not None and obs['stamp'] > after and obs['frame'] == 'base_link'
                    and obs.get('finger_source') == 'tf'
                    and [f['link'] for f in obs['fingers']] == list(FINGER_LINKS))
        self.until(matched)
        obs = self.grasp_observation
        p = np.array(obs['center'])
        rot = Rotation.from_euler('z', obs['yaw'])
        up = self.field_up()
        axis = rot.as_matrix()[:,:2]
        face_axis = axis[:, np.argmax(np.abs(normal @ axis))]
        face_axis *= np.sign(face_axis @ normal)
        front = workpiece_front(p, rot, face_axis)
        forward = level_orientation(0., up).as_matrix()[:, 0]
        travel = (p - np.asarray(obs['tcp_origin'])) @ forward - recipe['grasp_tcp_offset']
        metrics = alignment_metrics(*(f['points'] for f in obs['fingers']), p, face_axis, up,
                                    front, recipe['grasp_height_offset'], forward*travel)
        metrics['travel'] = float(travel)
        return p, rot, metrics

    def handoff_unreachable_pick(self, error, recipe):
        if not self.target.get('local_pick_realign'):
            raise error
        stamp = self.target['stamp']
        self.error = f'目标不可达：{error}'
        self.get_logger().warning(self.error)
        self.release_front_boundary()
        # Do not rotate the chassis with the open gripper extended at the workpiece.
        while True:
            try:
                self.arm(recipe['travel'], 'pickup_retry_stow')
                break
            except ArmPlanUnavailable as stow_error:
                self.error = f'目标不可达，等待安全收臂：{stow_error}'
                self.publish()
        self.pick_realign_stamp = stamp
        raise RedockRequired(f'目标不可达：{error}') from error

    def lower_placement(self):
        """Plan directly from the current carrying pose to the measured grasp."""
        self.require_stationary()
        self.arm(self.pick_record['grasp'], 'placing')
        finished = ros_seconds(self)
        self.until(lambda: self.joint_time > finished)

    def fresh_place_center(self):
        after = ros_seconds(self)
        station = np.asarray(self.target['objects']['bowl']['position'])
        def detected():
            obs = self.observation or {}
            bowl = obs.get('objects', {}).get('bowl')
            return (obs.get('frame') == 'odom' and obs['stamp'] > after and bowl is not None
                    and np.isfinite(bowl['position']).all()
                    and np.linalg.norm(np.asarray(bowl['position'][:2]) - station[:2])
                    < self.field['bowl']['diameter'])
        self.until(detected)
        point = self.observation['objects']['bowl']['position']
        return (self.latest_transform('base_link', 'odom') @ [*point, 1.])[:3]

    def align_place_waist(self, support, station_center=None):
        """Return the remaining forward distance after measured waist alignment."""
        self.require_stationary()
        visual = station_center is None
        self.phase = 'place_vision_align'
        self.publish()
        tolerance = self.field['arm']['visual_waist_center_tolerance']
        while True:
            center = self.fresh_place_center() if visual else station_center
            # The bowl centre comes from RGB-D. The carried item is referenced
            # to the actual gripper pose and its recorded offset from pickup.
            joints = dict(zip(self.joints.name, self.joints.position))
            frames = self.arm_model.transforms(joints)
            payload = (frames[TCP] @ [*self.payload, 1.])[:3]
            advance, error = map(float, center[:2] - payload[:2])
            if not math.isfinite(advance) or not math.isfinite(error):
                raise ArmPlanUnavailable('置物碗心或夹持物位置无效')
            point = support.primitive_poses[0].position
            point.x, point.y = map(float, center[:2])
            self.apply([support])
            self.get_logger().info(f'place_vision_align: bowl-to-payload lateral={error*1000:+.1f} mm, '
                                   f'advance={advance*1000:.1f} mm')
            if abs(error) <= tolerance:
                if advance <= 0.:
                    raise ArmPlanUnavailable(f'置物碗心不在夹持物前方，前插距离 {advance*1000:.1f} mm')
                return advance
            current = joints['waist']
            pivot = frames['px100/shoulder_link'][:3, 3]
            goal, _ = plan_waist_placement(center, payload, pivot, current, self.waist_limits)
            delta = float(np.clip(goal-current, -math.radians(2.), math.radians(2.)))
            self.arm([current+delta], 'place_waist', waist_only=True)
            finished = ros_seconds(self)
            self.until(lambda: self.joint_time > finished)
            self.phase = 'place_vision_align'
            self.publish()

    def run_field(self, op):
        from_current = op == 'pick_from_current'
        if from_current:
            op = 'pick'
        recipe = self.field['arm']
        squeeze = self.real_squeeze if self.real else recipe['squeeze']
        if op == 'prepare':
            if not self.pickup_prepared:
                self.arm(recipe['travel'], 'preparing')
                self.pickup_prepared = True
            self.phase = 'prepared'
            return
        if op == 'stow':
            self.pickup_prepared = False
            self.arm(recipe['travel'], 'stowing')
            self.phase = 'carrying' if self.payload else 'stowed'
            return
        if self.target.get('frame') != 'odom' or self.target.get('stage') != op:
            raise RuntimeError('Field target does not match the requested operation')
        if self.visual_grasp:
            self.gimbal_move('hold_view')
        transform = self.latest_transform('base_link', 'odom')
        key = 'workpiece' if op == 'pick' else 'bowl'
        target = self.target['objects'][key]
        visual_pick = self.visual_grasp and op == 'pick'
        center = (transform @ np.array([*target['position'], 1.]))[:3]
        bowl_height = self.field['bowl']['height']
        height = recipe.get('real_pick_support_collision_height', bowl_height) if self.real and op == 'pick' else bowl_height
        half_piece = self.field['marker']['workpiece_height'] / 2
        top = center.copy()
        if op == 'pick':top[2] -= half_piece
        support_pose = Pose()
        support_pose.position.x, support_pose.position.y, support_pose.position.z = map(
            float, top - np.array([0, 0, bowl_height - height / 2]))
        support_pose.orientation.w = 1.
        support = CollisionObject(id='field_support', operation=CollisionObject.ADD)
        support.header.frame_id = 'base_link'
        support.primitives = [SolidPrimitive(type=SolidPrimitive.CYLINDER,
                              dimensions=[height, self.field['bowl']['diameter'] / 2])]
        support.primitive_poses = [support_pose]
        self.apply([support, self.surrounding_walls()])
        self.field_allow_contacts([('field_workpiece', 'field_support')])
        if op == 'pick':
            heading = target['yaw'] + math.atan2(transform[1, 0], transform[0, 0])
            rotation = Rotation.from_euler('z', heading)
            if self.surveyed_field and visual_pick and not from_current:
                try:
                    center, rotation = self.retreat_for_preset(center, rotation, support, recipe)
                except ArmPlanUnavailable as error:
                    self.handoff_unreachable_pick(error, recipe)
            self.apply([self.field_object(center, rotation)])
            if self.surveyed_field or not from_current:
                self.grip(self.cfg['open'])
            self.alignment = None
            if visual_pick:
                try:
                    center, rotation = self.visual_pickup(center, rotation, recipe, support, from_current=from_current)
                except ArmPlanUnavailable as error:
                    if not self.surveyed_field:
                        raise
                    self.handoff_unreachable_pick(error, recipe)
            else:
                yaw, approach, grasp, normal, front = self.grasp_poses(
                    center, recipe, self.field_up(), rotation)
                self.set_front_boundary(center, normal, front)
                try:
                    positions = self.choose_pregrasp(approach, yaw, recipe['pregrasp_seed'])
                    self.arm(positions, 'pregrasp')
                    self.level_at_pregrasp()
                    self.field_insert(grasp, self.release_front_boundary)
                finally:
                    self.release_front_boundary()
            grasp_joints = dict(zip(self.joints.name, self.joints.position))
            record = dict(stamp=self.target['stamp'], distance=float(np.linalg.norm(center[:2])),
                          grasp=[grasp_joints[j] for j in JOINTS])
            self.grip(squeeze, wait_for_motion=False)
            self.get_logger().info(f"Open-loop close accepted: finger targets +/-{squeeze:.3f} m")
            fk = self.fk(self.joints)
            ee_rotation = Rotation.from_quat([fk.orientation.x, fk.orientation.y, fk.orientation.z, fk.orientation.w])
            ee_center = np.array([fk.position.x, fk.position.y, fk.position.z])
            offset = ee_rotation.inv().apply(center - ee_center)
            self.payload = offset.tolist()
            link = 'px100/ee_gripper_link'
            attachment = AttachedCollisionObject(link_name=link, touch_links=FINGERS)
            self.payload_rotation = ee_rotation.inv() * rotation
            attachment.object = self.field_object(offset, self.payload_rotation, link)
            self.apply(attachment=attachment)
            if visual_pick:
                lift_path = self.field_lift(recipe['lift_height'])
            else:
                lift_path = self.arm(recipe['lift'], 'lifting')
            lifted = dict(zip(self.joints.name, self.joints.position))
            record['lifted'] = [lifted[j] for j in JOINTS]
            self.pick_record = record
            self.get_logger().info('PICK_RECORD ' + json.dumps(record))
            carry_path = self.arm(recipe['travel'], 'carry_pose')
            self.pick_paths = (carry_path, lift_path)
            self.pickup_prepared = False
            if visual_pick:
                self.gimbal_move('home')
            self.phase = 'carrying'
        else:
            self.lower_placement()
            if self.real and self.visual_grasp:
                travel = self.align_place_waist(support)
            else:
                travel = self.align_place_waist(support, center)
            advance = self.station_translation(travel, 'place_insert')
            self.grip(self.cfg['open'], effort=recipe['opening_effort'])
            # Freeze the released object's pose before the chassis retreats.
            # MoveIt's planning frame moves with the base on this robot.
            base_from_gripper = self.latest_transform('base_link', TCP)
            released_center = base_from_gripper[:3, :3] @ self.payload + base_from_gripper[:3, 3]
            released_rotation = Rotation.from_matrix(base_from_gripper[:3, :3]) * self.payload_rotation
            attachment = AttachedCollisionObject(link_name='px100/ee_gripper_link')
            attachment.object = CollisionObject(id='field_workpiece', operation=CollisionObject.REMOVE)
            self.apply(attachment=attachment)
            self.payload = None
            self.pick_record = self.pick_paths = self.payload_rotation = None
            change = self.station_translation(-recipe['release_retreat_distance'], 'release_retreat')
            p = support.primitive_poses[0].position
            p.x, p.y, p.z = map(float, (change @ advance @ [p.x,p.y,p.z,1.])[:3])
            piece = self.field_object(change[:3, :3] @ released_center + change[:3, 3],
                                      Rotation.from_matrix(change[:3, :3]) * released_rotation)
            self.apply([support, piece, self.surrounding_walls()])
            self.arm(recipe['retract'], 'retracting')
            self.arm(recipe['travel'], 'stowing')
            if self.visual_grasp:
                self.gimbal_move('home')
            self.phase = 'released'
        self.apply([CollisionObject(id='field_support', operation=CollisionObject.REMOVE)])

def main():
    rclpy.init();n=Manipulation()
    try:
        while rclpy.ok():
            rclpy.spin_once(n,timeout_sec=.05)
            if n.request:
                op=n.request;n.request=None;n.run(op)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
