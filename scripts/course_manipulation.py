#!/usr/bin/env python3
"""MoveIt/GripperCommand task adapter. Targets come from RGB-D, never Gazebo poses."""
import json,math
from copy import deepcopy
from pathlib import Path
import numpy as np,yaml,rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import GripperCommand
from builtin_interfaces.msg import Duration, Time as TimeMsg
from geometry_msgs.msg import Pose
from sensor_msgs.msg import Imu, JointState
from gazebo_msgs.msg import ContactsState
from nav_msgs.msg import Odometry,OccupancyGrid
from std_msgs.msg import String
from std_srvs.srv import Trigger
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.srv import (GetCartesianPath,GetMotionPlan,ApplyPlanningScene,GetPositionIK,
                            GetPositionFK,GetPlanningScene)
from moveit_msgs.msg import (CollisionObject,AttachedCollisionObject,Constraints,JointConstraint,
    PlanningSceneComponents,AllowedCollisionEntry)
from shape_msgs.msg import SolidPrimitive
from scipy.spatial.transform import Rotation
from tony_slam_arm.finger_vision import FINGER_LINKS, alignment_metrics, insertion_alignment_ok
from tony_slam_arm.geometry import CollisionModel
from tony_slam_traffic.common import ros_seconds, matrix,latched,publish_json

JOINTS=['waist','shoulder','elbow','wrist_angle']
FINGERS=['px100/left_finger_link','px100/right_finger_link']
TCP = 'px100/ee_gripper_link'
PREGRASP_BOUNDARY = 'field_pregrasp_boundary'
WORKPIECE_PARTS = ((-.0225, (.05, .05, .005)), (0., (.01, .01, .04)),
                   (.0225, (.05, .05, .005)))


class RedockRequired(RuntimeError):
    pass


def plan_field_cartesian(arm, joints, goal, phase, *, preview=False):
    request = GetCartesianPath.Request(group_name='arm', link_name=TCP,
                                       waypoints=[goal], max_step=.002,
                                       avoid_collisions=True)
    request.header.frame_id = 'base_link'
    request.start_state.joint_state = joints
    request.max_velocity_scaling_factor = arm.cfg['velocity_scaling']
    request.max_acceleration_scaling_factor = arm.cfg['velocity_scaling']
    service = '/course/preview_insertion' if preview else '/compute_cartesian_path'
    result = arm.call(GetCartesianPath, service, request)
    if result.error_code.val != 1 or result.fraction < 1.:
        raise RuntimeError(f'{phase}: collision-free Cartesian path incomplete '
                           f'({result.fraction:.1%}, code {result.error_code.val})')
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
        self.visual_grasp = self.declare_parameter('visual_grasp', False).value
        self.pick_paths = None
        self.grasp_observation = None
        self.alignment = None
        self.pickup_prepared = False
        self.pick_record = None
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
            self.arm_links = {link for link, *_ in self.arm_model.shapes if link.startswith('px100/')}
            forward = np.array([1., 0., 0.])
            self.finger_reach = (self.arm_model.forward_extent({}, forward, FINGERS)
                                 - self.arm_model.transforms({})[TCP][0, 3])
            self.pregrasp_boundary = None
            self.pregrasp_violation = None
            self.create_subscription(Imu, '/imu/data', self.on_imu, qos_profile_sensor_data)
        self.insert_request = None
        self.insert_ack = None
        if self.visual_grasp:
            self.create_subscription(String, '/course/base_insert_done',
                lambda msg: setattr(self, 'insert_ack', msg.data), 5)
            self.create_subscription(String, '/course/grasp_observation',
                lambda msg: setattr(self, 'grasp_observation', json.loads(msg.data)), 2)
        self.create_subscription(String,'/course/target',lambda m:setattr(self,'target',json.loads(m.data)),latched())
        self.create_subscription(String,'/course/observations',self.observed,5)
        self.create_subscription(OccupancyGrid,'/map',self.mapped,latched())
        for side in self.contacts:
            self.create_subscription(ContactsState,f'/pick_demo/{side}_contacts',lambda m,s=side:self.contact(m,s),20)
        operations = ['pick','place','stow'] + (['prepare'] if self.visual_grasp else [])
        for operation in operations:
            self.create_service(Trigger,'/course/arm/'+operation,lambda q,r,op=operation:self.start(op,r))
        self.create_service(Trigger,'/course/arm/cancel',self.cancel)
        self.create_service(Trigger,'/course/arm/confirm_place',self.confirm_place)
        self.create_timer(.1,self.publish)
    def on_joints(self,m):
        self.joints=m;self.joint_time=ros_seconds(self)
        if self.field and self.pregrasp_boundary is not None and self.pregrasp_violation is None:
            normal, front = self.pregrasp_boundary
            positions = dict(zip(m.name, m.position))
            if all(name in positions for name in JOINTS + ['left_finger', 'right_finger']):
                extent = self.arm_model.forward_extent(positions, normal, self.arm_links)
                if extent >= front - .001:
                    self.pregrasp_violation = (
                        f'pregrasp: measured arm too close to the workpiece front plane '
                        f'({1000 * (extent - front):+.1f} mm)')
                    self.stop_pub.publish(String(data='stop'))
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
        publish_json(self.pub,dict(phase=self.phase,busy=self.busy,error=self.error,payload_offset=self.payload,
            target_stamp=(self.target or {}).get('stamp') if self.field else None,
            pick_record=self.pick_record,base_insert=self.insert_request,pickup_prepared=self.pickup_prepared,alignment=self.alignment,contact=self.contacts,ready=self.joints is not None and ros_seconds(self)-self.joint_time<.5))
    def start(self,op,r):
        r.success=not self.busy and self.request is None and self.joints is not None
        if op in ('pick','prepare') and self.payload is not None:r.success=False
        if op=='place' and self.payload is None:r.success=False
        if op not in ('stow','prepare') and self.target is None:r.success=False
        if r.success:self.request=op;self.phase='queued';self.error='';self.aborted=False
        r.message='Queued '+op if r.success else 'Arm busy, target missing or payload state incompatible';return r
    def cancel(self,q,r):self.aborted=True;self.stop_pub.publish(String(data='stop'));r.success=True;r.message='Arm stop requested; fingers remain engaged';return r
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
            if abortable and self.field and self.pregrasp_violation:raise RuntimeError(self.pregrasp_violation)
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
    def fk(self,joints,link=TCP):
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
        self.execute_arm(plan_field_cartesian(self, joints, goal, 'leveling'), 'leveling')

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
        self.execute_arm(plan_field_cartesian(self, joints, goal, 'grasp'), 'grasp')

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
        trajectory = plan_field_cartesian(self, joints, goal, 'lifting')
        self.execute_arm(trajectory, 'lifting')
        return trajectory

    def require_stationary(self):
        self.until(lambda: self.velocity <= .015 and ros_seconds(self)-self.odom_time <= .5)

    def arm(self,values,label):
        self.phase=label;self.publish()
        req=GetMotionPlan.Request();p=req.motion_plan_request;p.group_name='arm';p.pipeline_id='ompl';p.planner_id='RRTConnectkConfigDefault'
        p.start_state.joint_state=self.joints;p.allowed_planning_time=5.;p.num_planning_attempts=5
        p.max_velocity_scaling_factor=self.cfg['velocity_scaling'];p.max_acceleration_scaling_factor=self.cfg['velocity_scaling']
        p.goal_constraints=[Constraints(joint_constraints=[JointConstraint(joint_name=n,position=float(v),tolerance_above=.002,tolerance_below=.002,weight=1.) for n,v in zip(JOINTS,values)])]
        plan=self.call(GetMotionPlan,'/plan_kinematic_path',req).motion_plan_response
        if plan.error_code.val!=1:raise RuntimeError(f'{label}: planning failed {plan.error_code.val}')
        self.execute_arm(plan.trajectory, label)
        return plan.trajectory

    def execute_arm(self, trajectory, label):
        self.until(self.execute.server_is_ready, deadline=None if self.field else ros_seconds(self)+5.)
        h=self.wait(self.execute.send_goal_async(ExecuteTrajectory.Goal(trajectory=trajectory)))
        if not h.accepted:raise RuntimeError('Arm trajectory rejected')
        result = h.get_result_async()
        r=self.wait(result,120)
        if r.result.error_code.val!=1:raise RuntimeError(f'{label}: execution failed {r.result.error_code.val}')
        if not self.field:self.settle(.4)
    def grip(self,position,effort=None,wait_for_motion=True):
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
    def run(self,op):
        self.busy=True
        try:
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
            self.phase = 'canceled' if self.aborted else 'failed'
            task = {'pick':'取物', 'place':'放物', 'prepare':'取物准备', 'stow':'收臂'}.get(op, op)
            self.error = f'{task}未完成：{error}' if self.field else str(error)
            self.get_logger().error(self.error)
            self.stop_pub.publish(String(data='stop'))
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
            self.pregrasp_violation = None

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
                if self.aborted or self.pregrasp_violation:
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
        token = str(self.get_clock().now().nanoseconds)
        self.insert_request = dict(token=token, axis=axis.tolist(), direction=int(np.sign(travel)),
                                   goal=(start[:2, 3] + travel * axis).tolist())
        self.phase = phase
        self.publish()
        try:
            self.until(lambda: self.insert_ack == token)
        finally:
            self.insert_request = None
            self.publish()
        return self.latest_transform('base_link', 'odom') @ start

    def base_insert(self, center, rotation, travel, support):
        if travel <= 0.:
            raise RuntimeError('Insertion endpoint is behind the open fingers')
        self.release_front_boundary()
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

    def visual_pickup(self, center, rotation, recipe, support):
        up = self.field_up()
        # Select the physical plate face seen by the base, independent of arm IK.
        def face(r, p):
            axes = r.as_matrix()[:, :2]
            idx = int(np.argmax(np.abs(p @ axes)))
            return axes[:, idx] * np.sign(p @ axes[:, idx])

        normal = face(rotation, center)
        self.set_front_boundary(center, normal, workpiece_front(center, rotation, normal))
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
            if insertion_alignment_ok(metrics, recipe):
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
        state = dict(zip(self.joints.name,self.joints.position))
        if (metrics['front'] < .001 or
                self.arm_model.forward_extent(state, face_axis, self.arm_links) >= front-.001):
            raise RuntimeError('Visual prealignment reached the front-plane stop margin')
        return p, rot, metrics

    def run_field(self, op):
        recipe = self.field['arm']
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
        transform = self.latest_transform('base_link', 'odom')
        key = 'workpiece' if op == 'pick' else 'bowl'
        target = self.target['objects'][key]
        visual_pick = self.visual_grasp and op == 'pick'
        center = (transform @ np.array([*target['position'], 1.]))[:3]
        height = self.field['bowl']['height']
        half_piece = self.field['marker']['workpiece_height'] / 2
        top = center.copy()
        if op == 'pick':top[2] -= half_piece
        support_pose = Pose()
        support_pose.position.x, support_pose.position.y, support_pose.position.z = map(
            float, top - np.array([0, 0, height / 2]))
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
            self.apply([self.field_object(center, rotation)])
            self.grip(self.cfg['open'])
            self.alignment = None
            if visual_pick:
                center, rotation = self.visual_pickup(center, rotation, recipe, support)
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
            base_from_odom = self.latest_transform('base_link', 'odom')
            bowl = self.target['objects'].get('bowl')
            if bowl is None:
                raise RuntimeError('本次抓取缺少取物台中心观测')
            bowl_base = base_from_odom @ [*bowl['position'], 1.]
            grasp_joints = dict(zip(self.joints.name, self.joints.position))
            record = dict(stamp=self.target['stamp'], distance=float(np.linalg.norm(bowl_base[:2])),
                          grasp=[grasp_joints[j] for j in JOINTS])
            self.grip(recipe['squeeze'], wait_for_motion=False)
            self.get_logger().info(f"Open-loop close accepted: finger targets +/-{recipe['squeeze']:.3f} m")
            fk = self.fk(self.joints)
            ee_rotation = Rotation.from_quat([fk.orientation.x, fk.orientation.y, fk.orientation.z, fk.orientation.w])
            ee_center = np.array([fk.position.x, fk.position.y, fk.position.z])
            offset = ee_rotation.inv().apply(center - ee_center)
            self.payload = offset.tolist()
            link = 'px100/ee_gripper_link'
            attachment = AttachedCollisionObject(link_name=link, touch_links=FINGERS)
            attachment.object = self.field_object(offset, ee_rotation.inv() * rotation, link)
            self.apply(attachment=attachment)
            if visual_pick:
                lift_path = self.field_lift(recipe['lift_height'])
            else:
                lift_path = self.arm(recipe['lift'], 'lifting')
            lifted = dict(zip(self.joints.name, self.joints.position))
            record['lifted'] = [lifted[j] for j in JOINTS]
            self.pick_record = record
            self.get_logger().info('PICK_RECORD ' + json.dumps(record))
            if visual_pick:
                self.pickup_prepared = False
                self.phase = 'recenter_before_stow'
                self.publish()
                home = self.call(Trigger, '/course/gimbal/home', Trigger.Request())
                if not home.success:raise RuntimeError('Camera return failed: '+home.message)
            carry_path = self.arm(recipe['travel'], 'carry_pose')
            self.pick_paths = (carry_path, lift_path)
            self.phase = 'carrying'
        else:
            carry_path, lift_path = self.pick_paths
            for path, phase in ((carry_path, 'preplace'), (lift_path, 'placing')):
                self.phase = phase
                self.publish()
                self.execute_arm(reverse_arm_trajectory(path), phase)
            self.grip(self.cfg['open'], effort=recipe['opening_effort'])
            attachment = AttachedCollisionObject(link_name='px100/ee_gripper_link')
            attachment.object = CollisionObject(id='field_workpiece', operation=CollisionObject.REMOVE)
            self.apply(attachment=attachment)
            self.payload = None
            self.pick_record = self.pick_paths = None
            change = self.station_translation(-recipe['release_retreat_distance'], 'release_retreat')
            p = support.primitive_poses[0].position
            p.x, p.y, p.z = map(float, change[:3, :3] @ [p.x,p.y,p.z] + change[:3, 3])
            self.apply([support, self.surrounding_walls()])
            self.arm(recipe['retract'], 'retracting')
            self.arm(recipe['travel'], 'stowing')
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
