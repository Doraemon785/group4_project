#!/usr/bin/env python3
"""MoveIt/GripperCommand task adapter. Targets come from RGB-D, never Gazebo poses."""
import json,math,time
from copy import deepcopy
from pathlib import Path
import numpy as np,yaml,rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time
from tf2_ros import Buffer,TransformListener
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import GripperCommand
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from gazebo_msgs.msg import ContactsState
from nav_msgs.msg import Odometry,OccupancyGrid
from std_msgs.msg import String
from std_srvs.srv import Trigger
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.srv import GetMotionPlan,ApplyPlanningScene,GetPositionIK,GetPositionFK,GetPlanningScene
from moveit_msgs.msg import (CollisionObject,AttachedCollisionObject,Constraints,JointConstraint,
    PlanningSceneComponents,AllowedCollisionEntry)
from shape_msgs.msg import SolidPrimitive
from scipy.spatial.transform import Rotation
from tony_slam_traffic.common import matrix,latched,publish_json

JOINTS=['waist','shoulder','elbow','wrist_angle']
FINGERS=['px100/left_finger_link','px100/right_finger_link']
class Manipulation(Node):
    def __init__(self):
        super().__init__('course_manipulation')
        share=Path(get_package_share_directory('tony_slam'));self.cfg=yaml.safe_load((share/'config/full_course.yaml').read_text())['manipulation']
        self.tf=Buffer();self.listener=TransformListener(self.tf,self);self.joints=None;self.joint_time=0.;self.target=None;self.velocity=99.;self.odom_time=0.;self.map=None;self.map_time=0.
        self.contacts={'left':False,'right':False};self.contact_times={'left':0.,'right':0.};self.last_touch=0.;self.observation=None;self.observed_time=0.;self.payload=None;self.phase='ready';self.error='';self.request=None;self.busy=False;self.aborted=False
        self.pub=self.create_publisher(String,'/course/arm_state',latched());self.stop_pub=self.create_publisher(String,'/trajectory_execution_event',10)
        self.execute=ActionClient(self,ExecuteTrajectory,'/execute_trajectory')
        self.grippers=[ActionClient(self,GripperCommand,f'/px100/{s}_gripper/gripper_cmd') for s in ['left','right']]
        self.create_subscription(JointState,'/robot_joint_states',self.on_joints,20)
        self.create_subscription(Odometry,'/odometry/filtered',self.odom,20)
        self.create_subscription(String,'/course/target',lambda m:setattr(self,'target',json.loads(m.data)),latched())
        self.create_subscription(String,'/course/observations',self.observed,5)
        self.create_subscription(OccupancyGrid,'/map',self.mapped,latched())
        for side in self.contacts:
            self.create_subscription(ContactsState,f'/pick_demo/{side}_contacts',lambda m,s=side:self.contact(m,s),20)
        for operation in ['pick','place','stow']:
            self.create_service(Trigger,'/course/arm/'+operation,lambda q,r,op=operation:self.start(op,r))
        self.create_service(Trigger,'/course/arm/cancel',self.cancel)
        self.create_service(Trigger,'/course/arm/confirm_place',self.confirm_place)
        self.create_timer(.1,self.publish)
    def on_joints(self,m):self.joints=m;self.joint_time=time.monotonic()
    def odom(self,m):self.velocity=abs(m.twist.twist.linear.x)+abs(m.twist.twist.angular.z);self.odom_time=time.monotonic()
    def observed(self,m):self.observation=json.loads(m.data);self.observed_time=time.monotonic()
    def mapped(self,m):self.map=m;self.map_time=time.monotonic()
    def contact(self,m,s):self.contacts[s]=any('pick_cube' in x.collision1_name or 'pick_cube' in x.collision2_name for x in m.states);self.contact_times[s]=time.monotonic()
    def touching(self):return all(self.contacts.values()) and all(time.monotonic()-t<.5 for t in self.contact_times.values())
    def publish(self):
        if self.touching():self.last_touch=time.monotonic()
        if not self.busy and self.phase=='carrying' and time.monotonic()-self.last_touch>.4:
            self.phase='failed';self.error='Payload contact lost while carrying'
        publish_json(self.pub,dict(phase=self.phase,busy=self.busy,error=self.error,payload_offset=self.payload,
            contact=self.contacts,ready=self.joints is not None and time.monotonic()-self.joint_time<.5))
    def start(self,op,r):
        r.success=not self.busy and self.request is None and self.joints is not None
        if op=='pick' and self.payload is not None:r.success=False
        if op=='place' and self.payload is None:r.success=False
        if op!='stow' and self.target is None:r.success=False
        if r.success:self.request=op;self.phase='queued';self.error='';self.aborted=False
        r.message='Queued '+op if r.success else 'Arm busy, target missing or payload state incompatible';return r
    def cancel(self,q,r):self.aborted=True;self.stop_pub.publish(String(data='stop'));r.success=True;r.message='Arm stop requested; fingers remain engaged';return r
    def confirm_place(self,q,r):
        objects=(self.observation or {}).get('objects',{})
        r.success=False;r.message='Waiting for a fresh view of cube on the destination box'
        if self.busy or self.phase!='released' or time.monotonic()-self.observed_time>.8:return r
        if 'cube' not in objects or 'box' not in objects:return r
        c=np.array(objects['cube']['position']);b=np.array(objects['box']['position'])
        if abs(c[0]-b[0])<.11 and abs(c[1]-b[1])<.11 and abs(c[2]-b[2]-.125)<.02:
            r.success=True;r.message='Camera confirms cube resting on box';self.phase='placed';self.publish()
        return r
    def wait(self,f,timeout=45):
        end=time.monotonic()+timeout
        while rclpy.ok() and not f.done() and time.monotonic()<end:
            rclpy.spin_once(self,timeout_sec=.02)
            if self.aborted:raise RuntimeError('Canceled')
        if not f.done():raise TimeoutError('ROS operation timed out')
        return f.result()
    def call(self,kind,name,req):
        c=self.create_client(kind,name)
        try:
            if not c.wait_for_service(timeout_sec=10):raise TimeoutError(name)
            return self.wait(c.call_async(req))
        finally:self.destroy_client(c)
    def settle(self,seconds):
        end=self.get_clock().now().nanoseconds+int(seconds*1e9);wall=time.monotonic()+20
        while self.get_clock().now().nanoseconds<end and time.monotonic()<wall:
            rclpy.spin_once(self,timeout_sec=.02)
            if self.aborted:raise RuntimeError('Canceled')
    def object(self,name,center,size,frame='base_link'):
        obj=CollisionObject(id=name,operation=CollisionObject.ADD);obj.header.frame_id=frame
        pose=Pose();pose.position.x,pose.position.y,pose.position.z=map(float,center);pose.orientation.w=1.
        obj.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=size)];obj.primitive_poses=[pose];return obj
    def apply(self,objects=None,attachment=None):
        req=ApplyPlanningScene.Request();req.scene.is_diff=True;req.scene.robot_state.is_diff=True
        if objects:req.scene.world.collision_objects=objects
        if attachment:req.scene.robot_state.attached_collision_objects=[attachment]
        if not self.call(ApplyPlanningScene,'/apply_planning_scene',req).success:raise RuntimeError('Planning scene update failed')
    def surrounding_walls(self):
        """Extrude nearby observed SLAM wall cells for this stationary arm task.

        The course contains vertical walls reaching above the lidar. Their
        surveyed positions are never used; low supports are separate RGB-D shapes.
        """
        if self.map is None or time.monotonic()-self.map_time>5.:raise RuntimeError('Fresh SLAM map required for arm surroundings')
        m=self.map;r=m.info.resolution;y,x=np.where(np.array(m.data).reshape(m.info.height,m.info.width)>=65)
        p=np.c_[(x+.5)*r,(y+.5)*r,np.zeros(len(x))]
        o=m.info.origin;q=o.orientation;rotation=Rotation.from_quat([q.x,q.y,q.z,q.w])
        p=rotation.apply(p)+[o.position.x,o.position.y,o.position.z]
        t=matrix(self.tf.lookup_transform('base_link',m.header.frame_id,Time()));p=p@t[:3,:3].T+t[:3,3]
        p=p[np.linalg.norm(p[:,:2],axis=1)<.65]
        obj=CollisionObject(id='observed_walls',operation=CollisionObject.ADD);obj.header.frame_id='base_link'
        for point in p:
            pose=Pose();pose.position.x=float(point[0]);pose.position.y=float(point[1]);pose.position.z=.4;pose.orientation.w=1.
            obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[r+.01,r+.01,.8]));obj.primitive_poses.append(pose)
        if not len(p):obj.operation=CollisionObject.REMOVE
        return obj
    def fk(self,joints):
        req=GetPositionFK.Request(fk_link_names=['px100/ee_gripper_link']);req.header.frame_id='base_link';req.robot_state.joint_state=joints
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
    def arm(self,values,label):
        self.phase=label;self.publish()
        if self.velocity>.015 or time.monotonic()-self.odom_time>.5:raise RuntimeError('Base must be stationary with fresh odometry')
        req=GetMotionPlan.Request();p=req.motion_plan_request;p.group_name='arm';p.pipeline_id='ompl';p.planner_id='RRTConnectkConfigDefault'
        p.start_state.joint_state=self.joints;p.allowed_planning_time=5.;p.num_planning_attempts=5
        p.max_velocity_scaling_factor=self.cfg['velocity_scaling'];p.max_acceleration_scaling_factor=self.cfg['velocity_scaling']
        p.goal_constraints=[Constraints(joint_constraints=[JointConstraint(joint_name=n,position=float(v),tolerance_above=.002,tolerance_below=.002,weight=1.) for n,v in zip(JOINTS,values)])]
        plan=self.call(GetMotionPlan,'/plan_kinematic_path',req).motion_plan_response
        if plan.error_code.val!=1:raise RuntimeError(f'{label}: planning failed {plan.error_code.val}')
        if not self.execute.wait_for_server(timeout_sec=5):raise RuntimeError('ExecuteTrajectory unavailable')
        h=self.wait(self.execute.send_goal_async(ExecuteTrajectory.Goal(trajectory=plan.trajectory)))
        if not h.accepted:raise RuntimeError('Arm trajectory rejected')
        r=self.wait(h.get_result_async(),120)
        if r.result.error_code.val!=1:raise RuntimeError(f'{label}: execution failed {r.result.error_code.val}')
        self.settle(.4)
    def grip(self,position):
        handles=[]
        for client,q in zip(self.grippers,[position,-position]):
            if not client.wait_for_server(timeout_sec=5):raise RuntimeError('Gripper unavailable')
            goal=GripperCommand.Goal();goal.command.position=float(q);goal.command.max_effort=self.cfg['max_effort']
            h=self.wait(client.send_goal_async(goal))
            if not h.accepted:raise RuntimeError('Gripper goal rejected')
            handles.append(h)
        if any(self.wait(h.get_result_async(),30).status!=4 for h in handles):raise RuntimeError('Gripper failed')
        self.settle(.4)
    def run(self,op):
        self.busy=True
        try:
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
        except Exception as error:self.error=str(error);self.phase='failed';self.get_logger().error(self.error);self.stop_pub.publish(String(data='stop'))
        finally:self.busy=False;self.publish()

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
