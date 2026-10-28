#!/usr/bin/env python3
"""Extend the observed outer-lap mission with sensor-driven stations and a bay detour."""
import json,math,time
from pathlib import Path
import numpy as np,yaml
from scipy.spatial import cKDTree
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist,Polygon,PolygonStamped
from nav_msgs.msg import Odometry,OccupancyGrid
from std_msgs.msg import String,UInt8
from std_srvs.srv import Trigger
from nav2_msgs.action import NavigateToPose
from rclpy.time import Time
from tony_slam_traffic.common import matrix,latched,publish_json,spin
from tony_slam_traffic.topological_mission import TopologicalMission
from tony_slam_traffic.topology_geometry import angle_difference,ObservedGrid
from tony_slam_traffic.footprint import swept_free
from tony_slam_arm.parking import observed_bay

class CourseMission(TopologicalMission):
    def __init__(self):
        super().__init__()
        share=Path(get_package_share_directory('tony_slam'));self.cfg=yaml.safe_load((share/'config/full_course.yaml').read_text())['mission']
        self.course_stage='outer';self.completed=[];self.observation=None;self.obs_time=0.;self.arm_state={};self.arm_time=0.
        self.station=None;self.operation=None;self.stage_time=0.;self.arm_future=None;self.speed=99.;self.odom_time=0.
        self.mode='hold';self.dock_command=Twist();self.direct_handle=None;self.direct_future=None;self.direct_result=None
        self.bay=None;self.reverse_origin=None;self.local_grid=None;self.local_time=0.;self.dock_samples=0;self.run_started=None
        self.local_pose_stamp=None;self.local_pose_received=0.
        self.control=self.create_publisher(String,'/course/control',10);self.course_state=self.create_publisher(String,'/course/state',latched())
        self.target_pub=self.create_publisher(String,'/course/target',latched());self.dock_pub=self.create_publisher(Twist,'/course/dock_cmd_vel',10)
        self.arm_clients={op:self.create_client(Trigger,'/course/arm/'+op) for op in ['pick','place','stow','cancel','confirm_place']}
        self.create_subscription(String,'/course/observations',self.observed,5)
        self.create_subscription(String,'/course/arm_state',self.arm_update,latched())
        self.create_subscription(Polygon,'/course/footprint',lambda m:setattr(self,'footprint',np.array([[p.x,p.y] for p in m.points])),10)
        self.create_subscription(Odometry,'/odometry/filtered',self.odometry,10)
        self.create_subscription(OccupancyGrid,'/local_costmap/costmap',self.costmap,latched())
        self.create_subscription(PolygonStamped,'/local_costmap/published_footprint',self.local_pose,10)
        self.create_timer(.05,self.heartbeat)
    def local_pose(self,m):
        self.local_pose_stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9;self.local_pose_received=time.monotonic()
    def local_pose_fresh(self):
        stamp=getattr(self,'local_pose_stamp',None)
        return stamp is not None and time.monotonic()-self.local_pose_received<.7 and -.2<self.get_clock().now().nanoseconds/1e9-stamp<.7
    def observed(self,m):self.observation=json.loads(m.data);self.obs_time=time.monotonic()
    def arm_update(self,m):self.arm_state=json.loads(m.data);self.arm_time=time.monotonic()
    def odometry(self,m):self.speed=abs(m.twist.twist.linear.x)+abs(m.twist.twist.angular.z);self.odom_time=time.monotonic()
    def costmap(self,m):
        o=m.info.origin;q=o.orientation;a=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        data=np.array(m.data).reshape(m.info.height,m.info.width)
        # Check the complete footprint against lethal cells; counting Nav2's
        # inscribed inflation again would inflate the robot twice during docking.
        self.local_grid=ObservedGrid(np.where(data>=100,100,np.where(data<0,-1,0)),m.info.resolution,[o.position.x,o.position.y],a);self.local_time=time.monotonic()
    def ready(self):
        return super().ready() and getattr(self,'arm_state',{}).get('ready',False) and time.monotonic()-getattr(self,'obs_time',0.)<1. and self.local_pose_fresh()
    def heartbeat(self):
        safe=self.active and time.monotonic()-self.arm_time<.6 and self.arm_state.get('phase')!='failed' and time.monotonic()-self.obs_time<1. and time.monotonic()-self.odom_time<.5 and self.local_pose_fresh()
        publish_json(self.control,{'mode':self.mode if safe else 'hold'})
        self.dock_pub.publish(self.dock_command if safe and self.mode=='dock' else Twist())
        publish_json(self.course_state,dict(stage=self.course_stage,completed=self.completed,operation=self.operation,
            mode=self.mode,arm=self.arm_state,station=self.station,bay=self.bay,message=self.message))
    def transition(self,stage):
        self.course_stage=stage;self.stage_time=self.get_clock().now().nanoseconds/1e9;self.dock_command=Twist()
        self.get_logger().info('COURSE '+stage)
    def fail(self,message):
        self.mode='hold';self.dock_command=Twist()
        if getattr(self,'direct_handle',None):self.direct_handle.cancel_goal_async()
        if hasattr(self,'arm_clients') and self.arm_clients['cancel'].service_is_ready():self.arm_clients['cancel'].call_async(Trigger.Request())
        super().fail(message)
    def cancel(self,q,r):
        self.fail('Course canceled; payload remains gripped');r.success=True;r.message=self.message;return r
    def pause_outer(self):
        p,a=self.pose();self.resume_pose=[*p.tolist(),a]
        self.mode='hold';self.control_pub.publish(UInt8(data=0));self.cancel_owned_goal();self.transition('drain_navigation')
    def uncertain(self,error):
        if self.course_stage=='outer':super().uncertain(error)
        else:self.fail('Station/parking observation or navigation failed: '+str(error))
    def observed_target(self,kind):
        if not self.observation or time.monotonic()-self.obs_time>.5:return None
        objects=self.observation['objects']
        if 'box' not in objects:return None
        cube_visible=kind=='pick' and 'cube' in objects
        target=objects['cube' if cube_visible else 'box'];t=matrix(self.tf.lookup_transform('base_link','odom',Time()))
        p=t[:3,:3]@np.array(target['position'])+t[:3,3]
        if not cube_visible:p[0]-=.05
        if p[0]<.15 or np.linalg.norm(p[:2])>self.cfg['station_search_range']:return None
        return p
    def dock_safe(self,command):
        if self.local_grid is None or time.monotonic()-self.local_time>1.:return False
        t=matrix(self.tf.lookup_transform('odom','base_link',Time()));p=t[:2,3];a=math.atan2(t[1,0],t[0,0])
        return swept_free(self.local_grid,self.footprint,p,a,np.empty((0,2)),turn=command.angular.z*.5,travel=command.linear.x*.5,padding=.006)
    def direct_goal(self,position,angle):
        from geometry_msgs.msg import PoseStamped
        pose=PoseStamped();pose.header.frame_id='map';pose.header.stamp=self.get_clock().now().to_msg();pose.pose.position.x=float(position[0]);pose.pose.position.y=float(position[1]);pose.pose.orientation.z=math.sin(angle/2);pose.pose.orientation.w=math.cos(angle/2)
        self.direct_future=self.nav.send_goal_async(NavigateToPose.Goal(pose=pose));self.mode='nav'
    def direct_done(self):
        if self.direct_future and self.direct_future.done():
            self.direct_handle=self.direct_future.result();self.direct_future=None
            if not self.direct_handle or not self.direct_handle.accepted:raise ValueError('Detour goal rejected')
            self.direct_result=self.direct_handle.get_result_async()
        if self.direct_result and self.direct_result.done():
            result=self.direct_result.result();self.direct_result=None;self.direct_handle=None
            if result.status!=4:raise ValueError('Detour navigation failed')
            return True
        return False
    def step(self):
        if not self.active:self.mode='hold';return
        if time.monotonic()-self.arm_time>1. or self.arm_state.get('phase')=='failed':
            self.fail('Arm feedback fault: '+str(self.arm_state.get('error','stale')));return
        if self.traffic.get('stop_required',True):
            self.mode='hold';self.dock_command=Twist();self.control_pub.publish(UInt8(data=0))
            self.stage_time+=self.tick_dt
            if self.course_stage=='outer':super().step()
            return
        stage=self.course_stage
        if stage=='outer':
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
        if self.get_clock().now().nanoseconds/1e9-self.stage_time>self.cfg['operation_timeout']:
            self.fail('Course stage timed out: '+stage);return
        if stage=='drain_navigation':
            if self.sending and self.sending.done():
                self.nav_handle=self.sending.result();self.sending=None
                if self.nav_handle and self.nav_handle.accepted:self.result=self.nav_handle.get_result_async();self.nav_handle.cancel_goal_async()
            if self.result is not None and not self.result.done():return
            self.result=self.nav_handle=self.sending=None;self.goal=None
            if self.speed>.01 or time.monotonic()-self.odom_time>.5:return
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
            cmd=Twist();cmd.angular.z=float(np.clip(1.5*angle,-self.cfg['docking_yaw_speed'],self.cfg['docking_yaw_speed']))
            if abs(angle)<.12:cmd.linear.x=float(np.clip(.5*error,-.025,self.cfg['docking_speed']))
            if not self.dock_safe(cmd):self.dock_command=Twist();self.message='Docking sweep blocked; holding';return
            self.dock_command=cmd
            if cube_confirmed and abs(error)<self.cfg['docking_tolerance'] and abs(p[1])<.006:
                self.dock_samples+=1
                if self.dock_samples>=3:self.mode='hold';self.transition('settle')
            else:self.dock_samples=0
        elif stage=='settle':
            self.mode='hold'
            if self.speed>.01 or time.monotonic()-self.odom_time>.5:return
            publish_json(self.target_pub,self.station)
            client=self.arm_clients[self.operation]
            if not client.service_is_ready():return
            self.arm_future=client.call_async(Trigger.Request());self.transition('manipulate')
        elif stage=='manipulate':
            self.mode='hold'
            if self.arm_future and self.arm_future.done():
                if not self.arm_future.result().success:self.fail(self.arm_future.result().message);return
                self.arm_future=None
            expected='carrying' if self.operation=='pick' else 'released'
            if self.arm_future is None and self.arm_state.get('phase')==expected and not self.arm_state.get('busy',True):
                if self.operation=='pick':self.completed.append(self.operation)
                self.reverse_origin=matrix(self.tf.lookup_transform('odom','base_link',Time()))[:2,3]
                self.transition('back_from_station')
        elif stage=='back_from_station':
            self.mode='dock';p=matrix(self.tf.lookup_transform('odom','base_link',Time()))[:2,3]
            if np.linalg.norm(p-self.reverse_origin)>.18:
                self.mode='hold';self.transition('verify_place' if self.operation=='place' else 'outer');return
            cmd=Twist();cmd.linear.x=-.035
            self.dock_command=cmd if self.dock_safe(cmd) else Twist()
        elif stage=='verify_place':
            self.mode='hold'
            if self.arm_future is not None:
                if not self.arm_future.done():return
                if self.arm_future.result().success:
                    self.completed.append('place');self.transition('outer')
                self.arm_future=None
            elif time.monotonic()-self.obs_time<.8:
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
                cmd=Twist();cmd.linear.x=-.035;cmd.angular.z=float(np.clip(angle_difference(self.bay['yaw'],a),-.15,.15))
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
        if hasattr(self,'course_stage') and self.course_stage!='outer':self.message='完整课程阶段：'+self.course_stage

if __name__=='__main__':spin(CourseMission)
