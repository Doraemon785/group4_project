#!/usr/bin/env python3
"""Fixed-scene pick using MoveIt and official force controllers; no Gazebo attachment."""
from copy import deepcopy
import json
import math
from pathlib import Path
import time
import yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from control_msgs.action import GripperCommand
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from gazebo_msgs.msg import ContactsState
from gazebo_msgs.srv import GetEntityState
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, Constraints, JointConstraint
from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan, GetPositionFK
from sensor_msgs.msg import JointState
from rcl_interfaces.srv import GetParameters
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from std_srvs.srv import Trigger


class PickTask(Node):
    def __init__(self):
        super().__init__('gazebo_pick_task')
        self.declare_parameter('config_file','')
        self.declare_parameter('report_file','/tmp/tony_pick_result.json')
        self.declare_parameter('autostart',True)
        self.config=yaml.safe_load(Path(self.get_parameter('config_file').value).read_text())
        self.joints=None;self.contacts={'left':[],'right':[]};self.contact_counts={'left':0,'right':0}
        self.create_subscription(JointState,'/px100/joint_states',lambda m:setattr(self,'joints',m),20)
        for side in self.contacts:
            self.create_subscription(ContactsState,f'/pick_demo/{side}_contacts',
                lambda m,s=side:self.on_contact(s,m),20)
        self.pub=self.create_publisher(String,'/pick_demo/status',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.left=ActionClient(self,GripperCommand,'/px100/left_gripper/gripper_cmd')
        self.right=ActionClient(self,GripperCommand,'/px100/right_gripper/gripper_cmd')
        self.execute=ActionClient(self,ExecuteTrajectory,'/execute_trajectory')
        self.requested=self.get_parameter('autostart').value;self.running=False;self.finished=False
        self.create_service(Trigger,'/pick_demo/start',self.start)
        self.report={'physical_contact_grasp':True,'gazebo_fixed_joint_attachment_used':False,
                     'stages':[],'config':self.config}
        self.status('Waiting for Gazebo controllers')

    def start(self,request,response):
        response.success=not (self.running or self.finished)
        response.message='Pick requested' if response.success else 'Restart the fixture to reset the physical scene'
        if response.success:self.requested=True
        return response

    def on_contact(self,side,msg):
        self.contacts[side]=[x for x in msg.states if 'pick_cube' in x.collision1_name or 'pick_cube' in x.collision2_name]
        self.contact_counts[side]+=len(self.contacts[side])

    def status(self,text):
        self.pub.publish(String(data=text));self.get_logger().info(text)

    def spin(self,seconds):
        end=time.monotonic()+seconds
        while rclpy.ok() and time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.01)

    def wait(self,future,timeout=60):
        rclpy.spin_until_future_complete(self,future,timeout_sec=timeout)
        if not future.done():raise TimeoutError('ROS request timed out')
        return future.result()

    def call(self,kind,name,request):
        client=self.create_client(kind,name)
        try:
            if not client.wait_for_service(timeout_sec=40):raise TimeoutError(name)
            return self.wait(client.call_async(request))
        finally:self.destroy_client(client)

    def entity(self,name):
        request=GetEntityState.Request(name=name,reference_frame='world')
        result=self.call(GetEntityState,'/pick_demo/get_entity_state',request)
        if not result.success:raise RuntimeError('Entity unavailable: '+name)
        return result.state

    def scene(self,objects=None,attached=None):
        req=ApplyPlanningScene.Request();req.scene.is_diff=True;req.scene.robot_state.is_diff=True
        if objects:req.scene.world.collision_objects=objects
        if attached:req.scene.robot_state.attached_collision_objects=attached
        if not self.call(ApplyPlanningScene,'/apply_planning_scene',req).success:raise RuntimeError('Scene update failed')

    def shape(self,name,pose,size):
        result=CollisionObject(id=name,operation=CollisionObject.ADD)
        result.header.frame_id='world';result.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=size)]
        result.primitive_poses=[pose];return result

    def grip(self,position):
        handles=[]
        for client,value in [(self.left,position),(self.right,-position)]:
            if not client.wait_for_server(timeout_sec=20):raise TimeoutError('Gripper controller not ready')
            goal=GripperCommand.Goal();goal.command.position=float(value)
            goal.command.max_effort=float(self.config['gripper']['max_effort'])
            handle=self.wait(client.send_goal_async(goal))
            if not handle.accepted:raise RuntimeError('Gripper rejected command')
            handles.append(handle)
        results=[self.wait(h.get_result_async(),30) for h in handles]
        if any(r.status!=4 for r in results):raise RuntimeError('Gripper action failed: '+str(results))
        self.spin(.3)
        return [{'position':r.result.position,'effort':r.result.effort,'stalled':r.result.stalled,
                 'reached_goal':r.result.reached_goal} for r in results]

    def arm(self,name):
        self.status('Planning '+name)
        request=GetMotionPlan.Request();req=request.motion_plan_request
        req.group_name='arm';req.pipeline_id='ompl';req.planner_id='RRTConnectkConfigDefault'
        req.start_state.joint_state=self.joints
        req.allowed_planning_time=5.;req.num_planning_attempts=5
        req.max_velocity_scaling_factor=.12;req.max_acceleration_scaling_factor=.12
        constraint=Constraints()
        for joint,value in zip(['waist','shoulder','elbow','wrist_angle'],self.config['arm_targets'][name]):
            constraint.joint_constraints.append(JointConstraint(joint_name=joint,position=float(value),
                tolerance_above=.002,tolerance_below=.002,weight=1.))
        req.goal_constraints=[constraint]
        plan=self.call(GetMotionPlan,'/plan_kinematic_path',request).motion_plan_response
        if plan.error_code.val!=1:raise RuntimeError(f'{name} planning failed: {plan.error_code.val}')
        if not self.execute.wait_for_server(timeout_sec=20):raise TimeoutError('MoveIt execution not ready')
        handle=self.wait(self.execute.send_goal_async(ExecuteTrajectory.Goal(trajectory=plan.trajectory)))
        if not handle.accepted:raise RuntimeError('MoveIt execution rejected')
        result=self.wait(handle.get_result_async(),120)
        if result.result.error_code.val!=1:raise RuntimeError(f'{name} execution failed: {result.result.error_code.val}')
        self.spin(.5);self.report['stages'].append(name)

    def run(self):
        self.running=True
        try:
            deadline=time.monotonic()+90
            while time.monotonic()<deadline:
                controllers=self.call(ListControllers,'/px100/controller_manager/list_controllers',ListControllers.Request()).controller
                if self.joints and len([x for x in controllers if x.state=='active'])==4:break
                self.spin(.2)
            else:raise TimeoutError('Controllers/joint feedback not ready')
            hw=self.call(ListHardwareComponents,'/px100/controller_manager/list_hardware_components',ListHardwareComponents.Request()).component
            description=self.call(GetParameters,'/robot_state_publisher/get_parameters',
                GetParameters.Request(names=['robot_description'])).values[0].string_value
            import xml.etree.ElementTree as ET
            plugin=ET.fromstring(description).findtext('ros2_control/hardware/plugin')
            # Classic0.4.10 can leave class_type empty when importing its system.
            # Verify the physical plugin in the live description as well as the component.
            if len(hw)!=1 or hw[0].name!='GazeboPickSystem' or plugin!='gazebo_ros2_control/GazeboSystem' or hw[0].class_type not in ('',plugin):
                raise RuntimeError('Fixture must use physical GazeboSystem')
            self.report['hardware']=plugin
            self.report['reported_class_type']=hw[0].class_type
            self.spin(1.)
            cube=self.entity('pick_cube');box=self.entity('support_box');base=self.entity('pick_robot::base_link')
            self.report['initial_cube_z']=cube.pose.position.z
            self.report['initial_base_xyz']=[base.pose.position.x,base.pose.position.y,base.pose.position.z]
            box_object=self.shape('support_box',box.pose,self.config['box']['size'])
            cube_object=self.shape('pick_cube',cube.pose,[self.config['cube']['side']]*3)
            self.scene([box_object,cube_object])
            self.status('Opening fingers')
            self.report['open']=self.grip(self.config['gripper']['open'])
            self.arm('pregrasp')
            # Permit planned finger/object contact without permitting table/body collisions.
            allow=ApplyPlanningScene.Request();allow.scene.is_diff=True
            # Only the fingers are near the cube in this fixed horizontal approach;
            # the cube is attached for planning only after physical contacts confirm.
            from moveit_msgs.srv import GetPlanningScene
            from moveit_msgs.msg import PlanningSceneComponents, AllowedCollisionEntry
            state=self.call(GetPlanningScene,'/get_planning_scene',GetPlanningScene.Request(
                components=PlanningSceneComponents(components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX))).scene
            acm=state.allowed_collision_matrix
            names=['pick_cube','px100/left_finger_link','px100/right_finger_link']
            for n in names:
                if n not in acm.entry_names:
                    for row in acm.entry_values:row.enabled.append(False)
                    acm.entry_names.append(n)
                    acm.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(acm.entry_names)))
            for finger in names[1:]:
                i,j=acm.entry_names.index('pick_cube'),acm.entry_names.index(finger)
                acm.entry_values[i].enabled[j]=acm.entry_values[j].enabled[i]=True
            allow.scene.allowed_collision_matrix=acm
            if not self.call(ApplyPlanningScene,'/apply_planning_scene',allow).success:raise RuntimeError('Touch policy failed')
            self.arm('grasp')
            self.status('Closing with bounded finger effort')
            self.report['close']=self.grip(self.config['gripper']['squeeze'])
            self.spin(.6)
            self.report['contacts_at_close']={s:len(v) for s,v in self.contacts.items()}
            if not all(self.contacts.values()):raise RuntimeError('Both fingers must contact the real cube before lifting')
            # This attachment exists only in MoveIt's planning scene; Gazebo stays a free rigid body.
            fk_req=GetPositionFK.Request(fk_link_names=['px100/ee_gripper_link'])
            fk_req.header.frame_id='world';fk_req.robot_state.joint_state=self.joints
            ee=self.call(GetPositionFK,'/compute_fk',fk_req).pose_stamped[0].pose
            from scipy.spatial.transform import Rotation
            import numpy as np
            rot=Rotation.from_quat([ee.orientation.x,ee.orientation.y,ee.orientation.z,ee.orientation.w])
            actual=self.entity('pick_cube').pose
            local=Pose();xyz=rot.inv().apply(np.array([actual.position.x-ee.position.x,actual.position.y-ee.position.y,actual.position.z-ee.position.z]))
            local.position.x,local.position.y,local.position.z=map(float,xyz)
            qr=(rot.inv()*Rotation.from_quat([actual.orientation.x,actual.orientation.y,actual.orientation.z,actual.orientation.w])).as_quat()
            local.orientation.x,local.orientation.y,local.orientation.z,local.orientation.w=map(float,qr)
            attachment=AttachedCollisionObject(link_name='px100/ee_gripper_link',touch_links=names[1:])
            attachment.object=self.shape('pick_cube',local,[self.config['cube']['side']]*3)
            attachment.object.header.frame_id='px100/ee_gripper_link'
            # MoveIt consumes the same-ID world object when adding an attachment.
            # A second world REMOVE in this transaction would fail after that transfer.
            self.scene(attached=[attachment])
            self.arm('lift')
            self.status('Verifying gravity-loaded hold')
            samples=[];until=self.get_clock().now().nanoseconds+int(self.config['hold_seconds']*1e9)
            wall=time.monotonic()+60
            while self.get_clock().now().nanoseconds<until and time.monotonic()<wall:
                obj=self.entity('pick_cube');pose=obj.pose
                samples.append({'sim_time':self.get_clock().now().nanoseconds/1e9,'xyz':[pose.position.x,pose.position.y,pose.position.z],
                    'contacts':{s:len(v) for s,v in self.contacts.items()}})
                self.spin(.08)
            if not samples or samples[-1]['sim_time']-samples[0]['sim_time']<self.config['hold_seconds']-.3:
                raise RuntimeError('Not enough simulated hold time')
            minimum=min(s['xyz'][2] for s in samples)
            if minimum<self.report['initial_cube_z']+self.config['minimum_lift']:
                raise RuntimeError('Cube did not remain clear of the box')
            contact_ratio=sum(all(s['contacts'].values()) for s in samples)/len(samples)
            if contact_ratio<.8:raise RuntimeError('Sustained bilateral finger contact was not confirmed')
            base_now=self.entity('pick_robot::base_link').pose.position
            drift=math.dist(self.report['initial_base_xyz'],[base_now.x,base_now.y,base_now.z])
            if drift>1e-4:raise RuntimeError('Fixed base moved')
            self.report.update(success=True,hold_samples=samples,minimum_cube_z=minimum,
                base_drift=drift,contact_counts=self.contact_counts,bilateral_contact_ratio=contact_ratio)
            self.status('SUCCESS: cube held in the air by physical finger contact')
        except Exception as e:
            self.report.update(success=False,error=str(e));self.status('FAILED: '+str(e))
        finally:
            path=Path(self.get_parameter('report_file').value);path.parent.mkdir(parents=True,exist_ok=True)
            path.write_text(json.dumps(self.report,indent=2));self.running=False;self.finished=True


def main():
    rclpy.init();node=PickTask()
    try:
        while rclpy.ok():
            if node.requested and not node.finished:
                node.requested=False;node.run()
            rclpy.spin_once(node,timeout_sec=.1)
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
