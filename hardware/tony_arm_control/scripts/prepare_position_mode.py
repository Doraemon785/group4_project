#!/usr/bin/env python3
"""One-session setup: verify a supported pose, preload equal goals, enable arm only.

Uses the original SDK's register and mode services. No trajectory or home command.
Run only after the operator has placed and supported the unpowered arm.
"""
import sys,time,json,math,pathlib,xml.etree.ElementTree as ET
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from interbotix_xs_msgs.srv import RegisterValues,OperatingModes
from moveit_msgs.srv import GetPlanningScene,GetStateValidity
from moveit_msgs.msg import PlanningSceneComponents
from controller_manager_msgs.srv import SwitchController,ListControllers
from std_srvs.srv import SetBool,Trigger
assert __import__('os').environ.get('ROS_DOMAIN_ID')=='129'
rclpy.init();n=rclpy.create_node('prepare_real_arm_position_mode');state={};received=0.;supervision={}
def callback(m):
 global state,received
 state=dict(zip(m.name,m.position));received=time.monotonic()
n.create_subscription(JointState,'/px100/joint_states',callback,10)
def on_status(m):
 global supervision
 supervision=json.loads(m.data)
n.create_subscription(String,'/arm_real/status',on_status,10)
def call(kind,topic,q):
 c=n.create_client(kind,topic);assert c.wait_for_service(timeout_sec=10),topic
 f=c.call_async(q);rclpy.spin_until_future_complete(n,f,timeout_sec=10);assert f.done(),topic
 result=f.result();n.destroy_client(c);return result
def read(name,register):
 r=call(RegisterValues,'/px100/get_motor_registers',RegisterValues.Request(cmd_type='single',name=name,reg=register));assert len(r.values)==1,(name,register,r);return int(r.values[0])
try:
 end=time.monotonic()+5
 while (len(state)<7 or not supervision) and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.03)
 assert time.monotonic()-received<.5
 assert supervision.get('mode')=='arm' and supervision.get('state')=='DISABLED' and not supervision.get('switching'), 'Requires a fresh, disabled arm-mode session; do not reuse a faulted/wrist-mode session'
 names=['waist','shoulder','elbow','wrist_angle'];model=ET.parse(sys.argv[1]).getroot()
 for name in names:
  bounds=model.find(f"joint[@name='{name}']/limit");assert float(bounds.get('lower'))<=state[name]<=float(bounds.get('upper')),(name,state[name])
 before={name:{key:read(name,key) for key in ['Present_Position','Goal_Position','Operating_Mode','Torque_Enable','Min_Position_Limit','Max_Position_Limit','Hardware_Error_Status']} for name in names}
 assert all(v['Torque_Enable']==0 and v['Operating_Mode']==3 and v['Hardware_Error_Status']==0 and v['Min_Position_Limit']<=v['Present_Position']<=v['Max_Position_Limit'] for v in before.values()),before
 # Explicit, supported-pose initialization is the only place (besides JTC)
 # that may preload a measured goal. Never run this as a generic Stop handler.
 assert call(SetBool,'/arm_real/set_enabled',SetBool.Request(data=False)).success
 controllers=call(ListControllers,'/px100/controller_manager/list_controllers',ListControllers.Request())
 controller=next(c for c in controllers.controller if c.name=='arm_controller')
 assert controller.state in ['active','inactive'],controller.state
 active=[c.name for c in controllers.controller if c.name in ['arm_controller','wrist_controller'] and c.state=='active']
 if active:
  q=SwitchController.Request();q.strictness=SwitchController.Request.STRICT;q.timeout.sec=3
  q.deactivate_controllers=active
  assert call(SwitchController,'/px100/controller_manager/switch_controller',q).ok
 p=call(GetPlanningScene,'/get_planning_scene',GetPlanningScene.Request(components=PlanningSceneComponents(components=PlanningSceneComponents.ROBOT_STATE)))
 v=call(GetStateValidity,'/check_state_validity',GetStateValidity.Request(robot_state=p.scene.robot_state,group_name='arm'))
 assert v.valid,[(c.contact_body_1,c.contact_body_2) for c in v.contacts]
 for name in names:
  present=read(name,'Present_Position')
  call(RegisterValues,'/px100/set_motor_registers',RegisterValues.Request(cmd_type='single',name=name,reg='Goal_Position',value=present))
  assert abs(read(name,'Goal_Position')-present)<=1
 q=OperatingModes.Request(cmd_type='group',name='arm',mode='position',profile_type='time',profile_velocity=200,profile_acceleration=50)
 call(OperatingModes,'/px100/set_operating_modes',q)
 after={name:{key:read(name,key) for key in ['Present_Position','Goal_Position','Torque_Enable','Profile_Velocity','Profile_Acceleration','Hardware_Error_Status']} for name in names}
 assert all(v['Torque_Enable']==1 and v['Hardware_Error_Status']==0 for v in after.values()),after
 assert read('gripper','Torque_Enable')==0
 # Explicit manual reset only: refresh command memory after physical preparation,
 # with both controllers inactive. Ordinary reconnects must NOT call this.
 assert call(Trigger,'/arm_real/initialize_supported_pose',Trigger.Request()).success
 q=SwitchController.Request();q.strictness=SwitchController.Request.STRICT;q.timeout.sec=3
 q.activate_controllers=['arm_controller']
 assert call(SwitchController,'/px100/controller_manager/switch_controller',q).ok
 result=dict(before=before,after=after,gripper_torque=0,passed=True)
 pathlib.Path(sys.argv[2]).write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
finally:n.destroy_node();rclpy.shutdown()
