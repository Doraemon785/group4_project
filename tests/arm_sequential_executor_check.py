#!/usr/bin/env python3
"""End-to-end sequential action test; fake SDK/MoveIt, localhost ROS domain 203."""
import os,signal,subprocess,tempfile,time,importlib.util
from pathlib import Path
import rclpy,yaml
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers,SwitchController
from interbotix_xs_msgs.msg import JointSingleCommand
from interbotix_xs_msgs.srv import RegisterValues
from moveit_msgs.srv import GetStateValidity
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
assert os.environ.get('ROS_DOMAIN_ID')=='203' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
NAMES=['waist','shoulder','elbow','wrist_angle'];root=Path.cwd();tmp=Path(tempfile.mkdtemp(prefix='seq_check_'))
params=tmp/'params.yaml';params.write_text(yaml.safe_dump({'/**':{'ros__parameters':{'robot_description':(root/'urdf/robot.urdf').read_text()}}}))
spec=importlib.util.spec_from_file_location('seq',root/'hardware/tony_arm_control/scripts/arm_sequential_executor.py');mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
rclpy.init()
class Fake(Node):
 def __init__(self):
  super().__init__('sequence_fake');self.q=[0.,-.3,.2,.1];self.commands=[];self.command_values=[];self.controller='active';self.reject=False;self.validation_count=0;self.follow=True;self.accept_goal=True;self.goals=dict(zip(NAMES,self.q))
  self.pub=self.create_publisher(JointState,'/px100/joint_states',10);self.create_timer(.02,self.tick)
  self.create_subscription(JointSingleCommand,'/px100/commands/joint_single',self.command,10)
  self.create_service(GetStateValidity,'/check_state_validity',self.valid)
  self.create_service(RegisterValues,'/px100/get_motor_registers',self.register)
  self.create_service(ListControllers,'/px100/controller_manager/list_controllers',self.list)
  self.create_service(SwitchController,'/px100/controller_manager/switch_controller',self.switch)
  self.client=ActionClient(self,FollowJointTrajectory,'/arm_debug/sequential_follow_joint_trajectory')
 def tick(self):
  m=JointState();m.header.stamp=self.get_clock().now().to_msg();m.name=NAMES+["gripper"];m.position=self.q+[0.];self.pub.publish(m)
 def command(self,m):
  assert self.controller=='inactive';self.commands.append(m.name);self.command_values.append(m.cmd)
  if self.accept_goal:self.goals[m.name]=m.cmd
  if self.follow:self.q[NAMES.index(m.name)]=m.cmd
 def register(self,req,res):
  if req.reg=='Goal_Position':res.values=[mod.SequentialExecutor.goal_tick(self.goals[req.name])]
  elif req.reg=='Moving':res.values=[0 if self.follow else 1]
  return res
 def valid(self,req,res):
  assert list(req.robot_state.joint_state.name)==NAMES
  self.validation_count+=1;res.valid=not self.reject;return res
 def list(self,req,res):res.controller=[ControllerState(name='arm_controller',state=self.controller)];return res
 def switch(self,req,res):
  self.controller='active' if req.activate_controllers else 'inactive';res.ok=True;return res
 def wait(self,pred,timeout=15):
  end=time.monotonic()+timeout
  while not pred():
   if time.monotonic()>end:raise AssertionError(f'timeout; logs={tmp}')
   rclpy.spin_once(self,timeout_sec=.01)
 def execute(self,target):
  g=FollowJointTrajectory.Goal();g.trajectory.joint_names=NAMES;g.trajectory.points=[JointTrajectoryPoint(positions=target)]
  f=self.client.send_goal_async(g);self.wait(f.done);h=f.result();assert h.accepted;f=h.get_result_async();self.wait(f.done);return f.result()
n=Fake();log=(tmp/'executor.log').open('w');child=subprocess.Popen(['python3',str(root/'hardware/tony_arm_control/scripts/arm_sequential_executor.py'),'--ros-args','--params-file',str(params)],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
try:
 n.wait(n.client.server_is_ready);until=time.monotonic()+.5
 while time.monotonic()<until:rclpy.spin_once(n,timeout_sec=.02)
 n.reject=True;target=[.08,-.3,.25,.1];result=n.execute(target);assert result.status==GoalStatus.STATUS_SUCCEEDED,(result.status,result.result.error_string,(tmp/'executor.log').read_text())
 assert n.commands==['waist','elbow'],n.commands
 assert n.controller=='active' and n.validation_count==0
 assert abs(n.q[0]-.08)<.001 and abs(n.q[2]-.25)<.001
 n.commands.clear();n.command_values.clear()
 g=FollowJointTrajectory.Goal();g.trajectory.joint_names=NAMES
 points=[]
 for value in [.10,.12,.14,.16,.18]:
  point=n.q.copy();point[0]=value;points.append(JointTrajectoryPoint(positions=point))
 g.trajectory.points=points
 f=n.client.send_goal_async(g);n.wait(f.done);h=f.result();assert h.accepted
 f=h.get_result_async();n.wait(f.done);assert f.result().status==GoalStatus.STATUS_SUCCEEDED
 assert n.commands==['waist','waist','waist'] and all(abs(a-b)<.001 for a,b in zip(n.command_values,[.10,.16,.18])),(n.commands,n.command_values)
 n.commands.clear();n.follow=False;target=n.q.copy();target[3]+=.08
 g=FollowJointTrajectory.Goal();g.trajectory.joint_names=NAMES;g.trajectory.points=[JointTrajectoryPoint(positions=target)]
 f=n.client.send_goal_async(g);n.wait(f.done);h=f.result();assert h.accepted;n.wait(lambda:len(n.commands)>0)
 n.spin_end=time.monotonic()+21.0
 while time.monotonic()<n.spin_end:rclpy.spin_once(n,timeout_sec=.02)
 assert n.controller=='inactive' and len(n.commands)==1
 f=h.cancel_goal_async();n.wait(f.done);assert f.result().goals_canceling
 f=h.get_result_async();n.wait(f.done);assert f.result().status==GoalStatus.STATUS_CANCELED
 assert n.commands==['wrist_angle','wrist_angle'] and n.controller=='active',n.commands
 n.commands.clear();n.follow=True;n.accept_goal=False;target=n.q.copy();target[0]+=.1;target[2]+=.1
 g=FollowJointTrajectory.Goal();g.trajectory.joint_names=NAMES;g.trajectory.points=[JointTrajectoryPoint(positions=target)]
 f=n.client.send_goal_async(g);n.wait(f.done);h=f.result();assert h.accepted;n.wait(lambda:len(n.commands)>0)
 until=time.monotonic()+1.0
 while time.monotonic()<until:rclpy.spin_once(n,timeout_sec=.02)
 assert n.commands==['waist'],n.commands
 f=h.cancel_goal_async();n.wait(f.done);f=h.get_result_async();n.wait(f.done);assert f.result().status==GoalStatus.STATUS_CANCELED
 assert n.commands==['waist','waist'] and n.controller=='active',n.commands
 print('PASS: no extra collision gate; waist then elbow; no 20s motion timeout; cancellation; controller restored')
finally:
 try:os.killpg(child.pid,signal.SIGINT);child.wait(timeout=5)
 except (ProcessLookupError,subprocess.TimeoutExpired):child.kill();child.wait()
 log.close();n.destroy_node();rclpy.shutdown()
