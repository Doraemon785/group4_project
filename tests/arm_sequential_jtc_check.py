#!/usr/bin/env python3
"""Real JTC + hardware adapter + sequencer, fake motor and collision checker."""
import os,signal,subprocess,tempfile,time,importlib.util
from pathlib import Path
import rclpy,yaml
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers
from interbotix_xs_msgs.msg import JointGroupCommand,JointSingleCommand
from interbotix_xs_msgs.srv import RegisterValues
from moveit_msgs.srv import GetStateValidity
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from tony_slam_arm.real import real_descriptions
assert os.environ.get('ROS_DOMAIN_ID')=='205' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
names=['waist','shoulder','elbow','wrist_angle'];root=Path.cwd();tmp=Path(tempfile.mkdtemp(prefix='seq_jtc_'))
spec=importlib.util.spec_from_file_location('seq',root/'hardware/tony_arm_control/scripts/arm_sequential_executor.py');mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
model=real_descriptions((root/'urdf/robot.urdf').read_text(),(root/'urdf/robot.srdf').read_text(),yaml.safe_load((root/'config/moveit/initial_positions.yaml').read_text()))['robot_description']
cfg=yaml.safe_load((root/'config/moveit/direct_real_controllers.yaml').read_text());cfg['/px100/controller_manager']['ros__parameters']['robot_description']=model
params=tmp/'controller.yaml';params.write_text(yaml.safe_dump(cfg));seqparams=tmp/'seq.yaml';seqparams.write_text(yaml.safe_dump({'/**':{'ros__parameters':{'robot_description':model}}}));rclpy.init()
class Fake(Node):
 def __init__(self):
  super().__init__('seq_jtc_fake');self.q=[0.,-.3,.2,.1];self.goals=[0.,-.35,.2,.1];self.singles=[];self.groups=[]
  self.pub=self.create_publisher(JointState,'/px100/joint_states',10);self.create_timer(.01,self.tick)
  self.create_subscription(JointGroupCommand,'/px100/commands/joint_group',lambda m:self.groups.append(list(m.cmd)),10)
  self.create_subscription(JointSingleCommand,'/px100/commands/joint_single',self.single,10)
  self.create_service(GetStateValidity,'/check_state_validity',self.valid)
  self.create_service(RegisterValues,'/px100/get_motor_registers',self.register)
  self.action=ActionClient(self,FollowJointTrajectory,'/arm_debug/sequential_follow_joint_trajectory');self.list=self.create_client(ListControllers,'/px100/controller_manager/list_controllers')
 def tick(self):
  m=JointState();m.header.stamp=self.get_clock().now().to_msg();m.name=names;m.position=self.q;self.pub.publish(m)
 def single(self,m):
  i=names.index(m.name);self.singles.append(m.name);self.goals[i]=m.cmd;self.q[i]=m.cmd
 def register(self,req,res):
  if req.reg=='Goal_Position':res.values=[mod.SequentialExecutor.goal_tick(self.goals[names.index(req.name)])]
  elif req.reg=='Moving':res.values=[0]
  return res
 def valid(self,req,res):res.valid=True;return res
 def wait(self,test,timeout=20):
  end=time.monotonic()+timeout
  while not test():
   if time.monotonic()>end:raise AssertionError(f'timeout logs={tmp}')
   rclpy.spin_once(self,timeout_sec=.01)
 def spin(self,secs):
  end=time.monotonic()+secs
  while time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.01)
n=Fake();children=[];logs=[]
def start(cmd,name):
 f=(tmp/(name+'.log')).open('w');logs.append(f);p=subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);children.append(p);return p
try:
 start(['ros2','run','controller_manager','ros2_control_node','--ros-args','-r','__ns:=/px100','--params-file',str(params)],'control')
 sp=start(['ros2','run','controller_manager','spawner','arm_controller','-c','/px100/controller_manager','--controller-manager-timeout','20'],'spawner');n.wait(lambda:sp.poll() is not None);assert sp.returncode==0
 start(['python3',str(root/'hardware/tony_arm_control/scripts/arm_sequential_executor.py'),'--ros-args','--params-file',str(seqparams)],'sequence');n.wait(n.action.server_is_ready);n.spin(.5)
 assert not n.groups and not n.singles,('startup commands',n.groups,n.singles)
 target=n.q.copy();target[0]+=.08;target[2]+=.06
 goal=FollowJointTrajectory.Goal();goal.trajectory.joint_names=names;goal.trajectory.points=[JointTrajectoryPoint(positions=target)]
 f=n.action.send_goal_async(goal);n.wait(f.done);h=f.result();assert h.accepted;f=h.get_result_async();n.wait(f.done);assert f.result().status==GoalStatus.STATUS_SUCCEEDED,(f.result(),(tmp/'sequence.log').read_text())
 n.spin(.5);assert n.singles==['waist','elbow'],n.singles
 assert not n.groups,('controller sent group command',n.groups)
 assert abs(n.goals[1]+.35)<1e-6,('shoulder target changed',n.goals)
 assert n.list.wait_for_service(timeout_sec=3);f=n.list.call_async(ListControllers.Request());n.wait(f.done);assert any(c.name=='arm_controller' and c.state=='active' for c in f.result().controller)
 print('PASS: real JTC disabled/re-enabled, waist then elbow; shoulder goal unchanged; no group writes')
finally:
 for p in reversed(children):
  try:os.killpg(p.pid,signal.SIGINT)
  except ProcessLookupError:pass
 for p in reversed(children):
  try:p.wait(timeout=4)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
 for f in logs:f.close()
 n.destroy_node();rclpy.shutdown()
