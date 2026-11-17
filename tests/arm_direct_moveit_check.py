#!/usr/bin/env python3
"""Verify direct MoveIt controller endpoint using a fake SDK in ROS domain 207."""
import os,signal,subprocess,tempfile,time
from pathlib import Path
import rclpy,yaml
from control_msgs.action import FollowJointTrajectory
from interbotix_xs_msgs.msg import JointGroupCommand
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from tony_slam_arm.real import real_descriptions
assert os.environ.get('ROS_DOMAIN_ID')=='207' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
root=Path.cwd();names=['waist','shoulder','elbow','wrist_angle'];tmp=Path(tempfile.mkdtemp(prefix='arm_direct_check_'))
model=real_descriptions((root/'urdf/robot.urdf').read_text(),(root/'urdf/robot.srdf').read_text(),yaml.safe_load((root/'config/moveit/initial_positions.yaml').read_text()))['robot_description']
config=yaml.safe_load((root/'config/moveit/direct_real_controllers.yaml').read_text());config['/px100/controller_manager']['ros__parameters']['robot_description']=model
params=tmp/'params.yaml';params.write_text(yaml.safe_dump(config));rclpy.init()
class Fake(Node):
 def __init__(self):
  super().__init__('fake_direct_sdk');self.q=[0.,-.3,.2,.1];self.commands=[];self.pub=self.create_publisher(JointState,'/px100/joint_states',10)
  self.create_subscription(JointGroupCommand,'/px100/commands/joint_group',self.command,10);self.create_timer(.01,self.tick)
  self.action=ActionClient(self,FollowJointTrajectory,'/px100/arm_controller/follow_joint_trajectory')
 def tick(self):
  x=JointState();x.header.stamp=self.get_clock().now().to_msg();x.name=names;x.position=self.q;self.pub.publish(x)
 def command(self,m):self.commands.append(list(m.cmd));self.q=list(m.cmd)
 def wait(self,predicate,timeout=20):
  end=time.monotonic()+timeout
  while not predicate():
   if time.monotonic()>end:raise AssertionError(f'timeout; logs={tmp}')
   rclpy.spin_once(self,timeout_sec=.01)
 def spin(self,secs):
  end=time.monotonic()+secs
  while time.monotonic()<end:rclpy.spin_once(self,timeout_sec=.01)
n=Fake();children=[];files=[]
def start(cmd,name):
 f=(tmp/(name+'.log')).open('w');files.append(f);p=subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);children.append(p);return p
try:
 start(['ros2','run','controller_manager','ros2_control_node','--ros-args','-r','__ns:=/px100','--params-file',str(params)],'control')
 sp=start(['ros2','run','controller_manager','spawner','arm_controller','-c','/px100/controller_manager','--controller-manager-timeout','20'],'spawner');n.wait(lambda:sp.poll() is not None);assert sp.returncode==0
 n.wait(n.action.server_is_ready);n.spin(.5);assert not n.commands,'unexpected startup command'
 start_pos=n.q.copy();end=start_pos.copy();end[0]+=.04;point=JointTrajectoryPoint(positions=end);point.time_from_start.sec=2
 goal=FollowJointTrajectory.Goal();goal.trajectory.joint_names=names;goal.trajectory.points=[JointTrajectoryPoint(positions=start_pos),point]
 f=n.action.send_goal_async(goal);n.wait(f.done);h=f.result();assert h.accepted;f=h.get_result_async();n.wait(f.done,10);assert f.result().result.error_code==0
 assert n.commands and len(n.commands[-1])==4 and abs(n.q[0]-end[0])<.003
 print('PASS: direct JTC action, no startup command, grouped four-joint SDK output')
finally:
 for p in reversed(children):
  try:os.killpg(p.pid,signal.SIGINT)
  except ProcessLookupError:pass
 for p in reversed(children):
  try:p.wait(timeout=4)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
 for f in files:f.close()
 n.destroy_node();rclpy.shutdown()
