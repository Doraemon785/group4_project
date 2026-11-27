"""Run on robot in local-only domain202; fake SDK messages, no serial access."""
import os,sys,time,json,tempfile,subprocess,pathlib,yaml,rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty,Bool
from std_srvs.srv import SetBool
from interbotix_xs_msgs.msg import JointGroupCommand
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from rclpy.action import ActionClient
assert os.environ.get('ROS_DOMAIN_ID')=='202' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
robot=pathlib.Path(sys.argv[1]).read_text();controllers=pathlib.Path(sys.argv[2]);out=pathlib.Path(sys.argv[3])
params=yaml.safe_load(controllers.read_text());params['/px100/controller_manager']['ros__parameters']['robot_description']=robot
root=pathlib.Path(tempfile.mkdtemp(prefix='tony_arm_backend_check_'));f=root/'params.yaml';f.write_text(yaml.safe_dump(params))
rclpy.init();n=rclpy.create_node('fake_sdk');names=['waist','shoulder','elbow','wrist_angle'];q=[0.,.4,-.4,0.];sent=[];state={};hb=True;feedback=True
js=n.create_publisher(JointState,'/px100/joint_states',10);heartbeat=n.create_publisher(Empty,'/arm_real/heartbeat',1)
def publish():
 if feedback:
  m=JointState();m.header.stamp=n.get_clock().now().to_msg();m.name=names;m.position=q;js.publish(m)
 if hb:heartbeat.publish(Empty())
def command(m):
 assert m.name=='arm' and len(m.cmd)==4
 sent.append(list(m.cmd));q[:]=m.cmd
n.create_timer(.02,publish);n.create_subscription(JointGroupCommand,'/px100/commands/joint_group',command,10)
n.create_subscription(Bool,'/arm_real/enabled',lambda m:state.update(enabled=m.data),rclpy.qos.QoSProfile(depth=1,durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL))
def spin(seconds):
 end=time.monotonic()+seconds
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.01)
def wait(test,seconds=15):
 end=time.monotonic()+seconds
 while not test():
  assert time.monotonic()<end,(state,q,len(sent))
  rclpy.spin_once(n,timeout_sec=.01)
process=subprocess.Popen(['ros2','run','controller_manager','ros2_control_node','--ros-args','-r','__ns:=/px100','--params-file',str(f)],stdout=open(root/'controller.log','w'),stderr=subprocess.STDOUT,start_new_session=True)
spawner=None;report={}
try:
 c=n.create_client(SetBool,'/arm_real/set_enabled');wait(c.service_is_ready)
 spawner=subprocess.Popen(['ros2','run','controller_manager','spawner','arm_controller','-c','/px100/controller_manager'],stdout=open(root/'spawner.log','w'),stderr=subprocess.STDOUT)
 wait(lambda:spawner.poll() is not None);assert spawner.returncode==0
 spin(.5);assert not sent;report['no_startup_command']=True
 def enable(value):
  f=c.call_async(SetBool.Request(data=value));wait(f.done);assert f.result().success;spin(.2)
 action=ActionClient(n,FollowJointTrajectory,'/px100/arm_controller/follow_joint_trajectory');wait(action.server_is_ready)
 def goal(offset,duration):
  target=q.copy();target[0]+=offset;p=JointTrajectoryPoint(positions=target);p.time_from_start.sec=duration
  g=FollowJointTrajectory.Goal();g.trajectory.joint_names=names;g.trajectory.points=[p]
  f=action.send_goal_async(g);wait(f.done);h=f.result();assert h.accepted;return h
 enable(True);h=goal(.02,2);f=h.get_result_async();wait(f.done,8);assert f.result().result.error_code==0
 assert abs(q[0]-.02)<.003;report['trajectory_feedback']=q.copy()
 enable(False);count=len(sent);h=goal(.01,1);spin(1.5);assert len(sent)==count and abs(q[0]-.02)<.003;h.cancel_goal_async();spin(.3);report['disabled_blocks_commands']=True
 enable(True);h=goal(.04,4);spin(.5);hb=False;spin(1.4);assert state.get('enabled') is False
 stopped=q.copy();spin(.5);assert q==stopped;h.cancel_goal_async();spin(.2);report['heartbeat_expiry_holds']=True
 hb=True;spin(.3);enable(True);feedback=False;spin(.8);assert state.get('enabled') is False;report['feedback_expiry_disables']=True
 report.update(passed=True,logs=str(root));out.write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
finally:
 import signal
 try:os.killpg(process.pid,signal.SIGINT);process.wait(timeout=5)
 except (ProcessLookupError,subprocess.TimeoutExpired):process.kill()
 n.destroy_node();rclpy.shutdown()
