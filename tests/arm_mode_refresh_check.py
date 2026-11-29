import importlib.util,os
from types import SimpleNamespace
from pathlib import Path
import rclpy
from std_srvs.srv import SetBool,Trigger
assert os.environ['ROS_DOMAIN_ID']=='208' and os.environ['ROS_LOCALHOST_ONLY']=='1'
spec=importlib.util.spec_from_file_location('mgr',Path('hardware/tony_arm_control/scripts/arm_mode_refresh.py'));m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
rclpy.init();n=m.Manager();state={'controller':'active','restarts':0,'writes':[]};regs={x:{'Torque_Enable':int(x=='waist'),'Goal_Position':2000,'Present_Position':2000,'Hardware_Error_Status':0,'Operating_Mode':3} for x in m.NAMES}
def run(cmd,**kw):
 if 'restart' in cmd:state['restarts']+=1;state['controller']='active'
 return SimpleNamespace(returncode=0)
m.subprocess.run=run
n.state=lambda:state['controller']
n.register=lambda name,reg:regs[name][reg]
def call(client,req,timeout=8):
 if client is n.switch:state['controller']='inactive' if req.deactivate_controllers else 'active';return SimpleNamespace(ok=True)
 if client is n.put:state['writes'].append((req.name,req.reg,req.value));regs[req.name][req.reg]=req.value;return SimpleNamespace()
 raise AssertionError('unexpected call')
n.call=call
r=n.set_direct(SetBool.Request(data=True),SetBool.Response());assert r.success and state['controller']=='inactive' and n.mode=='direct'
r=n.set_direct(SetBool.Request(data=False),SetBool.Response());assert r.success and state['controller']=='active' and n.mode=='moveit'
r=n.refresh(Trigger.Request(),Trigger.Response());assert r.success and state['restarts']==1 and state['writes']==[(x,'Torque_Enable',1) for x in ('shoulder','elbow','wrist_angle','gripper')]
r=n.refresh(Trigger.Request(),Trigger.Response());assert r.success and len(state['writes'])==4
regs['shoulder']['Torque_Enable']=0;regs['shoulder']['Goal_Position']=2010
r=n.refresh(Trigger.Request(),Trigger.Response());assert not r.success and state['restarts']==2
print('passed: controller mode switching, refresh and torque restoration, mismatch prevents writes')
n.destroy_node();rclpy.shutdown()
