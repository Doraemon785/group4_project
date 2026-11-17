#!/usr/bin/env python3
"""Isolated SDK service simulation; never contacts a serial device."""
import csv,importlib.util,os,tempfile,time
from pathlib import Path
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from interbotix_xs_msgs.srv import RegisterValues
from std_msgs.msg import String
assert os.environ.get('ROS_DOMAIN_ID')=='204' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
spec=importlib.util.spec_from_file_location('voltage',Path('hardware/tony_arm_control/scripts/arm_voltage_logger.py'));m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
rclpy.init();n=m.VoltageLogger();n.path=Path(tempfile.mkdtemp(prefix='voltage_test_'));n.period=.2
class Fake(Node):
 def __init__(self):
  super().__init__('fake_voltage_sdk');self.requests=[];self.msgs=[];self.bad=False
  self.srv=self.create_service(RegisterValues,'/px100/get_motor_registers',self.read)
  self.create_subscription(String,'/arm_debug/voltage',lambda x:self.msgs.append(x.data),10)
 def read(self,req,res):
  self.requests.append((req.cmd_type,req.name,req.reg));res.values=[119,118,117,120] if not self.bad else ([119,118] if self.bad==1 else [0,0,0,0]);return res
fake=Fake();ex=MultiThreadedExecutor(num_threads=2);ex.add_node(n);ex.add_node(fake)
def until(test):
 end=time.monotonic()+7
 while not test():
  if time.monotonic()>end:raise AssertionError('timeout')
  ex.spin_once(timeout_sec=.1)
try:
 until(lambda:len(fake.requests)>=2 and len(fake.msgs)>=1)
 fake.bad=1;until(lambda:any('partial/invalid SDK response: [119, 118]' in v for v in fake.msgs))
 fake.bad=2;until(lambda:any('partial/invalid SDK response: [0, 0, 0, 0]' in v for v in fake.msgs))
 rows=list(csv.DictReader(next(n.path.glob('*.csv')).open()))
 assert any(r['status']=='ok' and r['waist_volts']=='11.9' and r['elbow_volts']=='11.7' for r in rows),rows
 assert any(r['status']=='partial' and r['waist_volts']=='11.9' and not r['elbow_volts'] for r in rows),rows
 assert any(r['status']=='unavailable' and not r['waist_volts'] for r in rows),rows
 assert set(fake.requests)=={('group','arm','Present_Input_Voltage')},fake.requests
 print('PASS voltage log, four voltage conversions, partial group readings retained with missing joints blank, read-only service')
finally:
 ex.shutdown();fake.destroy_node();n.destroy_node();rclpy.shutdown()
