#!/usr/bin/env python3
"""Sample SDK Present_Input_Voltage and save observations; never write motors."""
import csv
from datetime import datetime, timezone
import json
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from interbotix_xs_msgs.srv import RegisterValues

NAMES=('waist','shoulder','elbow','wrist_angle')

class VoltageLogger(Node):
    def __init__(self):
        super().__init__('arm_voltage_logger')
        self.declare_parameter('log_directory',str(Path.home()/'.local/share/tony_arm_control/voltage_log'))
        self.declare_parameter('sample_period',0.2)
        self.path=Path(self.get_parameter('log_directory').value).expanduser()
        self.path.mkdir(parents=True,exist_ok=True)
        period=float(self.get_parameter('sample_period').value)
        if period<=0:raise ValueError('sample_period must be positive')
        self.client=self.create_client(RegisterValues,'/px100/get_motor_registers')
        self.pub=self.create_publisher(String,'/arm_debug/voltage',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.future=None;self.request_started=0.0;self.period=period;self.next_sample=0.0
        self.create_timer(min(period / 10.0,0.02),self.tick)
        self.get_logger().info('Voltage CSV directory: '+str(self.path))

    def record(self,values=None,error=''):
        now=datetime.now().astimezone();utc=now.astimezone(timezone.utc)
        filename=self.path/('voltage_'+now.strftime('%Y%m%d')+'.csv')
        volts={n:round(v/10.0,1) for n,v in zip(NAMES,values or []) if isinstance(v,int) and v>0}
        sample_status='ok' if len(volts)==4 else ('partial' if volts else 'unavailable')
        try:
            new=not filename.exists() or filename.stat().st_size==0
            with filename.open('a',newline='',encoding='utf-8') as f:
                writer=csv.writer(f)
                if new:writer.writerow(['time_local','time_utc','status',*(n+'_volts' for n in NAMES),'detail'])
                writer.writerow([now.isoformat(timespec='milliseconds'),utc.isoformat(timespec='milliseconds'), sample_status,*(volts.get(n,'') for n in NAMES),error]);f.flush()
            status=sample_status
        except OSError as exc:
            status='log_error';error=str(exc);self.get_logger().error('Voltage log write failed: '+error)
        self.pub.publish(String(data=json.dumps({'timestamp':now.isoformat(timespec='milliseconds'),'status':status,'voltages':volts,'detail':error,'log_file':str(filename)},ensure_ascii=False)))

    def tick(self):
        if self.future is not None:
            if self.future.done():
                try:
                    result=self.future.result();values=list(result.values) if result else []
                    if len(values)!=4 or any(not isinstance(v,int) or v<=0 for v in values):
                        self.record(values=values if len(values)<=4 else None,error='partial/invalid SDK response: '+repr(values))
                    else:self.record(values)
                except Exception as exc:self.record(error='SDK read failed: '+str(exc))
                self.future=None
            elif time.monotonic()-self.request_started>=2.0:
                self.future.cancel();self.future=None;self.record(error='SDK read timeout')
            return
        now=time.monotonic()
        if now<self.next_sample:return
        self.next_sample=now+self.period
        if not self.client.service_is_ready():
            self.record(error='SDK service unavailable');return
        self.request_started=now
        self.future=self.client.call_async(RegisterValues.Request(cmd_type='group',name='arm',reg='Present_Input_Voltage'))

def main():
    rclpy.init();node=VoltageLogger()
    try:rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
