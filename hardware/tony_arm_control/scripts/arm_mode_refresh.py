#!/usr/bin/env python3
"""Mode arbitration and supported-pose refresh; SDK stays alive."""
import json
import subprocess
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, SwitchController
from interbotix_xs_msgs.srv import RegisterValues

NAMES = ('waist', 'shoulder', 'elbow', 'wrist_angle', 'gripper')

class Manager(Node):
    def __init__(self):
        super().__init__('arm_mode_refresh')
        self.declare_parameter('backend_service', 'tony-arm-moveit-direct-backend.service')
        self.declare_parameter('sdk_service', 'tony-arm-slider-sdk.service')
        self.backend = self.get_parameter('backend_service').value
        self.sdk = self.get_parameter('sdk_service').value
        self.cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.mode = 'moveit'
        self.sequential_active = False
        self.create_subscription(Bool, '/arm_debug/sequential_active', self.on_sequential, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL), callback_group=self.cb)
        self.switch = self.create_client(SwitchController, '/px100/controller_manager/switch_controller', callback_group=self.cb)
        self.list = self.create_client(ListControllers, '/px100/controller_manager/list_controllers', callback_group=self.cb)
        self.hardware = self.create_client(ListHardwareComponents, '/px100/controller_manager/list_hardware_components', callback_group=self.cb)
        self.get = self.create_client(RegisterValues, '/px100/get_motor_registers', callback_group=self.cb)
        self.put = self.create_client(RegisterValues, '/px100/set_motor_registers', callback_group=self.cb)
        self.pub = self.create_publisher(String, '/arm_debug/mode', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(SetBool, '/arm_debug/set_direct', self.set_direct, callback_group=self.cb)
        self.create_service(Trigger, '/arm_debug/refresh', self.refresh, callback_group=self.cb)
        self.create_service(Trigger, '/arm_debug/recover_feedback', self.recover_feedback, callback_group=self.cb)
        self.create_timer(1.0, self.publish)
        self.publish()

    def on_sequential(self, msg):
        self.sequential_active = msg.data

    def publish(self):
        self.pub.publish(String(data=self.mode))

    def call(self, client, req, timeout=8):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError('service unavailable: '+client.srv_name)
        done=threading.Event(); future=client.call_async(req); future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            future.cancel(); raise RuntimeError('service timeout: '+client.srv_name)
        result=future.result()
        if result is None: raise RuntimeError('empty response: '+client.srv_name)
        return result

    def register(self, name, reg):
        result=self.call(self.get, RegisterValues.Request(cmd_type='single', name=name, reg=reg))
        if len(result.values)!=1: raise RuntimeError(f'{name} {reg} read failed')
        return int(result.values[0])

    def state(self):
        rows=self.call(self.list,ListControllers.Request()).controller
        return next((c.state for c in rows if c.name=='arm_controller'), None)

    def arm_control_ready(self):
        if self.state() != 'active':
            return False
        rows = self.call(self.hardware, ListHardwareComponents.Request()).component
        axes = {f'{name}/position' for name in NAMES[:4]}
        return any(c.name == 'InterbotixArm' and c.state.label == 'active' and axes <= {
            i.name for i in c.command_interfaces if i.is_available and i.is_claimed} for c in rows)

    def set_direct(self, req, res):
        if not self.lock.acquire(blocking=False): res.message='Operation already running'; return res
        try:
            if self.sequential_active: raise RuntimeError('串行关节运动进行中')
            state=self.state(); target='inactive' if req.data else 'active'
            if state not in ('active','inactive'): raise RuntimeError(f'controller state: {state}')
            if state!=target:
                q=SwitchController.Request();q.strictness=SwitchController.Request.STRICT;q.timeout.sec=5
                if req.data: q.deactivate_controllers=['arm_controller']
                else: q.activate_controllers=['arm_controller']
                if not self.call(self.switch,q).ok or self.state()!=target: raise RuntimeError('controller switch failed')
            self.mode='direct' if req.data else 'moveit';self.publish();res.success=True;res.message=f'Mode: {self.mode}'
        except Exception as exc: res.message=str(exc)
        finally: self.lock.release()
        return res

    def recover_feedback(self, req, res):
        return self.refresh(req, res, preserve_torque=True)

    def refresh(self, req, res, *, preserve_torque=False):
        if not self.lock.acquire(blocking=False): res.message='Operation already running'; return res
        prior_mode=self.mode
        try:
            if preserve_torque and (self.sequential_active or prior_mode not in ('moveit','error')):
                raise RuntimeError('wait for the previous arm goal to finish')
            if preserve_torque and self.arm_control_ready():
                res.success=True;res.message='arm hardware already owns all four position interfaces';return res
            self.mode='refreshing';self.publish()
            if subprocess.run(['systemctl','--user','is-active','--quiet',self.sdk],timeout=5).returncode: raise RuntimeError('SDK service is not active')
            before={n:{k:self.register(n,k) for k in ('Torque_Enable','Goal_Position','Present_Position','Hardware_Error_Status','Operating_Mode')} for n in NAMES}
            if any(v['Hardware_Error_Status'] or v['Operating_Mode']!=3 for v in before.values()): raise RuntimeError('servo reports fault or is not in position mode: '+json.dumps(before))
            if preserve_torque and any(not v['Torque_Enable'] for v in before.values()):
                raise RuntimeError('automatic feedback recovery never enables an unpowered servo')
            if any(not v['Torque_Enable'] and abs(v['Goal_Position']-v['Present_Position'])>2 for v in before.values()): raise RuntimeError('unpowered servo goal differs from measured position: '+json.dumps(before))
            subprocess.run(['systemctl','--user','restart',self.backend],timeout=25,check=True)
            until=time.monotonic()+20
            while time.monotonic()<until:
                try:
                    if (self.arm_control_ready() if preserve_torque else self.state()=='active'): break
                except Exception: pass
                time.sleep(.2)
            else: raise RuntimeError('controller failed to start')
            for n, old in before.items():
                goal=self.register(n,'Goal_Position');torque=self.register(n,'Torque_Enable');fault=self.register(n,'Hardware_Error_Status');present=self.register(n,'Present_Position')
                if goal!=old['Goal_Position'] or torque!=old['Torque_Enable'] or fault: raise RuntimeError(f'{n} changed during restart')
                if not torque:
                    if preserve_torque: raise RuntimeError(f'{n} unexpectedly unpowered')
                    if abs(goal-present)>2: raise RuntimeError(f'{n} moved before torque restore')
                    self.call(self.put,RegisterValues.Request(cmd_type='single',name=n,reg='Torque_Enable',value=1))
                    if self.register(n,'Torque_Enable')!=1 or self.register(n,'Hardware_Error_Status')!=0: raise RuntimeError(f'{n} torque restore failed')
            if prior_mode=='direct':
                q=SwitchController.Request();q.strictness=SwitchController.Request.STRICT;q.timeout.sec=5;q.deactivate_controllers=['arm_controller']
                if not self.call(self.switch,q).ok or self.state()!='inactive': raise RuntimeError('could not restore direct mode')
            self.mode='direct' if prior_mode=='direct' else 'moveit';self.publish();res.success=True;res.message='控制器已刷新，四轴和夹爪扭矩已核对'
        except Exception as exc:
            self.mode=(prior_mode if preserve_torque and self.mode!='refreshing' else 'error')
            self.publish();res.message=str(exc)
        finally:self.lock.release()
        return res

def main():
    rclpy.init();n=Manager();ex=MultiThreadedExecutor(num_threads=4);ex.add_node(n)
    try: ex.spin()
    finally:
        ex.shutdown();n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
