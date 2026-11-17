#!/usr/bin/env python3
"""Execute a MoveIt goal joint-by-joint using vendor single-joint positions.

The planned multi-joint path is replaced by axis-aligned segments.
No additional collision or position-error checks are applied to that new path.
"""
import math
import struct
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, SwitchController
from interbotix_xs_msgs.msg import JointSingleCommand
from interbotix_xs_msgs.srv import RegisterValues
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from rclpy.qos import QoSProfile, DurabilityPolicy

NAMES=('waist','shoulder','elbow','wrist_angle')

class SequenceError(Exception): pass

class SequentialExecutor(Node):
    def __init__(self):
        super().__init__('arm_sequential_executor')
        self.declare_parameter('robot_description','')
        self.declare_parameter('feedback_timeout',0.5)
        self.bounds={}
        robot=ET.fromstring(self.get_parameter('robot_description').value)
        for name in NAMES:
            limit=robot.find(f"joint[@name='{name}']/limit")
            self.bounds[name]=(float(limit.get('lower')),float(limit.get('upper')))
        self.feedback_timeout=float(self.get_parameter('feedback_timeout').value)
        if self.feedback_timeout<=0:
            raise ValueError('sequencing parameters must be positive')
        self.lock=threading.Lock();self.busy=False;self.q={};self.state_msg=None;self.received=0.0
        self.group=ReentrantCallbackGroup()
        self.create_subscription(JointState,'/px100/joint_states',self.feedback,10,callback_group=self.group)
        self.pub=self.create_publisher(JointSingleCommand,'/px100/commands/joint_single',10)
        self.busy_pub=self.create_publisher(Bool,'/arm_debug/sequential_active',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.busy_pub.publish(Bool(data=False))
        self.registers=self.create_client(RegisterValues,'/px100/get_motor_registers',callback_group=self.group)
        self.controllers=self.create_client(ListControllers,'/px100/controller_manager/list_controllers',callback_group=self.group)
        self.switch=self.create_client(SwitchController,'/px100/controller_manager/switch_controller',callback_group=self.group)
        self.server=ActionServer(self,FollowJointTrajectory,'/arm_debug/sequential_follow_joint_trajectory',
            execute_callback=self.execute,goal_callback=self.accept,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=self.group)

    def feedback(self,msg):
        if len(msg.name)!=len(msg.position) or len(set(msg.name))!=len(msg.name):return
        q=dict(zip(msg.name,msg.position))
        if not all(k in q and math.isfinite(q[k]) for k in NAMES):return
        # Check the original SDK timestamp as well as receipt age.
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        age=self.get_clock().now().nanoseconds/1e9-stamp
        if not -0.1<=age<self.feedback_timeout:return
        with self.lock:self.q=q;self.state_msg=msg;self.received=time.monotonic()

    def snapshot(self):
        with self.lock:q=dict(self.q);msg=self.state_msg;age=time.monotonic()-self.received
        if msg is None or age>self.feedback_timeout:raise SequenceError('joint feedback is unavailable or stale')
        return q,msg

    def rpc(self,client,request,timeout=5.0):
        if not client.wait_for_service(timeout_sec=timeout):raise SequenceError('service unavailable: '+client.srv_name)
        event=threading.Event();future=client.call_async(request);future.add_done_callback(lambda _:event.set())
        if not event.wait(timeout):future.cancel();raise SequenceError('service timeout: '+client.srv_name)
        result=future.result()
        if result is None:raise SequenceError('empty response: '+client.srv_name)
        return result

    def controller_state(self):
        result=self.rpc(self.controllers,ListControllers.Request())
        return next((c.state for c in result.controller if c.name=='arm_controller'),None)

    def switch_controller(self,active):
        request=SwitchController.Request();request.strictness=SwitchController.Request.STRICT;request.timeout.sec=5
        if active:request.activate_controllers=['arm_controller']
        else:request.deactivate_controllers=['arm_controller']
        if not self.rpc(self.switch,request,8).ok:raise SequenceError('failed to switch arm trajectory controller')

    def accept(self,goal):
        trajectory=goal.trajectory;names=list(trajectory.joint_names)
        if len(names)!=4 or set(names)!=set(NAMES) or not trajectory.points:return GoalResponse.REJECT
        for p in trajectory.points:
            if len(p.positions)!=4 or not all(math.isfinite(x) for x in p.positions):return GoalResponse.REJECT
            targets=dict(zip(names,p.positions))
            if any(not self.bounds[n][0]<=targets[n]<=self.bounds[n][1] for n in NAMES):return GoalResponse.REJECT
        with self.lock:
            if self.busy:return GoalResponse.REJECT
            self.busy=True
        self.busy_pub.publish(Bool(data=True))
        return GoalResponse.ACCEPT

    def command(self,name,position):
        self.pub.publish(JointSingleCommand(name=name,cmd=float(position)))

    def register(self,name,reg):
        response=self.rpc(self.registers,RegisterValues.Request(cmd_type='single',name=name,reg=reg))
        if len(response.values)!=1:raise SequenceError(f'{name} {reg} unavailable')
        return int(response.values[0])

    @staticmethod
    def goal_tick(position):
        # Same float32 conversion and truncation as the vendor XL430 SDK.
        def f32(v):return struct.unpack('f',struct.pack('f',v))[0]
        q=f32(position);pi=f32(math.pi)
        return int(f32(f32(f32(q*2048.0)/pi)+2048.0))

    def wait_joint(self,name,target,handle):
        expected=self.goal_tick(target)
        while True:
            if handle.is_cancel_requested:
                q,_=self.snapshot();self.command(name,q[name])
                raise SequenceError('canceled; current position sent to active joint')
            # Exact device target acknowledgment avoids accepting a stale
            # in-position flag before the single-joint command is processed.
            if self.register(name,'Goal_Position')==expected:
                # Use the actuator's own Moving register, without introducing
                # an application-level angle tolerance or movement timeout.
                # Moving=0 is a stop indication, not proof of target accuracy.
                if self.register(name,'Moving')==0:
                    # Wait for a joint-state sample received after the stop
                    # observation, so the next joint starts from fresh state.
                    stopped_at=time.monotonic()
                    while True:
                        q,_=self.snapshot()
                        if handle.is_cancel_requested:
                            self.command(name,q[name]);raise SequenceError('canceled; current position sent to active joint')
                        with self.lock:received=self.received
                        if received>=stopped_at:return
                        time.sleep(.02)
            time.sleep(.2)

    def execute(self,handle):
        result=FollowJointTrajectory.Result();result.error_code=result.INVALID_GOAL;switched=False
        try:
            trajectory=handle.request.trajectory
            indices=list(range(0,len(trajectory.points),3))
            if indices[-1]!=len(trajectory.points)-1:indices.append(len(trajectory.points)-1)
            self.snapshot();self.get_logger().info(f'Sequential trajectory: {len(indices)}/{len(trajectory.points)} points')
            if handle.is_cancel_requested:raise SequenceError('canceled')
            if self.controller_state()!='active':raise SequenceError('arm controller is not active (check selected mode)')
            self.switch_controller(False);switched=True
            for index in indices:
                target=dict(zip(trajectory.joint_names,trajectory.points[index].positions))
                for name in NAMES:
                    current,base=self.snapshot()
                    if self.goal_tick(target[name])==self.goal_tick(current[name]):continue
                    if handle.is_cancel_requested:raise SequenceError('canceled')
                    self.get_logger().info(f'Point {index}: commanding {name}: {current[name]:.4f} -> {target[name]:.4f} rad')
                    self.command(name,target[name]);self.wait_joint(name,target[name],handle)
            self.switch_controller(True);switched=False
            result.error_code=result.SUCCESSFUL;handle.succeed()
        except Exception as exc:
            result.error_string=str(exc);self.get_logger().error(result.error_string)
            if handle.is_cancel_requested:handle.canceled()
            elif handle.is_active:handle.abort()
        finally:
            if switched:
                try:self.switch_controller(True)
                except Exception as exc:self.get_logger().error('Failed to reactivate controller: '+str(exc))
            with self.lock:self.busy=False
            self.busy_pub.publish(Bool(data=False))
        return result

def main():
    rclpy.init();node=SequentialExecutor();executor=MultiThreadedExecutor(num_threads=6);executor.add_node(node)
    try:executor.spin()
    finally:
        executor.shutdown();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
