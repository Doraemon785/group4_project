#!/usr/bin/env python3
"""Fault-inject missing structure into an isolated test mission, then restore it.

Run only in the owned headless test session after its lap completes. Replace
that idle mission process with the identical installed executable whose two
geometry inputs are forwarded through test topics. Native SLAM/Nav2/traffic
and raw safety sensing are untouched; no control permissions are injected.
"""
from copy import deepcopy
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_prefix,get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tony_slam_traffic.common import latched


def main():
    rclpy.init();node=Node('topology_observation_fault_test');state={};history=[];events=[];commands=[]
    degraded=[False];child=None
    map_pub=node.create_publisher(OccupancyGrid,'/test/topology_map',latched())
    scan_pub=node.create_publisher(LaserScan,'/test/topology_scan',qos_profile_sensor_data)
    def forward_map(message):
        state['map']=message
        output=deepcopy(message)
        if degraded[0]:output.data=[0 if v>65 else v for v in message.data]
        map_pub.publish(output)
    def forward_scan(message):
        output=deepcopy(message)
        if degraded[0]:output.ranges=[float('nan')]*len(output.ranges)
        scan_pub.publish(output)
    def mission(message):
        state['mission']=json.loads(message.data)
        history.append([time.monotonic(),state['mission']])
    subs=[node.create_subscription(OccupancyGrid,'/map',forward_map,latched()),
          node.create_subscription(LaserScan,'/scan_slam',forward_scan,qos_profile_sensor_data),
          node.create_subscription(String,'/mission/state',mission,latched()),
          node.create_subscription(String,'/mission/bt_event',lambda m:events.append([time.monotonic(),m.data]),20),
          node.create_subscription(Twist,'/cmd_vel',lambda m:commands.append([time.monotonic(),m.linear.x,m.angular.z]),10)]
    def wait(predicate,seconds,label):
        end=time.monotonic()+seconds
        while not predicate():
            if time.monotonic()>end:raise AssertionError(label+' '+str(state.get('mission')))
            rclpy.spin_once(node,timeout_sec=.03)
    def call(name):
        client=node.create_client(Trigger,name);wait(client.service_is_ready,10,name)
        future=client.call_async(Trigger.Request());wait(future.done,10,name+' reply')
        assert future.result().success,future.result().message
        node.destroy_client(client)
    try:
        wait(lambda:state.get('mission',{}).get('phase') in ('done','idle','canceled') and 'map' in state,10,'inactive mission')
        # Match domain + exact executable basename, never a broad process kill.
        targets=[]
        for process in Path('/proc').iterdir():
            if not process.name.isdigit():continue
            try:
                args=process.joinpath('cmdline').read_bytes().split(b'\0')
                env=process.joinpath('environ').read_bytes().split(b'\0')
                if any(arg.endswith(b'/topological_mission.py') for arg in args) and (
                        ('ROS_DOMAIN_ID='+os.environ['ROS_DOMAIN_ID']).encode() in env):
                    targets.append(int(process.name))
            except (OSError,PermissionError):pass
        assert len(targets)==1,targets
        os.kill(targets[0],signal.SIGTERM)
        wait(lambda:not Path('/proc/'+str(targets[0])).exists(),8,'old mission stopped')
        share=Path(get_package_share_directory('tony_slam'))
        log=open('/tmp/tony_observation_injected_node.log','w')
        child=subprocess.Popen([str(Path(get_package_prefix('tony_slam'))/'lib/tony_slam/topological_mission.py'),
            '--ros-args','--params-file',str(share/'config/topological_control.yaml'),
            '-p','route_file:='+str(share/'config/topological_route.yaml'),
            '-p','behavior_tree:='+str(share/'config/topological_navigation.xml'),
            '-r','/map:=/test/topology_map','-r','/scan_slam:=/test/topology_scan'],
            stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        wait(lambda:state.get('mission',{}).get('phase')=='idle' and state['mission'].get('ready'),20,'replacement mission ready')
        call('/mission/start');degraded[0]=True;forward_map(state['map'])
        wait(lambda:any(s.get('recovery')=='observe' for _,s in history),12,'automatic observation decision')
        wait(lambda:any(e=='observe:success' for _,e in events),18,'automatic native spin success')
        wait(lambda:any(e=='backup:success' for _,e in events),15,'automatic checked backup success')
        assert any(abs(c[2])>.1 for c in commands) and any(c[1]<-.02 for c in commands)
        restored=time.monotonic();degraded[0]=False;forward_map(state['map'])
        wait(lambda:state['mission']['phase']=='running' and state['mission'].get('geometry_ready'),10,'fresh structure restores tracking')
        call('/mission/cancel')
        wait(lambda:state['mission']['phase']=='canceled',5,'cancel')
        wait(lambda:len(commands)>10 and all(abs(c[1])+abs(c[2])<.001 for c in commands[-10:]),5,'settled stop')
        Path('/tmp/tony_continuous_observation_check.json').write_text(json.dumps(
            dict(events=events,mission_history=history,commands=commands,restored=restored,
                 final=state['mission']),indent=2))
        print('PASS automatic uncertainty -> observation -> backup -> structure recovery -> cancel')
    finally:
        if child is not None:
            child.terminate()
            try:child.wait(timeout=8)
            except subprocess.TimeoutExpired:child.kill();child.wait()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
