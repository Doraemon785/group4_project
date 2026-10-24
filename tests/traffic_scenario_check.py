#!/usr/bin/env python3
"""Run against a fresh traffic_test launch with initial_stop:=true.

Uses real Gazebo camera/laser data. No synthetic detection messages are injected.
"""
import json
from copy import deepcopy
import math
from pathlib import Path
import time
import cv2
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from gazebo_msgs.srv import GetEntityState
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool
from nav2_msgs.action import NavigateToPose, NavigateThroughPoses
from tony_slam_traffic.common import latched


def main():
    rclpy.init();node=Node('traffic_scenario_check',parameter_overrides=[Parameter('use_sim_time',value=True)])
    state={};scans={};images={};bridge=CvBridge();report={}
    output=Path('/tmp/tony_traffic_checks');output.mkdir(exist_ok=True)
    subscriptions=[]
    for topic in ['/traffic/state','/perception/markers','/perception/filter_status']:
        subscriptions.append(node.create_subscription(String,topic,
            lambda m,t=topic:state.update({t:json.loads(m.data)}),latched() if topic=='/traffic/state' else 10))
    subscriptions.append(node.create_subscription(OccupancyGrid,'/map',lambda m:state.update(map=m),latched()))
    subscriptions.append(node.create_subscription(Twist,'/cmd_vel',lambda m:state.update(command=m),10))
    for topic in ['/scan','/scan_slam']:
        subscriptions.append(node.create_subscription(LaserScan,topic,
            lambda m,t=topic:scans.update({t:m}),qos_profile_sensor_data))
    for topic in ['/camera/image_raw','/perception/markers/image']:
        subscriptions.append(node.create_subscription(Image,topic,
            lambda m,t=topic:images.update({t:m}),qos_profile_sensor_data))
    clients={name:node.create_client(SetBool,'/traffic/test/'+name)
             for name in ['set_stop','set_light','set_green']}
    physical=node.create_client(GetEntityState,'/traffic/test/gazebo/get_entity_state')
    navigation=ActionClient(node,NavigateToPose,'/navigate_to_pose')
    handle=None
    def wait(predicate,seconds,description):
        deadline=time.monotonic()+seconds
        while not predicate():
            if time.monotonic()>deadline:
                raise AssertionError(description+'; state='+str({k:v for k,v in state.items() if k not in ['map','command']}))
            rclpy.spin_once(node,timeout_sec=.05)
    def observe(seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.05)
    def call(name,value):
        wait(clients[name].service_is_ready,15,name+' available')
        future=clients[name].call_async(SetBool.Request(data=value));wait(future.done,20,name)
        assert future.result().success,future.result().message
    def pose():
        future=physical.call_async(GetEntityState.Request(name='tony_slam_robot',reference_frame='world'))
        wait(future.done,10,'physical robot pose');assert future.result().success
        p=future.result().state.pose.position;return np.array([p.x,p.y])
    def save_image(name):
        for topic,image in images.items():
            suffix='raw' if topic=='/camera/image_raw' else 'annotated'
            cv2.imwrite(str(output/(name+'_'+suffix+'.png')),bridge.imgmsg_to_cv2(image,'bgr8'))
    def locked():return state.get('/traffic/state',{}).get('stop_required',True)
    try:
        wait(lambda: 'map' in state and '/scan_slam' in scans and physical.service_is_ready(),60,'first filtered map')
        observe(1);save_image('initial_stop')
        assert state['/traffic/state']['stop_sign'], 'Real STOP image was not recognized'
        assert not state['/traffic/state']['waiting_green'], 'STOP misclassified as a red ball'
        assert any(o['kind']==1 for o in state['/perception/markers']['objects'])
        wait(lambda:state.get('/perception/filter_status',{}).get('vision_matched',0)>0,
             6,'successful STOP laser association')
        diagnostic=state['/perception/filter_status']
        report['initial_stop_recognition']=state['/perception/markers']
        report['filter_initial_stop']=diagnostic
        grid=state['map'];data=np.asarray(grid.data).reshape(grid.info.height,grid.info.width)
        xs=grid.info.origin.position.x+(np.arange(grid.info.width)+.5)*grid.info.resolution
        ys=grid.info.origin.position.y+(np.arange(grid.info.height)+.5)*grid.info.resolution
        roi=data[np.ix_(np.abs(ys)<.08,np.abs(xs-1.6)<.08)]
        report['initial_stop_map_roi']={'cells':int(roi.size),'occupied':int(np.count_nonzero(roi>50))}
        assert roi.size and np.count_nonzero(roi>50)==0,report['initial_stop_map_roi']
        wait(navigation.server_is_ready,20,'public navigation proxy')
        request=NavigateToPose.Goal();request.pose.header.frame_id='map'
        request.pose.header.stamp=node.get_clock().now().to_msg()
        request.pose.pose.position.x=.8;request.pose.pose.orientation.w=1.
        future=navigation.send_goal_async(request);wait(future.done,10,'queued goal')
        handle=future.result();assert handle.accepted
        initial=pose();observe(1);assert np.linalg.norm(pose()-initial)<.015,'Robot moved during STOP'
        call('set_stop',False);wait(lambda:not locked(),5,'STOP removal releases its lock')
        wait(lambda: 'command' in state and state['command'].linear.x>.02,20,'navigation resumes')
        observe(.3)
        call('set_light',True)
        wait(lambda:state['/traffic/state']['waiting_green'],5,'red ball recognition')
        observe(.5);save_image('red_ball')
        held=pose();observe(1.2)
        drift=float(np.linalg.norm(pose()-held));assert drift<.015,drift
        assert state['command'].linear.x==0 and state['command'].angular.z==0
        report['red_hold_drift_m']=drift
        call('set_light',False);observe(1)
        assert state['/traffic/state']['waiting_green'],'Removing red ball released the latch'
        call('set_green',True);call('set_light',True)
        wait(lambda:not state['/traffic/state']['waiting_green'],5,'green ball releases red latch')
        save_image('green_ball')
        # STOP and red locks are independent, even when both test objects are used.
        call('set_stop',True);wait(lambda:state['/traffic/state']['stop_sign'],5,'STOP reappearance')
        observe(.6);assert locked(),'Green ball incorrectly released STOP lock'
        call('set_stop',False);wait(lambda:not locked(),5,'second STOP removal')
        call('set_light',False)
        result=handle.get_result_async();wait(result.done,45,'original goal resumes and finishes')
        assert result.result().status==4,result.result().status
        report['navigation_status']=result.result().status
        report['physical_displacement_m']=float(np.linalg.norm(pose()-initial))
        assert report['physical_displacement_m']>.3
        route_client=ActionClient(node,NavigateThroughPoses,'/navigate_through_poses')
        wait(route_client.server_is_ready,10,'route proxy')
        route=NavigateThroughPoses.Goal()
        for x in [.95,1.15]:
            point=deepcopy(request.pose);point.pose.position.x=x
            point.header.stamp=node.get_clock().now().to_msg();route.poses.append(point)
        future=route_client.send_goal_async(route);wait(future.done,10,'route acceptance')
        handle=future.result();assert handle.accepted
        result=handle.get_result_async();wait(result.done,45,'multi-point route')
        assert result.result().status==4,result.result().status
        report['route_status']=result.result().status
        pubs=[p.node_name for p in node.get_publishers_info_by_topic('/cmd_vel')]
        assert pubs==['traffic_velocity_gate'],pubs
        report['final_velocity_publishers']=pubs
        report['status']='passed'
        (output/'result.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,ensure_ascii=False))
    finally:
        if handle is not None and handle.status not in [4,5,6]:handle.cancel_goal_async()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
