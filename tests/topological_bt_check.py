#!/usr/bin/env python3
"""Exercise the actual Nav2 BT actions in a fresh, idle headless test session.

This test sends one fixed destination while the mission is idle. It
does not inject detections, localization, maps, scans, or controller velocities.
"""
import json
from pathlib import Path
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tony_slam_traffic.common import latched


def main():
    rclpy.init();node=Node('topological_bt_check',parameter_overrides=[Parameter('use_sim_time',value=True)])
    state={};events=[];commands=[]; pipeline={}
    subs=[node.create_subscription(String,'/mission/state',lambda m:state.update(mission=json.loads(m.data)),latched()),
          node.create_subscription(String,'/traffic/test/session',lambda m:state.update(session=json.loads(m.data)),latched()),
          node.create_subscription(String,'/traffic/state',lambda m:state.update(traffic=json.loads(m.data)),latched()),
          node.create_subscription(String,'/mission/bt_event',lambda m:events.append([time.monotonic(),m.data]),20),
          node.create_subscription(Twist,'/cmd_vel',lambda m:commands.append([time.monotonic(),m.linear.x,m.angular.z]),10)]
    for topic in ['/cmd_vel_nav','/traffic/nav_cmd_vel']:
        pipeline[topic]=[]
        subs.append(node.create_subscription(Twist,topic,lambda m,t=topic:pipeline[t].append(
            [time.monotonic(),m.linear.x,m.angular.z]),10))
    for topic in ['/wheel/odometry_raw','/wheel/odometry','/odometry/filtered']:
        pipeline[topic]=[]
        subs.append(node.create_subscription(Odometry,topic,lambda m,t=topic:pipeline[t].append(
            [time.monotonic(),m.twist.twist.linear.x,m.twist.twist.angular.z]),10))
    def wait(predicate,seconds,label):
        end=time.monotonic()+seconds
        while not predicate():
            if time.monotonic()>end:raise AssertionError(label+' '+str(events[-12:]))
            rclpy.spin_once(node,timeout_sec=.03)
    try:
        wait(lambda:state.get('session',{}).get('phase')=='ready',90,'session')
        reset=node.create_client(Trigger,'/traffic/test/reset')
        wait(reset.service_is_ready,10,'reset available');old=state['session']['generation']
        future=reset.call_async(Trigger.Request());wait(future.done,10,'reset accepted')
        assert future.result().success
        wait(lambda:state.get('session',{}).get('generation',0)>old and state['session']['phase']=='ready',100,'fresh session')
        wait(lambda:state.get('mission',{}).get('pose') and not state.get('traffic',{}).get('stop_required',True),15,'healthy idle')
        start=state['mission']['pose'];assert state['mission']['phase']=='idle'
        nav=ActionClient(node,NavigateToPose,'/navigate_to_pose')
        wait(nav.server_is_ready,15,'action ready')
        pose=PoseStamped();pose.header.frame_id='map';pose.header.stamp=node.get_clock().now().to_msg()
        pose.pose.position.x=start[0]+.8;pose.pose.position.y=start[1];pose.pose.orientation.w=1.
        future=nav.send_goal_async(NavigateToPose.Goal(pose=pose))
        wait(future.done,10,'goal acceptance')
        handle=future.result();assert handle.accepted
        wait(lambda:any(abs(c[1])>.01 for c in commands),20,'Nav2 produces motion without topology permissions')
        future=handle.cancel_goal_async();wait(future.done,10,'cancel response')
        result=handle.get_result_async();wait(result.done,10,'canceled result')
        assert result.result().status==5
        wait(lambda:len(commands)>10 and all(abs(c[1])+abs(c[2])<.001 for c in commands[-10:]),5.,'settled stop')
        print('PASS fixed Nav2 goal, motion and cancellation')
    finally:
        Path('/tmp/tony_continuous_bt_trace.json').write_text(json.dumps(
            dict(events=events,commands=commands,pipeline=pipeline,state=state),indent=2))
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
