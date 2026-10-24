#!/usr/bin/env python3
"""Exercise the actual Nav2 BT actions in a fresh, idle headless test session.

This test is the sole control-permission writer while the mission is idle. It
does not inject detections, localization, maps, scans, or controller velocities.
"""
import json
import math
from pathlib import Path
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from std_msgs.msg import String, UInt8
from std_srvs.srv import Trigger
from tony_slam_traffic.common import latched


def main():
    rclpy.init();node=Node('topological_bt_check',parameter_overrides=[Parameter('use_sim_time',value=True)])
    state={};events=[];commands=[];flags=[16]; pipeline={}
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
    pub=node.create_publisher(UInt8,'/mission/control',1)
    updater=node.create_publisher(PoseStamped,'/goal_update',1)
    timer=node.create_timer(.1,lambda:pub.publish(UInt8(data=flags[0])))
    def wait(predicate,seconds,label):
        end=time.monotonic()+seconds
        while not predicate():
            if time.monotonic()>end:raise AssertionError(label+' '+str(events[-12:]))
            rclpy.spin_once(node,timeout_sec=.03)
    def observe(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.03)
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
        updater.publish(pose)
        goal=NavigateToPose.Goal();goal.pose=pose
        goal.behavior_tree=str(Path(get_package_share_directory('tony_slam'))/'config/topological_navigation.xml')
        future=nav.send_goal_async(goal);wait(future.done,10,'goal acceptance')
        handle=future.result();assert handle.accepted
        # Initial no-geometry mode must wait rather than abort or drive.
        observe(1.);assert handle.status in (1,2)
        assert all(abs(c[1])+abs(c[2])<.001 for c in commands[-10:])
        flags[0]=2
        wait(lambda:any(e[1]=='observe:success' for e in events),20,'spin observation sequence')
        turn=abs(math.atan2(math.sin(state['mission']['pose'][2]-start[2]),math.cos(state['mission']['pose'][2]-start[2])))
        assert turn<.16,turn
        assert max(abs(c[2]) for c in commands)>.1
        flags[0]=16;observe(.4)
        flags[0]=4
        wait(lambda:any(e[1]=='backup:success' for e in events),15,'backup sequence')
        assert min(c[1] for c in commands)<-.02
        assert min(c[1] for c in pipeline['/wheel/odometry'])<-.02
        assert min(c[1] for c in pipeline['/odometry/filtered'])<-.02
        # Publisher failure must halt the active branch and reach zero.
        flags[0]=2;observe(.6);node.destroy_timer(timer);lost=time.monotonic()
        wait(lambda:any(t>lost and e=='observe:halt' for t,e in events),1.5,'heartbeat cancels observation')
        # Cancellation is followed by the existing acceleration-limited native
        # smoother/physical braking, not an instantaneous velocity jump.
        wait(lambda:len(commands)>10 and all(abs(c[1])+abs(c[2])<.001 for c in commands[-10:]),4.,'settled zero command')
        future=handle.cancel_goal_async();wait(future.done,10,'cancel response')
        result=handle.get_result_async();wait(result.done,10,'canceled result')
        assert result.result().status==5
        report=dict(events=events,commands=commands,pipeline=pipeline,return_heading_error=turn,cancel_status=5,
                    heartbeat_loss_stops=True,heartbeat_stop_seconds=time.monotonic()-lost,
                    final_mission=state['mission'])
        Path('/tmp/tony_continuous_bt_check.json').write_text(json.dumps(report,indent=2))
        print('PASS actual Nav2 spin, backup, heartbeat loss and cancellation')
    finally:
        Path('/tmp/tony_continuous_bt_trace.json').write_text(json.dumps(
            dict(events=events,commands=commands,pipeline=pipeline,state=state),indent=2))
        pub.publish(UInt8(data=0));node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
