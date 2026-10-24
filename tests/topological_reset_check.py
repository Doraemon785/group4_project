#!/usr/bin/env python3
"""Reset during a real automatic STOP hold, then verify explicit cancellation."""
import json
import math
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from action_msgs.msg import GoalStatusArray
from gazebo_msgs.srv import GetEntityState,GetModelList
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import Twist
from tony_slam_traffic.common import latched
from tony_slam_traffic.session import TrafficSessionManager


def main():
    rclpy.init();node=Node('topological_reset_check');state={};subs=[];report={}
    for topic in ['/mission/state','/scenario/state','/traffic/state','/traffic/test/session','/traffic/test/state']:
        subs.append(node.create_subscription(String,topic,lambda m,t=topic:state.update({t:json.loads(m.data)}),latched()))
    subs.append(node.create_subscription(GoalStatusArray,'/navigate_to_pose/_action/status',lambda m:state.update(goals=m.status_list),latched()))
    subs.append(node.create_subscription(Twist,'/cmd_vel',lambda m:state.update(command=m),10))
    clients={name:node.create_client(Trigger,topic) for name,topic in [('reset','/traffic/test/reset'),('start','/mission/start'),('cancel','/mission/cancel')]}
    physical=node.create_client(GetEntityState,'/traffic/test/gazebo/get_entity_state')
    models=node.create_client(GetModelList,'/get_model_list')
    def wait(predicate,timeout,label):
        deadline=time.monotonic()+timeout
        while not predicate():
            if time.monotonic()>deadline:raise AssertionError(label+' '+str({k:v for k,v in state.items() if k not in ['goals','command']}))
            rclpy.spin_once(node,timeout_sec=.05)
    def call(client,request):
        wait(client.service_is_ready,10,'service '+client.srv_name);future=client.call_async(request)
        wait(future.done,20,'reply '+client.srv_name);result=future.result();assert result.success,result
        return result
    def pose():
        p=call(physical,GetEntityState.Request(name='tony_slam_robot',reference_frame='world')).state.pose.position
        return [p.x,p.y]
    def observe(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
    def reset():
        old=state['/traffic/test/session'].copy();call(clients['reset'],Trigger.Request())
        wait(lambda:state.get('/traffic/test/session',{}).get('generation',0)>old['generation'] and state['/traffic/test/session']['phase']=='ready',100,'new generation')
        wait(lambda:state.get('/mission/state',{}).get('phase')=='idle' and not state.get('/traffic/state',{}).get('stop_required',True),15,'fresh idle state')
        assert not TrafficSessionManager.group_alive(old['stack_pid'])
        return old
    try:
        wait(lambda:state.get('/traffic/test/session',{}).get('phase')=='ready',100,'initial stack')
        reset();initial=pose();report['initial_pose']=initial
        call(clients['start'],Trigger.Request())
        wait(lambda:state.get('/scenario/state',{}).get('events',{}).get('stop',{}).get('phase')=='holding',100,'real halfway STOP hold')
        assert state['/mission/state']['corners_completed']==1
        assert state['/traffic/state']['stop_sign']
        wait(lambda:any(goal.status==2 for goal in state.get('goals',[])),5,'pending public goal')
        old_goal=next(goal.goal_info.goal_id for goal in state['goals'] if goal.status==2)
        report['dirty_mission']=state['/mission/state'];report['dirty_scenario']=state['/scenario/state']
        old=reset();restored=pose();assert math.dist(initial,restored)<.025,(initial,restored)
        assert state['/scenario/state']['events']=={}
        assert not state['/traffic/test/state']['stop_present'] and not state['/traffic/test/state']['light_present']
        assert state['/traffic/test/state']['color']=='red'
        assert not [n for n in call(models,GetModelList.Request()).model_names if n.startswith('traffic_test_')]
        result_client=node.create_client(NavigateToPose.Impl.GetResultService,'/navigate_to_pose/_action/get_result')
        wait(result_client.service_is_ready,10,'new action server')
        future=result_client.call_async(NavigateToPose.Impl.GetResultService.Request(goal_id=old_goal))
        wait(future.done,10,'old goal result');assert future.result().status==0
        observe(1.);assert math.dist(pose(),restored)<.01
        report.update(restored_pose=restored,old_goal_status=0,new_session=state['/traffic/test/session'])
        call(clients['start'],Trigger.Request())
        deadline=time.monotonic()+20
        while time.monotonic()<deadline and math.dist(pose(),restored)<.06:observe(.2)
        assert math.dist(pose(),restored)>.04
        cancel_position=pose();cancel_time=time.monotonic()
        call(clients['cancel'],Trigger.Request());wait(lambda:state['/mission/state']['phase']=='canceled',5,'canceled state')
        def stopped():
            body=call(physical,GetEntityState.Request(name='tony_slam_robot',reference_frame='world')).state
            command=state.get('command')
            return command is not None and command.linear.x==0. and command.angular.z==0. and math.hypot(body.twist.linear.x,body.twist.linear.y)<.01 and abs(body.twist.angular.z)<.04
        wait(stopped,5,'native cancellation and physical deceleration')
        observe(.4);held=pose();count=state['/mission/state']['goal_count'];observe(1.5)
        assert math.dist(pose(),held)<.015
        assert state['/mission/state']['goal_count']==count
        assert state['command'].linear.x==0. and state['command'].angular.z==0.
        report.update(cancel_state=state['/mission/state'],cancel_drift_m=math.dist(pose(),held),
                      cancel_stopping_distance_m=math.dist(held,cancel_position),cancel_observation_seconds=time.monotonic()-cancel_time)
        assert report['cancel_stopping_distance_m']<.10,report['cancel_stopping_distance_m']
        Path('/tmp/tony_topological_reset_check.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report,indent=2));print('PASS reset and cancel')
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
