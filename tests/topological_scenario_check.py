#!/usr/bin/env python3
"""Observe a cold SLAM lap. Simulation truth is independent test evidence only."""
import argparse
import json
import math
from pathlib import Path
import time
import numpy as np
import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import GetEntityState
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rcl_interfaces.srv import GetParameters
from geometry_msgs.msg import Twist
from tony_slam_traffic.common import latched


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--events',action='store_true')
    parser.add_argument('--start',action='store_true')
    parser.add_argument('--reset',action='store_true')
    parser.add_argument('--output',default='/tmp/tony_topological_check.json')
    parser.add_argument('--timeout',type=float,default=650.)
    args=parser.parse_args()
    rclpy.init();node=Node('topological_scenario_check');state={};subs=[];trajectory=[];holds=[];last=None;map_checks={}
    commands=[]; mission_samples=[]
    subs.append(node.create_subscription(Twist,'/cmd_vel',lambda m:commands.append(
        [time.monotonic(),m.linear.x,m.angular.z]),10))
    for topic in ['/mission/state','/scenario/state','/traffic/state','/traffic/test/session']:
        subs.append(node.create_subscription(String,topic,lambda m,t=topic:state.update({t:json.loads(m.data)}),latched()))
    subs.append(node.create_subscription(OccupancyGrid,'/map',lambda m:state.update(map=m),latched()))
    client=node.create_client(GetEntityState,'/traffic/test/gazebo/get_entity_state')
    starter=node.create_client(Trigger,'/mission/start');start_future=None
    resetter=node.create_client(Trigger,'/traffic/test/reset');reset_future=None;reset_generation=None
    reset_ready=not args.reset
    deadline=time.monotonic()+args.timeout;next_pose=0.;future=None;start_time=time.monotonic()
    try:
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
            mission=state.get('/mission/state',{})
            session=state.get('/traffic/test/session',{})
            if not reset_ready:
                if reset_future is None and session.get('phase')=='ready' and resetter.service_is_ready():
                    reset_generation=session['generation'];reset_future=resetter.call_async(Trigger.Request())
                if reset_future is not None and reset_future.done():
                    assert reset_future.result().success,reset_future.result().message
                    if session.get('generation',0)>reset_generation and session.get('phase')=='ready' and mission.get('phase')=='idle':
                        reset_ready=True;trajectory.clear();holds.clear();mission_samples.clear();commands.clear()
                continue
            if mission.get('active'):
                mission_samples.append(dict(wall_stamp=time.monotonic(),phase=mission.get('phase'),
                    goal=mission.get('goal'),updates=mission.get('goal_updates'),
                    corners=mission.get('corners_completed'),hold=state.get('/traffic/state',{}).get('stop_required',True)))
            signature=(mission.get('phase'),mission.get('corners_completed'),mission.get('goal_count'))
            if signature!=last:
                print(json.dumps({k:mission.get(k) for k in ['phase','corners_completed','goal_count','message','pose','goal']}),flush=True);last=signature
            if future is not None and future.done():
                result=future.result();future=None
                if result and result.success:
                    p=result.state.pose.position
                    trajectory.append([time.monotonic()-start_time,p.x,p.y])
                    if state.get('/traffic/state',{}).get('stop_required'):
                        holds.append([time.monotonic()-start_time,p.x,p.y,state['/traffic/state']])
                    if args.events and 'map' in state and mission.get('pose'):
                        from tony_slam_traffic.topology_geometry import yaw
                        for kind,event in state.get('/scenario/state',{}).get('events',{}).items():
                            if event.get('phase')!='holding':continue
                            m=state['map'];position=mission['pose'];theta=position[2]-yaw(result.state.pose.orientation)
                            delta=np.array(event['position'])-[p.x,p.y]
                            center=np.array([[math.cos(theta),-math.sin(theta)],[math.sin(theta),math.cos(theta)]])@delta+position[:2]
                            xs=m.info.origin.position.x+(np.arange(m.info.width)+.5)*m.info.resolution
                            ys=m.info.origin.position.y+(np.arange(m.info.height)+.5)*m.info.resolution
                            roi=np.array(m.data).reshape(m.info.height,m.info.width)[np.ix_(abs(ys-center[1])<.16,abs(xs-center[0])<.16)]
                            if roi.size:
                                old=map_checks.get(kind,dict(samples=0,maximum_occupied_cells=0))
                                map_checks[kind]=dict(samples=old['samples']+1,maximum_occupied_cells=max(old['maximum_occupied_cells'],int(np.count_nonzero(roi>65))))
            if future is None and time.monotonic()>=next_pose and client.service_is_ready():
                future=client.call_async(GetEntityState.Request(name='tony_slam_robot',reference_frame='world'));next_pose=time.monotonic()+.5
            if args.start and start_future is None and trajectory and mission.get('phase')=='idle' and mission.get('ready') and starter.service_is_ready():
                start_future=starter.call_async(Trigger.Request())
            if start_future is not None and start_future.done():
                assert start_future.result().success,start_future.result().message
            if mission.get('phase') in ['done','failed','canceled']:
                break
        mission=state.get('/mission/state',{})
        report={k:v for k,v in state.items() if k!='map'}
        report['trajectory']=trajectory;report['holds']=holds;report['elapsed_wall_seconds']=time.monotonic()-start_time
        report['temporary_objects_in_slam']=map_checks
        report['velocity_commands']=commands; report['mission_samples']=mission_samples
        configuration={}
        for target,names in [('planner_server',['GridBased.allow_unknown']),
                ('local_costmap/local_costmap',['plugins']),('global_costmap/global_costmap',['plugins'])]:
            query=node.create_client(GetParameters,'/'+target+'/get_parameters')
            if query.wait_for_service(timeout_sec=10):
                reply=query.call_async(GetParameters.Request(names=names))
                rclpy.spin_until_future_complete(node,reply,timeout_sec=10)
                values=reply.result().values
                configuration[target]=values[0].bool_value if target=='planner_server' else list(values[0].string_array_value)
        report['navigation_configuration']=configuration
        if trajectory:
            report['physical_return_error_m']=math.hypot(trajectory[-1][1]-trajectory[0][1],trajectory[-1][2]-trajectory[0][2])
        Path(args.output).write_text(json.dumps(report,indent=2))
        if 'map' in state:
            m=state['map'];np.savez(args.output+'.map.npz',grid=np.array(m.data).reshape(m.info.height,m.info.width),
                origin=[m.info.origin.position.x,m.info.origin.position.y],resolution=m.info.resolution,
                pose=mission.get('pose'))
        assert mission.get('phase')=='done',mission
        assert mission['corners_completed']==mission['expected_corners']==4
        assert report.get('physical_return_error_m',999)<.25,report.get('physical_return_error_m')
        assert len(node.get_publishers_info_by_topic('/map'))==1
        assert [p.node_name for p in node.get_publishers_info_by_topic('/cmd_vel')]==['traffic_velocity_gate']
        assert configuration['planner_server'] is False
        assert 'static_layer' not in configuration['local_costmap/local_costmap']
        assert 'static_layer' in configuration['global_costmap/global_costmap']
        if args.events:
            scenario=state.get('/scenario/state',{});assert not scenario.get('error'),scenario
            for kind in ['stop','light']:
                event=scenario.get('events',{}).get(kind,{})
                assert event.get('phase')=='complete',(kind,event)
                assert .5<=event['trigger_fraction']<.6,event
                assert any(item[3].get('stop_sign' if kind=='stop' else 'waiting_green') for item in holds)
            assert scenario['events']['light']['green_confirmed']
            assert set(map_checks)=={'stop','light'},map_checks
            assert all(value['maximum_occupied_cells']==0 for value in map_checks.values()),map_checks
        print('PASS: '+args.output,flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
