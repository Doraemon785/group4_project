#!/usr/bin/env python3
"""Destructive-to-the-test reset check; run against traffic_test.launch.py.

Moves the simulated robot, creates real props, then restores a fresh session.
"""
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from gazebo_msgs.srv import GetEntityState, GetModelList
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tony_slam_traffic.common import latched
from tony_slam_traffic.session import TrafficSessionManager


def main():
    rclpy.init()
    node = Node('traffic_reset_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
    state = {}
    subscriptions = []
    for topic in ['/traffic/test/session', '/traffic/test/state', '/traffic/state']:
        subscriptions.append(node.create_subscription(String, topic,
            lambda message, key=topic: state.update({key: json.loads(message.data)}), latched()))
    def map_received(message):
        state['known_cells'] = sum(value >= 0 for value in message.data)
    subscriptions.append(node.create_subscription(OccupancyGrid, '/map', map_received, latched()))
    subscriptions.append(node.create_subscription(Twist, '/cmd_vel', lambda m: state.update(command=m), 10))
    pose_client = node.create_client(GetEntityState, '/traffic/test/gazebo/get_entity_state')
    models = node.create_client(GetModelList, '/get_model_list')
    reset = node.create_client(Trigger, '/traffic/test/reset')
    fixtures = {name: node.create_client(SetBool, '/traffic/test/'+name)
                for name in ['set_stop', 'set_light']}
    nav = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    report = {}

    def wait(condition, seconds, label):
        deadline = time.monotonic() + seconds
        while not condition():
            if time.monotonic() > deadline:
                raise AssertionError(label + '; ' + str({k:v for k,v in state.items() if k != 'command'}))
            rclpy.spin_once(node, timeout_sec=.05)

    def call(client, request, label):
        wait(client.service_is_ready, 15, label+' available')
        future = client.call_async(request)
        wait(future.done, 25, label)
        value = future.result()
        assert value.success, getattr(value, 'message', getattr(value, 'status_message', label))
        return value

    def pose():
        p = call(pose_client, GetEntityState.Request(name='tony_slam_robot', reference_frame='world'), 'robot pose').state.pose.position
        return (p.x, p.y)

    def distance(a, b):
        return math.hypot(a[0]-b[0], a[1]-b[1])

    def observe(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)

    try:
        wait(lambda: state.get('/traffic/test/session', {}).get('phase') == 'ready', 100, 'initial readiness')
        session = state['/traffic/test/session'].copy()
        old_gids = [list(info.endpoint_gid) for info in node.get_publishers_info_by_topic('/map')]
        initial = pose()
        report['before'] = session
        report['initial_pose'] = initial
        wait(nav.server_is_ready, 10, 'navigation')
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = .8
        goal.pose.pose.orientation.w = 1.
        future = nav.send_goal_async(goal)
        wait(future.done, 10, 'goal acceptance')
        handle = future.result()
        assert handle.accepted
        moved = False
        deadline = time.monotonic() + 25
        while time.monotonic() < deadline:
            observe(.3)
            if distance(pose(), initial) > .10:
                moved = True
                break
        assert moved, 'Robot did not physically move before reset'
        call(fixtures['set_light'], SetBool.Request(data=True), 'show red ball')
        wait(lambda: state.get('/traffic/state', {}).get('waiting_green'), 6, 'red lock')
        call(fixtures['set_stop'], SetBool.Request(data=True), 'show STOP')
        wait(lambda: state.get('/traffic/state', {}).get('stop_sign'), 6, 'STOP lock')
        report['dirty_pose'] = pose()
        report['dirty_traffic'] = state['/traffic/state'].copy()
        call(reset, Trigger.Request(), 'full reset')
        wait(lambda: state.get('/traffic/test/session', {}).get('generation', 0) > session['generation']
             and state['/traffic/test/session']['phase'] == 'ready', 100, 'new session readiness')
        observe(1.)
        after = state['/traffic/test/session']
        assert after['stack_pid'] != session['stack_pid']
        assert not TrafficSessionManager.group_alive(session['stack_pid']), 'Old processes survived'
        restored = pose()
        assert distance(restored, initial) < .02, (initial, restored)
        physical_models = call(models, GetModelList.Request(), 'model list').model_names
        assert not [name for name in physical_models if name.startswith('traffic_test_')]
        traffic = state['/traffic/state']
        assert not any(traffic[key] for key in ['stop_required', 'stop_sign', 'waiting_green', 'vision_fault', 'scan_fault']), traffic
        scene = state['/traffic/test/state']
        assert not scene['stop_present'] and not scene['light_present'] and scene['color'] == 'red', scene
        assert scene['positions']['stop']['x'] == -3.501803
        assert scene['positions']['light']['y'] == 3.30
        new_gids = [list(info.endpoint_gid) for info in node.get_publishers_info_by_topic('/map')]
        assert new_gids and not any(gid in old_gids for gid in new_gids), 'Map publisher did not restart'
        # The new server must have no knowledge of the previous pending goal UUID.
        get_result = node.create_client(NavigateToPose.Impl.GetResultService, '/navigate_to_pose/_action/get_result')
        wait(get_result.service_is_ready, 10, 'new action result server')
        future = get_result.call_async(NavigateToPose.Impl.GetResultService.Request(goal_id=handle.goal_id))
        wait(future.done, 10, 'old goal query')
        assert future.result().status == 0, 'Old navigation goal survived reset'
        observe(1.5)
        assert distance(pose(), restored) < .01, 'Robot resumed an old goal'
        assert state['command'].linear.x == 0. and state['command'].angular.z == 0.
        report.update(after=after, restored_pose=restored, final_traffic=traffic,
                      map_publisher_replaced=True, old_goal_status=future.result().status,
                      final_known_cells=state['known_cells'])
        output = Path('/tmp/tony_traffic_reset_check.json')
        output.write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
