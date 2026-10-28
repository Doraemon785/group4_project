#!/usr/bin/env python3
"""Check native dragging in local Mock domain201; no trajectory is sent.

Select planning group arm in RViz first and leave the GUI idle during the check.
"""
import json
import math
import os
import time
import xml.etree.ElementTree as ET

assert os.environ.get('ROS_DOMAIN_ID') == '201'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'

import rclpy
from controller_manager_msgs.srv import ListHardwareComponents
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetPositionFK
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from visualization_msgs.msg import InteractiveMarkerFeedback, InteractiveMarkerControl
from visualization_msgs.srv import GetInteractiveMarkers


def main():
    rclpy.init()
    node = rclpy.create_node('arm_mock_drag_check')
    latest = []
    node.create_subscription(JointState, '/px100/joint_states', latest.append, 20)
    ns = '/rviz_moveit_motion_planning_display/robot_interaction_interactive_marker_topic'
    feedback = node.create_publisher(InteractiveMarkerFeedback, ns+'/feedback', 10)

    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)

    def call(kind, name, request):
        client = node.create_client(kind, name)
        try:
            assert client.wait_for_service(timeout_sec=15), name
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            assert future.done(), name
            return future.result()
        finally:
            node.destroy_client(client)

    def marker():
        result = call(GetInteractiveMarkers, ns+'/get_interactive_markers',
                      GetInteractiveMarkers.Request())
        matches = [m for m in result.markers if m.name == 'EE:goal_px100/ee_gripper_link']
        assert len(matches) == 1, 'Select planning group arm and enable Query Goal State'
        return matches[0]

    def drag(m, pose):
        for event in [InteractiveMarkerFeedback.MOUSE_DOWN,
                      InteractiveMarkerFeedback.POSE_UPDATE, InteractiveMarkerFeedback.MOUSE_UP]:
            msg = InteractiveMarkerFeedback(header=m.header, marker_name=m.name,
                                            client_id='mock_drag_check',
                                            event_type=event, pose=pose)
            feedback.publish(msg)
            spin(.15)
        spin(.8)

    try:
        hw = call(ListHardwareComponents, '/px100/controller_manager/list_hardware_components',
                  ListHardwareComponents.Request()).component
        assert len(hw) == 1 and hw[0].class_type == 'mock_components/GenericSystem'
        params = call(GetParameters, '/move_group/get_parameters',
                      GetParameters.Request(names=['robot_description_semantic']))
        semantic = ET.fromstring(params.values[0].string_value)
        states = {s.get('name'): s for s in semantic.findall("group_state[@group='hand']")}
        assert 'closed' not in states
        assert float(states['min_closed'].find("joint[@name='left_finger']").get('value')) == .015
        assert float(states['min_closed'].find("joint[@name='right_finger']").get('value')) == -.015
        spin(.5)
        assert latest
        original = marker()
        assert any(c.interaction_mode == InteractiveMarkerControl.MOVE_AXIS for c in original.controls)
        assert abs(original.scale-.18) < 1e-6
        before = dict(zip(latest[-1].name, latest[-1].position))
        names = ['waist', 'shoulder', 'elbow', 'wrist_angle', 'left_finger', 'right_finger']
        state = RobotState(joint_state=JointState(name=names, position=[.2,.25,-.25,.1,.026,-.026]))
        req = GetPositionFK.Request(robot_state=state, fk_link_names=['px100/ee_gripper_link'])
        req.header.frame_id = original.header.frame_id
        target = call(GetPositionFK, '/compute_fk', req)
        assert target.error_code.val == 1
        pose = target.pose_stamped[0].pose
        drag(original, pose)
        moved = marker()
        a, b = moved.pose.position, pose.position
        error = math.dist((a.x,a.y,a.z), (b.x,b.y,b.z))
        assert error < .001, (moved.pose, pose)
        after = dict(zip(latest[-1].name, latest[-1].position))
        assert all(abs(after[k]-v) < 1e-8 for k,v in before.items()), 'Dragging must not execute'
        drag(moved, original.pose)
        print(json.dumps({'backend': hw[0].class_type, 'min_closed': [.015,-.015],
                          'marker_name': original.name, 'marker_scale': original.scale,
                          'drag_target_error_m': error, 'joint_states_unchanged': True,
                          'trajectories_sent': 0, 'physical_commands_sent': False,
                          'goal_marker_restored': True}, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
