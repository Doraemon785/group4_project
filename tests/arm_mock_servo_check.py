#!/usr/bin/env python3
"""Exercise real upstream Servo/PoseTracking and JTCs in the local Mock domain202."""
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import time
import yaml

assert os.environ.get('ROS_DOMAIN_ID') == '202'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from geometry_msgs.msg import Pose
from moveit_msgs.msg import RobotState, CollisionObject
from moveit_msgs.srv import GetPositionFK, ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String, Int8, Bool
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import InteractiveMarkerFeedback as Feedback


def main():
    rclpy.init()
    n=rclpy.create_node('arm_mock_servo_check')
    joints=[]; statuses=[]; messages=[]
    n.create_subscription(JointState,'/px100/joint_states',joints.append,20)
    n.create_subscription(Int8,'/arm_servo/servo_status',lambda m:statuses.append(m.data),20)
    n.create_subscription(String,'/arm_servo/message',lambda m:messages.append(m.data),20)
    feedback=n.create_publisher(Feedback,
        '/rviz_moveit_motion_planning_display/robot_interaction_interactive_marker_topic/feedback',10)
    heartbeat=n.create_publisher(Empty,'/arm_servo/heartbeat',1)
    save=n.create_publisher(String,'/arm_servo/save_pose',1)
    timer=n.create_timer(.05,lambda:heartbeat.publish(Empty()))

    def spin(t):
        until=time.monotonic()+t
        while time.monotonic()<until:rclpy.spin_once(n,timeout_sec=.02)
    def call(kind,path,req):
        client=n.create_client(kind,path)
        try:
            assert client.wait_for_service(timeout_sec=20),path
            f=client.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=8)
            assert f.done(),path
            return f.result()
        finally:n.destroy_client(client)
    def controllers():
        return {c.name:c.state for c in call(ListControllers,
            '/px100/controller_manager/list_controllers',ListControllers.Request()).controller}
    def enabled(value):
        result=call(SetBool,'/arm_servo/set_enabled',SetBool.Request(data=value))
        assert result.success,result.message
    def fk():
        req=GetPositionFK.Request(robot_state=RobotState(joint_state=joints[-1]),
                                  fk_link_names=['px100/ee_gripper_link'])
        req.header.frame_id='base_link'
        result=call(GetPositionFK,'/compute_fk',req);assert result.error_code.val==1
        return result.pose_stamped[0].pose
    def event(kind,pose):
        msg=Feedback(marker_name='EE:goal_px100/ee_gripper_link',client_id='servo_fixture',
                     control_name='move',event_type=kind,pose=pose)
        msg.header.frame_id='world';msg.header.stamp=n.get_clock().now().to_msg()
        feedback.publish(msg)
    def distance(a,b):
        return math.dist((a.position.x,a.position.y,a.position.z),
                         (b.position.x,b.position.y,b.position.z))
    def unchanged(t):
        before=dict(zip(joints[-1].name,joints[-1].position));spin(t)
        after=dict(zip(joints[-1].name,joints[-1].position))
        assert max(abs(after[k]-v) for k,v in before.items())<1e-5,(before,after)
    try:
        hw=call(ListHardwareComponents,'/px100/controller_manager/list_hardware_components',
                ListHardwareComponents.Request()).component
        assert len(hw)==1 and hw[0].class_type=='mock_components/GenericSystem'
        deadline=time.monotonic()+15
        while not joints and time.monotonic()<deadline:spin(.1)
        assert joints,'Joint-state broadcaster did not become ready'
        deadline=time.monotonic()+15
        c=controllers()
        while time.monotonic()<deadline and not (c.get('arm_controller')=='active' and
              c.get('servo_controller')=='inactive' and c.get('gripper_controller')=='active'):
            spin(.1);c=controllers()
        assert c.get('arm_controller')=='active' and c.get('servo_controller')=='inactive',c
        unchanged(.5)
        # Reach the existing non-singular ready pose using the original planning JTC.
        action=ActionClient(n,FollowJointTrajectory,'/px100/arm_controller/follow_joint_trajectory')
        assert action.wait_for_server(timeout_sec=10)
        goal=FollowJointTrajectory.Goal();goal.trajectory.joint_names=['waist','shoulder','elbow','wrist_angle']
        p=JointTrajectoryPoint(positions=[0.,.4,-.4,0.]);p.time_from_start.sec=3
        goal.trajectory.points=[p]
        f=action.send_goal_async(goal);rclpy.spin_until_future_complete(n,f,timeout_sec=5)
        handle=f.result();assert handle.accepted
        f=handle.get_result_async();rclpy.spin_until_future_complete(n,f,timeout_sec=8)
        assert f.result().result.error_code==0
        spin(.5);start=fk()
        enabled(True);c=controllers()
        assert c['arm_controller']=='inactive' and c['servo_controller']=='active',c
        target=deepcopy(start);target.position.x-=.015;target.position.y+=.012;target.position.z+=.008
        event(Feedback.MOUSE_DOWN,start);spin(.1);event(Feedback.POSE_UPDATE,target)
        end=time.monotonic()+6
        while time.monotonic()<end:
            event(Feedback.KEEP_ALIVE,target);spin(.1)
        actual=fk();error=distance(actual,target)
        assert distance(start,actual)>.005,{'start':str(start),'actual':str(actual),'statuses':statuses[-20:],'messages':messages[-8:]}
        assert error<.008,{'error':error,'start':str(start),'actual':str(actual),'statuses':statuses[-20:]}
        event(Feedback.MOUSE_UP,target);spin(.4);unchanged(.4)
        # A real planning-scene object must stop the upstream Servo collision checker.
        collision_at=fk()
        box=CollisionObject(id='servo_collision_fixture',operation=CollisionObject.ADD)
        box.header.frame_id='base_link'
        box.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.12,.12,.12])]
        box.primitive_poses=[deepcopy(collision_at)];box.primitive_poses[0].orientation.w=1.
        box.primitive_poses[0].orientation.x=box.primitive_poses[0].orientation.y=box.primitive_poses[0].orientation.z=0.
        scene=ApplyPlanningScene.Request();scene.scene.is_diff=True
        scene.scene.world.collision_objects=[box]
        assert call(ApplyPlanningScene,'/apply_planning_scene',scene).success
        try:
            spin(.6);statuses.clear()
            blocked=deepcopy(collision_at);blocked.position.y+=.01
            event(Feedback.MOUSE_DOWN,collision_at);spin(.1);event(Feedback.POSE_UPDATE,blocked)
            for _ in range(12):event(Feedback.KEEP_ALIVE,blocked);spin(.1)
            assert 4 in statuses,{'statuses':statuses,'messages':messages[-6:]}
            assert distance(collision_at,fk())<.002
            event(Feedback.MOUSE_UP,blocked);spin(.3)
        finally:
            box.operation=CollisionObject.REMOVE
            assert call(ApplyPlanningScene,'/apply_planning_scene',scene).success
            spin(.5)
        enabled(False);c=controllers()
        assert c['arm_controller']=='active' and c['servo_controller']=='inactive',c
        event(Feedback.POSE_UPDATE,start);unchanged(.5)
        # Persist the actual state twice under the same name; overwrite, no array append.
        path=Path('artifacts/arm_servo_20261028/saved_test_poses.yaml')
        save.publish(String(data='servo_fixture'));spin(.6)
        save.publish(String(data='servo_fixture'));spin(.6)
        entry=yaml.safe_load(path.read_text())['poses']['servo_fixture']
        now=dict(zip(joints[-1].name,joints[-1].position))
        assert all(abs(now[k]-v)<1e-6 for k,v in entry['joints'].items())
        assert len(entry['position'])==3 and len(entry['orientation_xyzw'])==4
        assert math.dist(entry['position'],[actual.position.x,actual.position.y,actual.position.z])<1e-5
        # GUI lease loss must return ownership and stop further target motion.
        enabled(True)
        target2=deepcopy(actual);target2.position.y+=.02
        event(Feedback.MOUSE_DOWN,actual);spin(.1);event(Feedback.POSE_UPDATE,target2);spin(.2)
        timer.cancel();spin(1.8)
        c=controllers();assert c['arm_controller']=='active' and c['servo_controller']=='inactive',c
        unchanged(.4)
        print(json.dumps({'backend':hw[0].class_type,'upstream_pose_tracking':True,
            'servo_tracking_error_m':error,'servo_travel_m':distance(start,actual),
            'mouse_release_stops':True,'disabled_ignores_drag':True,'controller_exclusion':True,
            'planning_scene_collision_halts':True,
            'saved_actual_joints_and_pose':True,'overwrite_preserves_array_lengths':True,
            'gui_heartbeat_loss_stops':True,'servo_statuses':sorted(set(statuses))},indent=2))
    finally:
        try:enabled(False)
        except Exception:pass
        n.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
