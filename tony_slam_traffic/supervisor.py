"""Independent traffic locks and a standard NavigateToPose action proxy."""
from copy import deepcopy
import json
import threading
import time
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose, NavigateThroughPoses
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from .common import latched, publish_json
from .vision import TrafficPolicy


class TrafficSupervisor(Node):
    def __init__(self):
        super().__init__('traffic_supervisor')
        for key, value in {'stop_clear_seconds': .5, 'green_confirm_seconds': .3,
                           'vision_timeout': .8, 'scan_timeout': 1.2}.items():
            self.declare_parameter(key, value)
        self.policy = TrafficPolicy(self.get_parameter('stop_clear_seconds').value,
            self.get_parameter('green_confirm_seconds').value, self.get_parameter('vision_timeout').value)
        self.lock = threading.RLock(); self.owner = None
        self.latest_mission_goal = None; self.mission_goal_received = 0.
        self.last_scan = 0.
        self.state_pub = self.create_publisher(String, '/traffic/state', latched())
        self.create_subscription(String, '/perception/markers', self.on_detection, 5)
        self.create_subscription(String, '/perception/filter_status', self.on_scan_status, 5)
        self.create_subscription(PoseStamped, '/goal_update', self.on_mission_goal, 1)
        self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        group = ReentrantCallbackGroup()
        self.backends = {}; self.servers = []
        for name,kind in [('navigate_to_pose',NavigateToPose),('navigate_through_poses',NavigateThroughPoses)]:
            self.backends[name] = ActionClient(self,kind,'/traffic/nav2_'+name,callback_group=group)
            self.servers.append(ActionServer(self,kind,'/'+name,
                execute_callback=lambda handle,n=name,k=kind:self.execute(handle,n,k),
                goal_callback=self.accept,cancel_callback=lambda _:CancelResponse.ACCEPT,callback_group=group))

    def accept(self, request):
        import math
        poses = [request.pose] if hasattr(request,'pose') else request.poses
        return GoalResponse.ACCEPT if poses and all(p.header.frame_id=='map' and
            all(math.isfinite(v) for v in [p.pose.position.x,p.pose.position.y]) for p in poses) else GoalResponse.REJECT

    def on_scan_status(self,message):
        try:
            if not json.loads(message.data)['dropped']:
                self.last_scan = time.monotonic()
        except (ValueError,KeyError):pass

    def on_detection(self, message):
        try:
            data = json.loads(message.data)
            with self.lock:
                self.policy.observe({o['kind'] for o in data['objects']},
                    data['stamp'], time.monotonic(), data['healthy'])
        except (ValueError, KeyError):
            self.get_logger().warn('Invalid marker observation')

    def state(self):
        with self.lock:
            now=time.monotonic();state=self.policy.state(now)
            state['scan_fault']=now-self.last_scan>self.get_parameter('scan_timeout').value
            state['stop_required'] |= state['scan_fault']
            return state

    def tick(self):
        publish_json(self.state_pub, self.state())

    def on_mission_goal(self, message):
        with self.lock:
            self.latest_mission_goal=message; self.mission_goal_received=time.monotonic()

    def request_for_resume(self, request):
        request=deepcopy(request)
        # A rolling task has one public action, whose original pose is now in
        # the past. Ordinary final-pose requests retain their original target.
        if hasattr(request,'pose') and request.behavior_tree.endswith('/topological_navigation.xml'):
            with self.lock:
                if self.latest_mission_goal is None or time.monotonic()-self.mission_goal_received>.8:
                    return None
                request.pose=deepcopy(self.latest_mission_goal)
        return request

    def execute(self, handle, action_name, action_type):
        client = self.backends[action_name]
        identity = bytes(handle.goal_id.uuid)
        with self.lock:
            self.owner = identity
        backend = None; send = result = None; paused = False
        try:
            while rclpy.ok():
                with self.lock:
                    superseded = self.owner != identity
                if superseded or handle.is_cancel_requested:
                    if backend is not None:
                        backend.cancel_goal_async()
                    elif send is not None:
                        def cancel_late(future):
                            accepted = future.result()
                            if accepted and accepted.accepted:accepted.cancel_goal_async()
                        send.add_done_callback(cancel_late)
                    if handle.is_cancel_requested:
                        handle.canceled()
                    else:
                        handle.abort()
                    return action_type.Result()
                hold = self.state()['stop_required']
                if send is not None and send.done():
                    backend = send.result(); send = None
                    if not backend.accepted:
                        backend = None
                        time.sleep(.2)
                    else:
                        result = backend.get_result_async()
                if hold:
                    if backend is not None and not paused:
                        backend.cancel_goal_async(); paused = True
                if result is not None and result.done():
                    outcome = result.result()
                    if paused:
                        backend = result = None; paused = False
                    elif outcome.status == 4:
                        handle.succeed(); return outcome.result
                    else:
                        handle.abort(); return outcome.result
                if not hold and backend is None and send is None and client.server_is_ready():
                    request = self.request_for_resume(handle.request)
                    if request is None:
                        time.sleep(.02); continue
                    poses = [request.pose] if hasattr(request,'pose') else request.poses
                    for pose in poses:pose.header.stamp = self.get_clock().now().to_msg()
                    def feedback(message):
                        if handle.is_active:
                            handle.publish_feedback(message.feedback)
                    send = client.send_goal_async(request, feedback_callback=feedback)
                time.sleep(.02)
        finally:
            with self.lock:
                if self.owner == identity:
                    self.owner = None
        if handle.is_active:
            handle.abort()
        return action_type.Result()


def main():
    rclpy.init(); node = TrafficSupervisor()
    executor = MultiThreadedExecutor(num_threads=6); executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown(); node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
