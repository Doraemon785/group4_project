"""The sole final velocity publisher; ROS-clock watchdogs fail to zero."""
import json
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from rclpy.node import Node
from .common import ros_seconds, latched, spin


class TrafficVelocityGate(Node):
    def __init__(self):
        super().__init__('traffic_velocity_gate')
        self.declare_parameter('course_control', False)
        self.turn_request = (self.create_publisher(String, '/course/native_turn_request', 1)
                             if self.declare_parameter('native_turn', False).value else None)
        self.course={'mode':'hold'};self.course_time=0.;self.dock=Twist();self.dock_time=0.
        self.declare_parameter('command_timeout', .35)
        self.declare_parameter('state_timeout', .35)
        self.command = Twist(); self.command_time = self.state_time = 0.
        self.hold = True
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Twist, '/traffic/nav_cmd_vel', self.on_command, 10)
        self.create_subscription(String,'/course/control',self.on_course,10)
        self.create_subscription(Twist,'/course/dock_cmd_vel',self.on_dock,10)
        self.create_subscription(String, '/traffic/state', self.on_state, latched())
        self.create_timer(.025, self.tick)

    def on_course(self,m):
        try:
            value=json.loads(m.data)
            self.course=value if isinstance(value,dict) and value.get('mode') in ['hold','nav','dock'] else {'mode':'hold'}
            self.course_time=ros_seconds(self)
        except ValueError:self.course={'mode':'hold'}

    def on_dock(self,m):self.dock=m;self.dock_time=ros_seconds(self)

    def on_command(self, message):
        self.command, self.command_time = message, ros_seconds(self)

    def on_state(self, message):
        try:
            self.hold = bool(json.loads(message.data)['stop_required'])
            self.state_time = ros_seconds(self)
        except (ValueError, KeyError):
            self.hold = True

    def tick(self):
        now = ros_seconds(self)
        expired = (now-self.command_time > self.get_parameter('command_timeout').value or
                   now-self.state_time > self.get_parameter('state_timeout').value)
        command=self.command
        if self.get_parameter('course_control').value:
            mode=self.course.get('mode','hold')
            if now-self.course_time>.6 or mode=='hold':expired=True
            elif mode=='dock':
                command=self.dock
                expired=now-self.dock_time>.25 or now-self.state_time>self.get_parameter('state_timeout').value
        if self.turn_request is not None:
            turn = self.course.get('native_turn') if self.course.get('mode') == 'dock' and not (self.hold or expired) else None
            self.turn_request.publish(String(data=json.dumps(turn)))
        self.publisher.publish(Twist() if self.hold or expired else command)


def main():
    spin(TrafficVelocityGate)
