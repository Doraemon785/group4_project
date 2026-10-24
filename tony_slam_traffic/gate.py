"""The sole final velocity publisher; wall-clock watchdogs fail to zero."""
import json
import time
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from .common import latched, spin


class TrafficVelocityGate(Node):
    def __init__(self):
        super().__init__('traffic_velocity_gate')
        self.declare_parameter('command_timeout', .35)
        self.declare_parameter('state_timeout', .35)
        self.command = Twist(); self.command_time = self.state_time = 0.
        self.hold = True
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Twist, '/traffic/nav_cmd_vel', self.on_command, 10)
        self.create_subscription(String, '/traffic/state', self.on_state, latched())
        self.create_timer(.025, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_command(self, message):
        self.command, self.command_time = message, time.monotonic()

    def on_state(self, message):
        try:
            self.hold = bool(json.loads(message.data)['stop_required'])
            self.state_time = time.monotonic()
        except (ValueError, KeyError):
            self.hold = True

    def tick(self):
        now = time.monotonic()
        expired = (now-self.command_time > self.get_parameter('command_timeout').value or
                   now-self.state_time > self.get_parameter('state_timeout').value)
        self.publisher.publish(Twist() if self.hold or expired else self.command)


def main():
    spin(TrafficVelocityGate)
