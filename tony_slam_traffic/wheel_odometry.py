"""Correct gazebo_plugins ENCODER speed's lost sign, preserving its integration."""
import math
from nav_msgs.msg import Odometry
from rclpy.node import Node
from .topology_geometry import yaw, angle_difference
from .common import stamp_seconds, spin


class EncoderSign:
    def __init__(self):
        self.previous=None

    def correct(self, message):
        pose=message.pose.pose; stamp=stamp_seconds(message.header.stamp)
        current=(stamp,pose.position.x,pose.position.y,yaw(pose.orientation))
        speed=0.
        if self.previous is not None:
            t,x,y,a=self.previous
            if 0 < stamp-t < .5:
                heading=a+angle_difference(current[3],a)/2
                longitudinal=(current[1]-x)*math.cos(heading)+(current[2]-y)*math.sin(heading)
                if abs(longitudinal)>1e-10:
                    speed=math.copysign(abs(message.twist.twist.linear.x),longitudinal)
        self.previous=current
        message.twist.twist.linear.x=speed
        return message


class SignedWheelOdometry(Node):
    def __init__(self):
        super().__init__('signed_wheel_odometry')
        self.sign=EncoderSign()
        self.publisher=self.create_publisher(Odometry,'/wheel/odometry',10)
        self.create_subscription(Odometry,'/wheel/odometry_raw',self.on_odometry,10)

    def on_odometry(self, message):
        self.publisher.publish(self.sign.correct(message))


def main():
    spin(SignedWheelOdometry)
