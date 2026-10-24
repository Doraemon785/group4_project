import math
import unittest
from nav_msgs.msg import Odometry
from tony_slam_traffic.wheel_odometry import EncoderSign


def sample(t,x,y=0.,a=0.):
    m=Odometry();m.header.stamp.sec=int(t);m.header.stamp.nanosec=round((t-int(t))*1e9)
    m.pose.pose.position.x=x;m.pose.pose.position.y=y
    m.pose.pose.orientation.z=math.sin(a/2);m.pose.pose.orientation.w=math.cos(a/2)
    m.twist.twist.linear.x=.1;m.pose.covariance[0]=.0004
    return m


class EncoderSignTests(unittest.TestCase):
    def test_forward_reverse_and_time_reset_preserve_encoder_pose_and_covariance(self):
        sign=EncoderSign()
        self.assertEqual(sign.correct(sample(1.,0.)).twist.twist.linear.x,0.)
        self.assertEqual(sign.correct(sample(1.1,.01)).twist.twist.linear.x,.1)
        m=sign.correct(sample(1.2,0.))
        self.assertEqual(m.twist.twist.linear.x,-.1)
        self.assertEqual(m.pose.pose.position.x,0.)
        self.assertEqual(m.pose.covariance[0],.0004)
        self.assertEqual(sign.correct(sample(.1,0.)).twist.twist.linear.x,0.)

    def test_reverse_uses_robot_heading_not_world_x_or_command(self):
        sign=EncoderSign();sign.correct(sample(1.,0.,a=math.pi/2))
        self.assertEqual(sign.correct(sample(1.1,0.,-.01,a=math.pi/2)).twist.twist.linear.x,-.1)
