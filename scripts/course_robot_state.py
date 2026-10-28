#!/usr/bin/env python3
"""Merge disjoint joint owners; publish the measured full-body XY envelope."""
import json,time
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Polygon,PolygonStamped,Point32
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from rclpy.node import Node
from tony_slam_arm.geometry import CollisionModel,circumscribed_footprint
from tony_slam_traffic.common import spin,latched,stamp_seconds

class RobotState(Node):
    def __init__(self):
        super().__init__('course_robot_state');self.model=CollisionModel(get_package_share_directory('tony_slam'))
        self.values={};self.payload=None;self.arm_time=0.;self.wheel_time=0.;self.last_publish=None
        self.pub=self.create_publisher(JointState,'/robot_joint_states',20)
        self.out=[self.create_publisher(Polygon,t,10) for t in ['/local_costmap/footprint','/global_costmap/footprint','/course/footprint']]
        self.stamped=self.create_publisher(PolygonStamped,'/course/footprint_stamped',10)
        self.create_subscription(JointState,'/joint_states',lambda m:self.update(m,False),20)
        self.create_subscription(JointState,'/px100/joint_states',lambda m:self.update(m,True),20)
        self.create_subscription(String,'/course/arm_state',self.state,latched())
        self.create_timer(.1,self.tick)
    def state(self,m):self.payload=json.loads(m.data).get('payload_offset')
    def update(self,m,arm):
        if arm:self.arm_time=time.monotonic()
        else:self.wheel_time=time.monotonic()
        for i,name in enumerate(m.name):
            self.values[name]=(m.position[i],m.velocity[i] if i<len(m.velocity) else 0.,m.effort[i] if i<len(m.effort) else 0.)
        if len(self.values)!=8 or max(time.monotonic()-self.arm_time,time.monotonic()-self.wheel_time)>.5:return
        stamp=stamp_seconds(m.header.stamp)
        if self.last_publish is not None and 0<=stamp-self.last_publish<.01:return
        self.last_publish=stamp
        out=JointState();out.header=m.header;out.name=list(self.values)
        out.position=[self.values[n][0] for n in out.name];out.velocity=[self.values[n][1] for n in out.name];out.effort=[self.values[n][2] for n in out.name];self.pub.publish(out)
    def tick(self):
        if time.monotonic()-self.arm_time>.5:return
        poly,_=self.model.filter_and_footprint({n:v[0] for n,v in self.values.items()},payload=self.payload)
        msg=Polygon(points=[Point32(x=float(x),y=float(y)) for x,y in poly])
        for i,pub in enumerate(self.out):
            if i==1:
                envelope=circumscribed_footprint(poly)
                pub.publish(Polygon(points=[Point32(x=float(x),y=float(y)) for x,y in envelope]))
            else:pub.publish(msg)
        stamped=PolygonStamped();stamped.header.frame_id='base_link';stamped.header.stamp=self.get_clock().now().to_msg();stamped.polygon=msg;self.stamped.publish(stamped)
if __name__=='__main__':spin(RobotState)
