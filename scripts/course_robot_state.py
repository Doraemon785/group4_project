#!/usr/bin/env python3
"""Merge disjoint joint owners; publish the measured full-body XY envelope."""
import json,time
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Polygon,PolygonStamped,Point32
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tony_slam_arm.geometry import CollisionModel,chassis_footprint
from tony_slam_traffic.common import ros_seconds, spin,latched,stamp_seconds

ARM = {'waist', 'shoulder', 'elbow', 'wrist_angle', 'left_finger', 'right_finger'}
WHEELS = {'left_wheel_joint', 'right_wheel_joint'}

def polygon_msg(vertices):
    return Polygon(points=[Point32(x=float(x),y=float(y)) for x,y in vertices])

class RobotState(Node):
    def __init__(self):
        super().__init__('course_robot_state')
        gimbal = self.declare_parameter('gimbal', False).value
        self.model = CollisionModel(get_package_share_directory('tony_slam'), moving_gimbal=gimbal)
        self.payload_half_size = self.declare_parameter('payload_half_size', .017).value
        self.arm_joints = ARM | ({'pan_tilt_yaw_joint', 'pan_tilt_pitch_joint'}
                                 if gimbal else set())
        self.real = self.declare_parameter('real', False).value
        self.values={};self.payload=None;self.samples={};self.last_publish=None
        self.pub=self.create_publisher(JointState,'/robot_joint_states',1)
        self.local_outline = self.create_publisher(Polygon,'/local_costmap/footprint',10)
        self.global_outline = self.create_publisher(Polygon,'/global_costmap/footprint',10)
        self.full_outline = self.create_publisher(Polygon,'/course/footprint',10)
        self.chassis = polygon_msg(chassis_footprint())
        self.global_full_footprint = self.declare_parameter('global_full_footprint', False).value
        self.chassis_only = False
        self.create_subscription(String,'/course/control',self.control,1)
        self.stamped=self.create_publisher(PolygonStamped,'/course/footprint_stamped',10)
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        if self.real:
            gimbal_joints = self.arm_joints - ARM
            self.create_subscription(JointState, '/camera_debug/gimbal_joint_states',
                                     lambda m: self.update(m, 'gimbal', gimbal_joints), latest)
            self.create_subscription(JointState, '/px100/joint_states',
                                     lambda m: self.update(m, True, ARM), latest)
            self.odom_pub = self.create_publisher(Odometry, '/odometry/filtered', 10)
            self.create_subscription(Odometry, '/course/hardware/odom', self.odom_pub.publish, latest)
        else:
            self.create_subscription(JointState,'/joint_states',lambda m:self.update(m,False),latest)
            self.create_subscription(JointState,'/px100/joint_states',lambda m:self.update(m,True),latest)
        self.create_subscription(String,'/course/arm_state',self.state,latched())
        self.create_timer(.1,self.tick)
    def state(self,m):self.payload=json.loads(m.data).get('payload_offset')
    def control(self, msg):
        state = json.loads(msg.data)
        self.chassis_only = state.get('chassis_only', state.get('pick_outline', False))
    def update(self,m,arm,expected=None):
        if expected is None:
            expected = self.arm_joints if arm else WHEELS
        values = {}
        for i,name in enumerate(m.name):
            if name in expected and i < len(m.position):
                values[name]=(m.position[i],m.velocity[i] if i<len(m.velocity) else 0.,m.effort[i] if i<len(m.effort) else 0.)
        if values.keys() == expected:
            self.samples[arm]=(ros_seconds(self),m.header)
            self.values.update(values)
            self.publish_joints()
    def publish_joints(self):
        if len(self.samples) != 2 or any(ros_seconds(self)-sample[0]>.5 for sample in self.samples.values()):
            return
        (_, header), (_, newer) = sorted(self.samples.values(),
                                         key=lambda sample: stamp_seconds(sample[1].stamp))
        stamp = stamp_seconds(header.stamp)
        if self.last_publish == stamp or stamp_seconds(newer.stamp) - stamp > .08:return
        self.last_publish=stamp
        out=JointState();out.header=header;out.name=list(self.values)
        out.position=[self.values[n][0] for n in out.name];out.velocity=[self.values[n][1] for n in out.name];out.effort=[self.values[n][2] for n in out.name];self.pub.publish(out)
    def tick(self):
        if True not in self.samples or ros_seconds(self)-self.samples[True][0]>.5:return
        poly,_=self.model.filter_and_footprint({n:v[0] for n,v in self.values.items()},
                                               payload=self.payload,payload_half_size=self.payload_half_size)
        measured=polygon_msg(poly)
        msg = self.chassis if self.chassis_only else measured
        self.full_outline.publish(msg)
        self.local_outline.publish(msg)
        self.global_outline.publish(measured if self.global_full_footprint else msg)
        stamped=PolygonStamped();stamped.header.frame_id='base_link';stamped.header.stamp=self.get_clock().now().to_msg();stamped.polygon=measured;self.stamped.publish(stamped)
if __name__=='__main__':spin(RobotState)
