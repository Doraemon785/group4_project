"""Only one velocity owner, with traffic and freshness interlocks in every mode."""
import json,time,unittest
from types import SimpleNamespace
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from tony_slam_traffic.gate import TrafficVelocityGate


class CourseGateTests(unittest.TestCase):
    def setUp(self):
        rclpy.init(args=['--ros-args','-p','course_control:=true'])
        self.node=TrafficVelocityGate();self.sent=[]
        self.node.publisher=SimpleNamespace(publish=self.sent.append)
        self.node.hold=False;self.refresh()

    def tearDown(self):
        self.node.destroy_node();rclpy.shutdown()

    def refresh(self):
        n=self.node;now=time.monotonic();n.state_time=n.command_time=n.dock_time=now
        n.command=Twist();n.command.linear.x=.12;n.dock=Twist();n.dock.linear.x=.045

    def mode(self,mode):
        self.node.on_course(String(data=json.dumps({'mode':mode})));self.node.tick()
        return self.sent[-1].linear.x

    def test_switches_the_single_output_between_navigation_and_docking(self):
        self.assertEqual(self.mode('nav'),.12)
        self.assertEqual(self.mode('dock'),.045)
        self.assertEqual(self.mode('hold'),0.)

    def test_traffic_stop_overrides_both_motion_sources(self):
        self.node.hold=True
        self.assertEqual(self.mode('nav'),0.)
        self.assertEqual(self.mode('dock'),0.)

    def test_stale_heartbeat_or_docking_command_stops(self):
        self.mode('dock');self.node.course_time-=1.;self.node.tick()
        self.assertEqual(self.sent[-1].linear.x,0.)
        self.node.dock_time-=1.
        self.assertEqual(self.mode('dock'),0.)

    def test_bad_mode_and_malformed_payload_stop(self):
        for text in ['[]','null','{','{"mode":"unexpected"}']:
            self.node.on_course(String(data=text));self.node.tick()
            self.assertEqual(self.sent[-1].linear.x,0.)

if __name__=='__main__':unittest.main()
