"""Physical scene invariants; no Mock backend or hidden cube attachment."""
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
import yaml
from tony_slam_arm.gazebo_pick import pick_descriptions, world_tree

ROOT=Path(__file__).resolve().parents[1]


class PickDescriptionTests(unittest.TestCase):
    def setUp(self):
        self.config=yaml.safe_load((ROOT/'config/pick_demo.yaml').read_text())
        self.urdf=(ROOT/'urdf/robot.urdf').read_text()
        result=pick_descriptions(self.urdf,(ROOT/'urdf/robot.srdf').read_text(),self.config,
                                 ROOT/'config/moveit/gazebo_pick_controllers.yaml')
        self.robot=ET.fromstring(result['robot_description'])

    def test_real_force_interfaces_and_valid_pid_bounds(self):
        self.assertEqual(self.robot.findtext('ros2_control/hardware/plugin'),'gazebo_ros2_control/GazeboSystem')
        for joint in self.robot.findall('ros2_control/joint'):
            interface=joint.find('command_interface').get('name')
            if 'finger' in joint.get('name'):
                self.assertEqual(interface,'effort')
            else:
                self.assertEqual(interface,'position_pid')
                lo=float(joint.findtext("param[@name='pos_min_integral_error']"))
                hi=float(joint.findtext("param[@name='pos_max_integral_error']"))
                self.assertLessEqual(lo,hi)
        self.assertIsNone(self.robot.find("joint[@name='right_finger']/mimic"))

    def test_only_arm_fingers_move_and_collisions_are_unchanged(self):
        movable={j.get('name') for j in self.robot.findall('joint') if j.get('type')!='fixed'}
        self.assertEqual(movable,{'waist','shoulder','elbow','wrist_angle','left_finger','right_finger'})
        for link in ET.fromstring(self.urdf).findall('link'):
            derived=self.robot.find(f"link[@name='{link.get('name')}']")
            self.assertEqual([ET.tostring(c) for c in link.findall('collision')],
                             [ET.tostring(c) for c in derived.findall('collision')])

    def test_cube_is_gravity_loaded_free_body_on_static_box(self):
        world=world_tree(self.config).find('world')
        self.assertEqual(world.findtext('gravity'),'0 0 -9.81')
        self.assertEqual({m.get('name') for m in world.findall('model')},{'ground','support_box','pick_cube'})
        self.assertEqual(world.findtext("model[@name='support_box']/static"),'true')
        cube=world.find("model[@name='pick_cube']")
        self.assertEqual(cube.findtext('static'),'false')
        self.assertAlmostEqual(float(cube.findtext('link/inertial/mass')),.01)
        self.assertEqual(cube.findall('joint'),[])
        self.assertEqual(cube.findall('plugin'),[])


if __name__=='__main__':unittest.main()
