from pathlib import Path
import unittest,xml.etree.ElementTree as ET,yaml
from tony_slam_arm.real import real_descriptions

ROOT=Path(__file__).resolve().parents[1]
class RealDescriptionTests(unittest.TestCase):
 def setUp(self):
  self.original=ET.parse(ROOT/'urdf/robot.urdf').getroot()
  d=real_descriptions((ROOT/'urdf/robot.urdf').read_text(),(ROOT/'urdf/robot.srdf').read_text(),yaml.safe_load((ROOT/'config/moveit/initial_positions.yaml').read_text()))
  self.robot=ET.fromstring(d['robot_description'])
  self.semantic=ET.fromstring(d['robot_description_semantic'])
 def test_wrist_group_keeps_whole_robot_collision_model(self):
  group=self.semantic.find("group[@name='wrist_test']")
  self.assertEqual([j.get('name') for j in group.findall('joint')],['wrist_angle'])
  self.assertIsNotNone(self.semantic.find("group[@name='arm']"))
 def test_only_four_arm_joints_have_real_commands(self):
  self.assertEqual({j.get('name') for j in self.robot.findall('ros2_control/joint')},{'waist','shoulder','elbow','wrist_angle'})
  self.assertEqual(self.robot.findtext('ros2_control/hardware/plugin'),'tony_arm_control/InterbotixArmSystem')
  self.assertFalse(self.robot.findall('ros2_control/joint/state_interface/param'))
 def test_collision_geometry_and_limits_are_not_relaxed(self):
  for link in self.original.findall('link'):
   actual=self.robot.find(f"link[@name='{link.get('name')}']")
   self.assertEqual([ET.tostring(c) for c in link.findall('collision')],[ET.tostring(c) for c in actual.findall('collision')])
  for name in ['waist','shoulder','elbow','wrist_angle']:
   self.assertEqual(self.original.find(f"joint[@name='{name}']/limit").attrib,self.robot.find(f"joint[@name='{name}']/limit").attrib)
if __name__=='__main__':unittest.main()
