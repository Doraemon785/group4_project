"""Mock isolation, canonical collision retention and coupled gripper invariants."""
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
import yaml

from tony_slam_arm.description import ARM_JOINTS, CONTROL_JOINTS, mock_descriptions


ROOT = Path(__file__).resolve().parents[1]


class MockDescriptionTests(unittest.TestCase):
    def setUp(self):
        self.urdf = (ROOT/'urdf/robot.urdf').read_text()
        self.srdf = (ROOT/'urdf/robot.srdf').read_text()
        self.initial = yaml.safe_load((ROOT/'config/moveit/initial_positions.yaml').read_text())
        model = mock_descriptions(self.urdf, self.srdf, self.initial)
        self.robot = ET.fromstring(model['robot_description'])
        self.semantic = ET.fromstring(model['robot_description_semantic'])

    def test_all_canonical_collisions_survive_on_the_same_links(self):
        source = ET.fromstring(self.urdf)
        count = 0
        for link in source.findall('link'):
            result = self.robot.find(f"link[@name='{link.get('name')}']")
            self.assertEqual([ET.tostring(c) for c in link.findall('collision')],
                             [ET.tostring(c) for c in result.findall('collision')])
            count += len(result.findall('collision'))
        self.assertEqual(count, 32)
        self.assertEqual((ROOT/'urdf/robot.urdf').read_text(), self.urdf)
        self.assertEqual((ROOT/'urdf/robot.srdf').read_text(), self.srdf)

    def test_only_arm_and_fingers_can_move(self):
        movable = {j.get('name') for j in self.robot.findall('joint') if j.get('type') != 'fixed'}
        self.assertEqual(movable, set(ARM_JOINTS) | {'left_finger', 'right_finger'})
        commands = {j.get('name') for j in self.robot.findall('ros2_control/joint')
                    if j.find('command_interface') is not None}
        self.assertEqual(commands, set(CONTROL_JOINTS))
        self.assertEqual('mock_components/GenericSystem',
                         self.robot.findtext('ros2_control/hardware/plugin'))

    def test_finger_is_coupled_in_both_kinematics_and_mock_hardware(self):
        mimic = self.robot.find("joint[@name='right_finger']/mimic")
        self.assertEqual(mimic.attrib, {'joint': 'left_finger', 'multiplier': '-1', 'offset': '0'})
        control = self.robot.find("ros2_control/joint[@name='right_finger']")
        self.assertEqual(control.find("param[@name='mimic']").text, 'left_finger')
        self.assertEqual(control.find("param[@name='multiplier']").text, '-1')
        self.assertAlmostEqual(float(control.find('state_interface/param').text), -.026)
        states = {s.get('name'): s for s in self.semantic.findall("group_state[@group='hand']")}
        self.assertNotIn('closed', states)
        minimum = states['min_closed']
        self.assertEqual(float(minimum.find("joint[@name='left_finger']").get('value')),
                         float(ET.fromstring(self.urdf).find("joint[@name='left_finger']/limit").get('lower')))

    def test_fixed_base_and_collision_policy_preserved(self):
        self.assertEqual(self.semantic.find('virtual_joint').get('type'), 'fixed')
        self.assertEqual(self.semantic.find('virtual_joint').get('parent_frame'), 'world')
        old = ET.fromstring(self.srdf)
        self.assertEqual([x.attrib for x in old.findall('disable_collisions')],
                         [x.attrib for x in self.semantic.findall('disable_collisions')])
        pairs = [{x.get('link1'), x.get('link2')} for x in self.semantic.findall('disable_collisions')]
        self.assertNotIn({'px100/upper_arm_link', 'top_fix_link'}, pairs)

    def test_invalid_initial_state_cannot_be_silently_clamped(self):
        for joint, position in [('shoulder', -2.1), ('left_finger', .01), ('waist', float('nan'))]:
            with self.subTest(joint=joint), self.assertRaises(ValueError):
                mock_descriptions(self.urdf, self.srdf, {**self.initial, joint: position})


if __name__ == '__main__':
    unittest.main()
