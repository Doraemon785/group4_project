"""The comparison must follow canonical edits without a second robot file."""
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

from tony_slam_traffic.description import collision_preview


class DescriptionTests(unittest.TestCase):
    def setUp(self):
        self.robot = ET.parse(Path(__file__).resolve().parents[1] / 'urdf/robot.urdf').getroot()

    def test_preview_preserves_collision_placement_and_isolates_frames(self):
        before = ET.tostring(self.robot)
        preview = collision_preview(self.robot)
        self.assertEqual(before, ET.tostring(self.robot))
        source_names = {link.get('name') for link in self.robot.findall('link')}
        preview_names = {link.get('name') for link in preview.findall('link')}
        self.assertFalse(source_names & preview_names)
        for source in self.robot.findall('link'):
            copy = preview.find(f"link[@name='{source.get('name')}_collision']")
            self.assertEqual([], copy.findall('visual'))
            self.assertEqual([ET.tostring(c) for c in source.findall('collision')],
                             [ET.tostring(c) for c in copy.findall('collision')])
        for source, copy in zip(self.robot.findall('joint'), preview.findall('joint')):
            for tag in ('parent', 'child'):
                self.assertEqual(source.find(tag).get('link') + '_collision',
                                 copy.find(tag).get('link'))
            self.assertEqual(ET.tostring(source.find('origin')),
                             ET.tostring(copy.find('origin')))

    def test_new_canonical_collision_is_visible_without_regeneration(self):
        body = self.robot.find("link[@name='base_link']")
        cylinder = body.find('collision/geometry/cylinder')
        cylinder.set('radius', '0.2')
        preview = collision_preview(self.robot)
        copy = preview.find("link[@name='base_link_collision']/collision/geometry/cylinder")
        self.assertEqual('0.2', copy.get('radius'))
        copy.set('radius', '0.3')
        self.assertEqual('0.2', cylinder.get('radius'))


if __name__ == '__main__':
    unittest.main()
