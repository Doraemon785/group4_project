"""Geometric coverage and gripping clearance, independent of RViz rendering."""
import importlib.util
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull


ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('collision_authoring', ROOT / 'scripts/simplify_robot_collisions.py')
authoring = importlib.util.module_from_spec(spec)
spec.loader.exec_module(authoring)


def mesh_triangles(path):
    data = path.read_bytes()
    return np.frombuffer(data, dtype=np.dtype([
        ('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')]), offset=84)['vertices'].astype(float)


class SimplifiedCollisionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = ET.parse(ROOT / 'urdf/robot.urdf').getroot()

    def triangles(self, link):
        pieces = []
        for mesh in self.robot.findall(f"link[@name='{link}']/collision/geometry/mesh"):
            pieces.append(mesh_triangles(ROOT / mesh.get('filename').removeprefix('package://tony_slam/')))
        return pieces

    def test_tower_body_excludes_sensor_protrusions_but_roof_is_still_covered(self):
        link = self.robot.find("link[@name='top_fix_link']")
        boxes = [c for c in link.findall('collision') if c.find('geometry/box') is not None]
        self.assertEqual(len(boxes), 2)
        support = authoring.source_triangles(ROOT / 'meshes/collision_model/assets/top_fix_link')
        source = authoring.slab_points(support, 2, .14, 1.)
        covered = np.zeros(len(source), dtype=bool)
        for box in boxes:
            center = np.array([float(v) for v in box.find('origin').get('xyz').split()])
            half = np.array([float(v) for v in box.find('geometry/box').get('size').split()])/2
            covered |= np.all(np.abs(source-center) <= half+1e-7, axis=1)
            if box.get('name') == 'upper_support_envelope':
                front = (center+half)[0]
                self.assertAlmostEqual(front, .01955, places=6)
                self.assertAlmostEqual((center-half)[0], -.11155, places=6)
        self.assertTrue(np.all(covered))

    def test_each_original_arm_surface_is_covered_by_its_own_new_link(self):
        for link in self.robot.findall('link'):
            name = link.get('name')
            if not name.startswith('px100/') or not link.findall('collision'):
                continue
            source = authoring.source_triangles(ROOT / 'meshes/collision_model/assets' / name.replace('/', '__'))
            points = source.reshape(-1, 3)
            covered = np.zeros(len(points), dtype=bool)
            for part in self.triangles(name):
                hull = ConvexHull(part.reshape(-1, 3))
                covered |= np.max(points @ hull.equations[:, :3].T + hull.equations[:, 3], axis=1) <= 1e-7
            self.assertTrue(np.all(covered), name)

    def test_finger_inner_tip_profile_and_opening_survive_simplification(self):
        profiles = {}
        for side in ('left', 'right'):
            link = f'px100/{side}_finger_link'
            original = authoring.source_triangles(ROOT / 'meshes/collision_model/assets' / link.replace('/', '__'))
            simplified = np.concatenate(self.triangles(link))
            bounds = []
            for x in np.linspace(.018, .043, 51):
                old = authoring.slab_points(original, 0, x-1e-8, x+1e-8)
                new = authoring.slab_points(simplified, 0, x-1e-8, x+1e-8)
                inner = np.min if side == 'left' else np.max
                self.assertAlmostEqual(inner(old[:, 1]), inner(new[:, 1]), delta=1e-5)
                bounds.append(inner(new[:, 1]))
            profiles[side] = np.array(bounds)
        for opening in np.linspace(.015, .037, 5):
            gap = profiles['left'] + opening - (profiles['right'] - opening)
            self.assertGreater(gap.min(), .011)


if __name__ == '__main__':
    unittest.main()
