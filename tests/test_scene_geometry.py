"""Check source geometry closure separately from rendering/transport behavior."""
from itertools import combinations
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
import numpy as np
import yaml

from tony_slam_arm.field_scene import field_world


class SceneGeometryTests(unittest.TestCase):
    def test_outer_wall_collisions_and_visuals_overlap_at_all_four_corners(self):
        root=Path(__file__).resolve().parents[1]
        models={m.get('name'):m for m in ET.parse(root/'gazebo/course_world.sdf').getroot().findall('world/model')}
        bounds={}
        for name in ['north_wall','south_wall','east_wall','west_wall']:
            model=models[name];p=np.array([float(v) for v in model.findtext('pose').split()][:3])
            c=np.array([float(v) for v in model.findtext('link/collision/geometry/box/size').split()])
            visual=np.array([float(v) for v in model.findtext('link/visual/geometry/box/size').split()])
            np.testing.assert_array_equal(c,visual)
            bounds[name]=(p-c/2,p+c/2)
            self.assertGreater(p[2]+c[2]/2,.478+.0178+.15)
        for a,b in [('north_wall','east_wall'),('north_wall','west_wall'),
                    ('south_wall','east_wall'),('south_wall','west_wall')]:
            overlap=np.minimum(bounds[a][1],bounds[b][1])-np.maximum(bounds[a][0],bounds[b][0])
            self.assertTrue(np.all(overlap>0),(a,b,overlap))

    def test_field_minimum_physical_passage(self):
        root = Path(__file__).resolve().parents[1]
        config = yaml.safe_load((root/'config/field_scene.yaml').read_text())
        tree = field_world(root/'gazebo/course_world.sdf', config, (1, 1),
                           root/'meshes/course/workpiece.stl')
        walls = {'north_wall', 'south_wall', 'east_wall', 'west_wall'}
        fixtures = walls | {o['name'] for o in config['obstacles']} | {'pick_pedestal', 'place_pedestal'}
        # Represent a rectangle by its bounds and a cylinder by its center + radius.
        bounds = {}
        for model in tree.getroot().findall('world/model'):
            name = model.get('name')
            if name not in fixtures:
                continue
            xy = np.fromstring(model.findtext('pose'), sep=' ')[:2]
            geom = model.find('link/collision/geometry')
            if geom.find('box') is not None:
                half = np.fromstring(geom.findtext('box/size'), sep=' ')[:2] / 2
                bounds[name] = (xy-half, xy+half, 0.0)
            else:
                bounds[name] = (xy, xy, float(geom.findtext('cylinder/radius')))
        self.assertEqual(bounds.keys(), fixtures)
        gaps = {}
        for a, b in combinations(sorted(fixtures), 2):
            if a in walls and b in walls:
                continue
            amin, amax, ar = bounds[a]
            bmin, bmax, br = bounds[b]
            delta = np.maximum(0., np.maximum(amin-bmax, bmin-amax))
            gaps[a, b] = np.linalg.norm(delta) - ar - br
        # The narrow gap behind each edge-mounted station is not a driving aisle.
        station_backs = [('pick_pedestal', 'west_wall'), ('place_pedestal', 'south_wall')]
        for pair in station_backs:
            self.assertAlmostEqual(gaps.pop(pair), .15 - .155/2)
        for pair in [('east_wall', 'lower_right_block'), ('lower_left_block', 'west_wall')]:
            self.assertAlmostEqual(gaps[pair], .865)
        self.assertGreaterEqual(min(gaps.values()), .65)
