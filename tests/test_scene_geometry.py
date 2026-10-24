"""Check source geometry closure separately from rendering/transport behavior."""
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
import numpy as np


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
