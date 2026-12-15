from ctypes import c_float
import math
from pathlib import Path
import tempfile
import unittest

import cv2
import numpy as np
import yaml

from tony_slam_traffic.field_inflation import configure_field_inflation


ROOT = Path(__file__).resolve().parents[1]


class TestFieldInflation(unittest.TestCase):
    def setUp(self):
        params = yaml.safe_load((ROOT / 'config/nav2_slam.yaml').read_text())
        self.grid = params['global_costmap']['global_costmap']['ros__parameters']
        self.cache = tempfile.TemporaryDirectory()
        self.addCleanup(self.cache.cleanup)

    def test_mask_aligned_with_survey_and_contains_only_three_blocks(self):
        mask = configure_field_inflation(self.grid, ROOT, self.cache.name)
        meta = yaml.safe_load(mask.read_text())
        original = yaml.safe_load((ROOT / 'maps/real_field.yaml').read_text())
        field = cv2.imread(str(ROOT / 'maps' / original.pop('image')), 0)
        blocks = cv2.imread(str(mask.parent / meta.pop('image')), 0)
        self.assertEqual(meta, original)
        np.testing.assert_array_equal(blocks == 205, field == 205)
        self.assertTrue(np.all(field[blocks == 0] == 0))
        self.assertEqual(np.count_nonzero(blocks == 0), 227)
        self.assertEqual(cv2.connectedComponents((blocks == 0).astype(np.uint8))[0] - 1, 3)

    def test_radii_and_layer_order(self):
        grid = self.grid
        downstream = ['static_layer', 'inflation_layer', 'envelope_clearance', 'obstacle_layer']
        grid['plugins'] = downstream.copy()
        configure_field_inflation(grid, ROOT, self.cache.name)
        self.assertEqual(grid['plugins'], ['blocks', 'block_inflation'] + downstream)
        self.assertTrue(grid['use_maximum'])
        self.assertEqual(grid['blocks']['map_topic'], '/field_blocks')
        for name, cells in [('block_inflation', 5), ('inflation_layer', 1)]:
            radius = grid[name]['inflation_radius']
            self.assertAlmostEqual(radius, cells * 0.04)
            self.assertEqual(math.ceil(radius / c_float(0.04).value), cells)
