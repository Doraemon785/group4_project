"""Geometry invariants on variable-size maps; no surveyed navigation waypoints."""
import unittest
import cv2
import numpy as np
from tony_slam_traffic.topology_geometry import CenterCostmap, ObservedGrid, Segment


class GeometryTests(unittest.TestCase):
    def room(self,width,height,angle=0.):
        resolution=.025
        grid=np.zeros((round(height/resolution)+5,round(width/resolution)+5),np.int16)
        grid[:2,:]=100;grid[-2:,:]=100;grid[:,:2]=100;grid[:,-2:]=100
        return ObservedGrid(grid,resolution,[0,0],angle)

    def test_corner_depends_on_observed_room_size(self):
        for width,height in [(3.,2.),(6.,2.8),(4.3,4.8)]:
            g=self.room(width,height)
            p=np.array([width-.85,.4])
            result=g.boundary(p,0.,.38,.19)
            self.assertEqual(result['kind'],'corner')
            self.assertAlmostEqual(result['target'][0],width-.38,delta=.11)
            self.assertAlmostEqual(result['yaw'],np.pi/2,delta=.1)
            self.assertTrue(g.reachable_straight(p,result['target'],.19))

    def test_final_center_costs_filter_destinations_without_double_inflation(self):
        room = self.room(5., 3.)
        position = np.array([1., .4])
        costs = np.full_like(room.grid, 252, dtype=np.uint8)
        costs[:, 130:] = 254
        center = CenterCostmap(costs, room.resolution, room.origin)
        goal = room.boundary(position, 0., .38, .19, center)
        self.assertEqual(goal['kind'], 'advance')
        self.assertTrue(center.free(goal['target'])[0])
        self.assertAlmostEqual(goal['target'][0], 130 * room.resolution, delta=room.resolution)
        center = CenterCostmap(np.array([[252, 253, 254, 255]], np.uint8), .04, [-1., 2.])
        self.assertEqual(center.free([[-1.01, 2], [-.99, 2], [-.95, 2], [-.91, 2],
                                      [-.87, 2], [-.80, 2]]).tolist(),
                         [False, True, False, False, False, False])

    def test_internal_wall_is_not_outer_corner(self):
        g=self.room(6.,3.)
        grid=g.grid.copy();grid[28:100,85:88]=100
        g=ObservedGrid(grid,g.resolution,[0,0])
        result=g.boundary(np.array([1.4,.4]),0.,.38,.19)
        self.assertEqual(result['kind'],'corner')
        self.assertGreater(result['target'][0],5.5)

    def test_blocked_straight_line_can_still_have_a_semantic_destination(self):
        room = self.room(5., 3.)
        cells = room.grid.copy()
        cells[12:26, 85:90] = 100
        grid = ObservedGrid(cells, room.resolution, room.origin)
        position = np.array([1., .4])
        goal = grid.boundary(position, 0., .38, .19)
        self.assertEqual(goal['kind'], 'corner')
        self.assertFalse(grid.reachable_straight(position, goal['target'], .19))

    def test_end_wall_is_not_misclassified_as_a_narrow_opposite_wall(self):
        for width in [3.,4.3,6.]:
            g=self.room(width,2.)
            result=g.boundary(np.array([width-.37,.4]),0.,.38,.19)
            self.assertEqual(result['kind'],'corner')
            self.assertAlmostEqual(result['yaw'],np.pi/2,delta=.1)

    def test_observed_end_wall_supports_a_sparsely_sampled_boundary_junction(self):
        base=self.room(5.,3.)
        grid=base.grid.copy();grid[:2,-15:-2]=0
        g=ObservedGrid(grid,base.resolution,[0,0])
        result=g.boundary(np.array([4.4,.4]),0.,.38,.19)
        self.assertEqual(result['kind'],'corner')

    def test_unknown_frontier_is_not_a_wall_or_a_goal(self):
        g=self.room(5.,3.)
        grid=g.grid.copy();grid[:,100:]=-1
        g=ObservedGrid(grid,g.resolution,[0,0])
        result=g.boundary(np.array([1.5,.4]),0.,.38,.19)
        self.assertEqual(result['kind'],'advance')
        self.assertLess(result['target'][0],2.5)
        with self.assertRaises(ValueError):g.boundary(np.array([2.43,.4]),0.,.38,.19)

    def test_nonzero_grid_origin_rotation(self):
        angle=.6;g=self.room(5.,3.,angle)
        p=np.array([1.,.4])@g.rotation.T
        result=g.boundary(p,angle,.38,.19)
        self.assertEqual(result['kind'],'corner')
        self.assertAlmostEqual(result['yaw'],angle + np.pi/2,delta=.05)

    def test_advance_stays_one_actual_radius_behind_measured_wall_end(self):
        grid = self.room(5., 3.)
        grid.lines = [Segment(np.array([.1, .05]), np.array([3., .05]))]
        for envelope in (.19, .284):
            goal = grid.boundary(np.array([1., .45]), 0., .38, .19, goal_radius=envelope)
            self.assertEqual(goal['kind'], 'advance')
            self.assertAlmostEqual(goal['target'][0] + envelope, 3.)

    def test_offcenter_request_and_actual_planner_cell_both_need_clearance(self):
        cells = np.zeros((20, 20), dtype=np.int8)
        cells[:, 10:] = -1
        grid = ObservedGrid(cells, .1, [0., 0.])
        center = CenterCostmap(np.zeros_like(cells), .1, [.01, 0.])
        point = [.815, .8]
        self.assertTrue(grid.observed_destinations(point, .18)[0])
        self.assertFalse(grid.goal_candidates(point, .18, center)[0])

    def test_goal_disk_uses_observed_cell_areas_and_map_edges(self):
        cells = np.zeros((10, 10), np.int8)
        for nonfree in (-1, 20, 100):
            cells[4, 5] = nonfree
            grid = ObservedGrid(cells, .1, [1., -1.], .7)
            points = np.array([[.408, .45], [.399, .45], [.95, .7], [.45, .65]])
            world = points @ grid.rotation.T + grid.origin
            self.assertEqual(grid.observed_destinations(world, .10).tolist(),
                             [False, True, False, True])

    def test_can_advance_within_observed_strip_when_outer_lane_is_unknown(self):
        room = self.room(5., 3.)
        cells = room.grid.copy()
        cells[9:12, :] = -1
        grid = ObservedGrid(cells, room.resolution, room.origin)
        goal = grid.boundary(np.array([1., .7]), 0., .38, .19, goal_radius=.28)
        self.assertEqual(goal['kind'], 'advance')
        self.assertAlmostEqual(goal['target'][1], .7, delta=.03)
        self.assertTrue(grid.observed_destinations(goal['target'], .28)[0])

    def test_measured_scan_supports_a_cropped_wall_without_painting_map(self):
        base=self.room(5.,4.)
        grid=base.grid.copy();grid[:,-3:]=0
        g=ObservedGrid(grid,base.resolution,[0,0])
        p=np.array([4.65,2.])
        with self.assertRaises(ValueError):g.boundary(p,np.pi/2,.38,.19)
        points=np.column_stack([np.full(160,5.08),np.linspace(.05,4.05,160)])
        g.supplement_scan(points)
        result=g.boundary(p,np.pi/2,.38,.19)
        self.assertEqual(result['kind'],'corner')
        np.testing.assert_array_equal(g.grid,grid)


if __name__=='__main__':unittest.main()
