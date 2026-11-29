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

    def test_mapped_outer_route_uses_four_observed_sides_and_ordered_anchors(self):
        angle = .43
        room = self.room(5., 3., angle)
        start = [*(room.rotation @ [2., .4]), angle]
        anchors = [dict(pose=[*(room.rotation @ p), 0.]) for p in ([4.65,.4], [4.65,2.65])]
        corners, _ = room.mapped_outer_corners(start, anchors, .38)
        np.testing.assert_allclose(corners[2], room.rotation @ [.4,2.72], atol=.13)
        for learned in ([], anchors[:1]):
            np.testing.assert_allclose(room.mapped_outer_corners(start, learned, .38)[0], corners)
        incomplete = room.grid.copy()
        incomplete[:, :3] = -1
        partial = ObservedGrid(incomplete, room.resolution, room.origin, angle)
        self.assertIsNone(partial.mapped_outer_corners(start, anchors, .38))
        self.assertIsNone(room.mapped_outer_corners(start, anchors[::-1], .38))

    def test_corner_depends_on_observed_room_size(self):
        for width,height in [(3.,2.),(6.,2.8),(4.3,4.8)]:
            g=self.room(width,height)
            p=np.array([width-.85,.4])
            result=g.boundary(p,0.,.38,.19)
            self.assertEqual(result['kind'],'corner')
            self.assertAlmostEqual(result['target'][0],width-.38,delta=.11)
            self.assertAlmostEqual(result['yaw'],np.pi/2,delta=.1)
            self.assertTrue(g.reachable_straight(p,result['target'],.19))

    def test_start_trusts_nearest_right_return_before_wall_fit(self):
        grid = self.room(5., 3.)
        p = np.array([1., 2.])
        # A close, short angled obstacle and a longer parallel outside wall.
        close = Segment(np.array([1.03, 1.85]), np.array([1.30, 1.58]))
        far = Segment(np.array([.1, .15]), np.array([4.9, .15]))
        grid.lines = [far, close]
        grid.occupied = np.array([[1., 2.01], close.first, close.second, [1., .15]])
        wall, heading = grid.nearest_right_wall(p, 0.)
        self.assertIs(wall, close)
        self.assertAlmostEqual(heading, -np.pi/4)
        grid.lines = [far]
        grid.occupied = np.array([[1., 2.01], close.first, [1., .15]])
        wall, heading = grid.nearest_right_wall(p, 0.)
        np.testing.assert_allclose((wall.first+wall.second)/2, close.first)
        self.assertAlmostEqual(heading, 0.)

    def test_short_initial_wall_can_seed_an_advance_without_slam_free_cells(self):
        grid = self.room(5., 3.)
        p = np.array([1., .40])
        wall = Segment(np.array([.75, .05]), np.array([1.15, .05]))
        grid.lines = [wall]
        self.assertGreater(grid.boundary(p, 0., .38, .19)['target'][0], wall.second[0])
        clear = CenterCostmap(np.zeros_like(grid.grid), grid.resolution, grid.origin)
        goal = grid.boundary(p, 0., .38, .19, clear, initial_wall=(wall, 0.))
        self.assertGreater(goal['target'][0], p[0] + .18)
        self.assertTrue(clear.free(goal['target'])[0])
        clear.costs.fill(254)
        with self.assertRaisesRegex(ValueError, 'eligible destination'):
            grid.boundary(p, 0., .38, .19, clear, initial_wall=(wall, 0.))
        unknown = ObservedGrid(np.full_like(grid.grid, -1), grid.resolution, grid.origin)
        clear.costs.fill(0)
        proposal = unknown.boundary(p, 0., .38, .19, clear, initial_wall=(wall, 0.))
        np.testing.assert_allclose(proposal['target'], goal['target'])

    def test_final_center_costs_filter_destinations_without_double_inflation(self):
        room = self.room(5., 3.)
        position = np.array([1., .4])
        costs = np.full_like(room.grid, 252, dtype=np.uint8)
        costs[:, 130:] = 254
        center = CenterCostmap(costs, room.resolution, room.origin)
        goal = room.boundary(position, 0., .38, .19, center)
        self.assertEqual(goal['kind'], 'advance')
        self.assertTrue(center.free(goal['target'])[0])
        self.assertLess(goal['target'][0], 130 * room.resolution)
        center = CenterCostmap(np.array([[252, 253, 254, 255]], np.uint8), .04, [-1., 2.])
        self.assertEqual(center.free([[-1.01, 2], [-.99, 2], [-.95, 2], [-.91, 2],
                                      [-.87, 2], [-.80, 2]]).tolist(),
                         [False, True, False, False, False, False])

    def test_costmap_corner_alone_cannot_create_semantic_turn(self):
        costs = np.zeros((80, 80), np.uint8)
        costs[:15, :] = 254
        costs[:, 60:] = 254
        grid = ObservedGrid(np.zeros_like(costs), .04, [0., 0.])
        grid.lines = [Segment(np.array([1., .40]), np.array([1.5, .40]))]
        geometry = grid.boundary(np.array([1.8, .85]), 0., .38, .19,
                                 CenterCostmap(costs, .04, [0., 0.]))
        self.assertEqual(geometry['kind'], 'advance')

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

    def test_unknown_frontier_is_not_a_corner(self):
        g=self.room(5.,3.)
        grid=g.grid.copy();grid[:,100:]=-1
        g=ObservedGrid(grid,g.resolution,[0,0])
        result=g.boundary(np.array([1.5,.4]),0.,.38,.19)
        self.assertEqual(result['kind'],'advance')
        self.assertLess(result['target'][0],2.5)
        self.assertGreater(g.boundary(np.array([2.43,.4]),0.,.38,.19)['target'][0], 2.5)

    def test_nonzero_grid_origin_rotation(self):
        angle=.6;g=self.room(5.,3.,angle)
        p=np.array([1.,.4])@g.rotation.T
        result=g.boundary(p,angle,.38,.19)
        self.assertEqual(result['kind'],'corner')
        self.assertAlmostEqual(result['yaw'],angle + np.pi/2,delta=.05)

    def test_advance_independent_of_observed_wall_endpoint(self):
        grid = self.room(5., 3.)
        position = np.array([1., .43])
        center = CenterCostmap(np.zeros_like(grid.grid), grid.resolution, grid.origin)
        for wall_end in (1.238, 3.):
            grid.lines = [Segment(np.array([.1, .05]), np.array([wall_end, .05]))]
            goal = grid.boundary(position, 0., .38, .19, center, goal_radius=.191856)
            self.assertEqual(goal['kind'], 'advance')
            self.assertAlmostEqual(goal['target'][0] - position[0], 2*.191856)

    def test_advance_search_can_leave_blocked_preferred_lane(self):
        grid = self.room(5., 3.)
        grid.lines = [Segment(np.array([.1, .05]), np.array([1.238, .05]))]
        costs = np.full_like(grid.grid, 254)
        costs[24, 60] = 0
        center = CenterCostmap(costs, grid.resolution, grid.origin)
        goal = grid.boundary(np.array([1., .43]), 0., .38, .19, center)
        np.testing.assert_allclose(goal['target'], center.centers([[1.51, .61]])[0])

    def test_unknown_can_be_proposed_but_not_used_as_verified_replacement(self):
        cm = CenterCostmap(np.array([[0, 252, 253, 254, 255]], np.uint8), .1, [0., 0.])
        points = [[i*.1 + .05, .05] for i in range(6)]
        self.assertEqual(cm.free(points, allow_unknown=True).tolist(),
                         [True, True, False, False, True, False])
        self.assertEqual(cm.free(points, excluded=[points[0]]).tolist(),
                         [False, True, False, False, False, False])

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
