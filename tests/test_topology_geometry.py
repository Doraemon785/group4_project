"""Geometry invariants on variable-size maps; no surveyed navigation waypoints."""
import unittest
import cv2
import numpy as np
from tony_slam_traffic.topology_geometry import ObservedGrid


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
            result=g.boundary(p,0.,.38,.19,.75)
            self.assertEqual(result['kind'],'corner')
            self.assertAlmostEqual(result['target'][0],width-.38,delta=.11)
            self.assertAlmostEqual(result['yaw'],np.pi/2,delta=.1)
            self.assertTrue(g.reachable_straight(p,result['target'],.19))

    def test_internal_wall_is_not_outer_corner(self):
        g=self.room(6.,3.)
        grid=g.grid.copy();grid[28:100,85:88]=100
        g=ObservedGrid(grid,g.resolution,[0,0])
        result=g.boundary(np.array([1.4,.4]),0.,.38,.19,.75)
        self.assertEqual(result['kind'],'advance')
        self.assertGreater(result['target'][0],2.)

    def test_end_wall_is_not_misclassified_as_a_narrow_opposite_wall(self):
        for width in [3.,4.3,6.]:
            g=self.room(width,2.)
            result=g.boundary(np.array([width-.37,.4]),0.,.38,.19,.75)
            self.assertEqual(result['kind'],'corner')
            self.assertAlmostEqual(result['yaw'],np.pi/2,delta=.1)

    def test_observed_end_wall_supports_a_sparsely_sampled_boundary_junction(self):
        base=self.room(5.,3.)
        grid=base.grid.copy();grid[:2,-15:-2]=0
        g=ObservedGrid(grid,base.resolution,[0,0])
        result=g.boundary(np.array([4.4,.4]),0.,.38,.19,.75)
        self.assertEqual(result['kind'],'corner')

    def test_unknown_frontier_is_not_a_wall_or_a_goal(self):
        g=self.room(5.,3.)
        grid=g.grid.copy();grid[:,100:]=-1
        g=ObservedGrid(grid,g.resolution,[0,0])
        result=g.boundary(np.array([1.5,.4]),0.,.38,.19,.75)
        self.assertEqual(result['kind'],'advance')
        self.assertLess(result['target'][0],2.5)
        with self.assertRaises(ValueError):g.boundary(np.array([2.2,.4]),0.,.38,.19,.75)

    def test_nonzero_grid_origin_rotation(self):
        angle=.6;g=self.room(5.,3.,angle)
        p=np.array([1.,.4])@g.rotation.T
        result=g.boundary(p,angle,.38,.19,.75)
        self.assertEqual(result['kind'],'advance')
        self.assertAlmostEqual(result['yaw'],angle,delta=.05)

    def test_measured_scan_supports_a_cropped_wall_without_painting_map(self):
        base=self.room(5.,4.)
        grid=base.grid.copy();grid[:,-3:]=0
        g=ObservedGrid(grid,base.resolution,[0,0])
        p=np.array([4.65,2.])
        with self.assertRaises(ValueError):g.boundary(p,np.pi/2,.38,.19,.75)
        points=np.column_stack([np.full(160,5.08),np.linspace(.05,4.05,160)])
        g.supplement_scan(points)
        result=g.boundary(p,np.pi/2,.38,.19,.75)
        self.assertEqual(result['kind'],'advance')
        np.testing.assert_array_equal(g.grid,grid)


if __name__=='__main__':unittest.main()
