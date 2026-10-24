"""Arm reach must change collision results, including a swept rotation."""
from pathlib import Path
import unittest
import numpy as np
from tony_slam_traffic.footprint import projected_footprint, swept_free
from tony_slam_traffic.topology_geometry import ObservedGrid


class FootprintTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.polygon=projected_footprint(Path(__file__).resolve().parents[1])

    def grid(self, obstacle=None):
        data=np.zeros((200,200),dtype=np.int16)
        if obstacle:
            x,y=obstacle; data[int((y+1)/.01),int((x+1)/.01)]=100
        return ObservedGrid(data,.01,[-1,-1])

    def test_arm_projects_beyond_body_and_blocks_forward_motion(self):
        self.assertAlmostEqual(self.polygon[:,0].max(),.3292,places=4)
        grid=self.grid((.30,0.))
        self.assertFalse(swept_free(grid,self.polygon,np.zeros(2),0.,np.empty((0,2))))
        self.assertGreater(grid.distance([[0,0]])[0],.19)  # old circle misses it

    def test_arm_rotation_hits_wall_while_body_circle_clears(self):
        grid=self.grid((.29,.10))
        self.assertTrue(swept_free(grid,self.polygon,np.zeros(2),0.,np.empty((0,2))))
        self.assertFalse(swept_free(grid,self.polygon,np.zeros(2),0.,np.empty((0,2)),turn=.35))

    def test_current_laser_obstacle_and_unknown_rear_prevent_backup(self):
        grid=self.grid()
        self.assertFalse(swept_free(grid,self.polygon,np.zeros(2),0.,np.array([[-.24,0]]),travel=-.12))
        grid.grid[:, :83]=-1
        grid=ObservedGrid(grid.grid,.01,[-1,-1])
        self.assertFalse(swept_free(grid,self.polygon,np.zeros(2),0.,np.empty((0,2)),travel=-.12))


if __name__=='__main__':unittest.main()
