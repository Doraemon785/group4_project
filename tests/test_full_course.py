"""Regressions for yellow props and a single mobile manipulator model."""
from pathlib import Path
import unittest,xml.etree.ElementTree as ET
import cv2,numpy as np,yaml
from tony_slam_arm.gazebo_pick import pick_descriptions,world_tree,finish_sdf
from tony_slam_arm.course_scene import add_workstations
from tony_slam_arm.geometry import CollisionModel
from tony_slam_traffic.footprint import outline_path_free
from tony_slam_arm.parking import observed_bay
from tony_slam_traffic.topology_geometry import ObservedGrid
from tony_slam_traffic.vision import detect_markers
ROOT=Path(__file__).resolve().parents[1]
class CourseTests(unittest.TestCase):
    def test_field_navigation_trees_use_async_request_nodes(self):
        tree = ET.parse(ROOT/'config/field/station_navigation.xml')
        pipeline = tree.find('./BehaviorTree/PipelineSequence')
        fallback = pipeline.find('./RateController/Fallback')
        check, compute = list(fallback)
        self.assertIsNotNone(check.find('./Inverter/GlobalUpdatedGoal'))
        follow, recovery = list(pipeline.find('RecoveryNode'))
        self.assertEqual(follow.tag, 'CourseFollowPath')
        self.assertEqual(check.find('CoursePathStillFree').get('path'), follow.get('path'))
        self.assertEqual([node.tag for node in recovery], ['CourseClearLocal', 'CourseComputePathToPose'])
        for planner in [compute, recovery[1]]:
            self.assertEqual(planner.tag, 'CourseComputePathToPose')
            self.assertEqual(planner.attrib, dict(goal='{goal}', path=follow.get('path'), planner_id='GridBased'))

    def test_yellow_cube_does_not_trigger_traffic(self):
        image=np.full((240,320,3),100,np.uint8);cv2.rectangle(image,(100,70),(200,170),(0,217,255),-1)
        _,objects=detect_markers(image)
        self.assertEqual(objects,[])
    def test_mobile_model_has_disjoint_command_owners(self):
        cfg=yaml.safe_load((ROOT/'config/pick_demo.yaml').read_text())
        desc=pick_descriptions((ROOT/'urdf/robot.urdf').read_text(),(ROOT/'urdf/robot.srdf').read_text(),cfg,'controllers.yaml',mobile=True)
        robot=ET.fromstring(desc['robot_description']);controlled={j.get('name') for j in robot.findall('ros2_control/joint')}
        self.assertNotIn('left_wheel_joint',controlled)
        movable={j.get('name') for j in robot.findall('joint') if j.get('type')!='fixed'}
        self.assertEqual(movable,controlled|{'left_wheel_joint','right_wheel_joint'})
        self.assertNotIn('world',desc['robot_description_semantic'])
    def test_workstations_are_fixture_only_and_cube_is_free(self):
        world=ET.Element('world');add_workstations(world,[1.3,.8])
        self.assertEqual({m.get('name') for m in world.findall('model')},{'pick_box','place_box','pick_cube'})
        cube=world.find("model[@name='pick_cube']")
        self.assertEqual(cube.findtext('link/visual/material/diffuse'),'1 0.85 0 1')
        self.assertEqual(cube.findall('joint'),[])
        self.assertAlmostEqual(float(cube.find('pose').text.split()[0]),3.7*1.3-.05)
    def test_live_arm_projection_changes_and_payload_expands(self):
        model=CollisionModel(ROOT)
        folded=dict(zip(['waist','shoulder','elbow','wrist_angle'],
            yaml.safe_load((ROOT/'config/full_course.yaml').read_text())['manipulation']['carry_joints']))
        p,_=model.filter_and_footprint(folded);straight,_=model.filter_and_footprint({})
        carried,_=model.filter_and_footprint(folded,payload=[.025,0,0])
        self.assertLess(p[:,0].max(),straight[:,0].max())
        self.assertGreater(carried[:,0].max(),p[:,0].max())
    def test_parking_requires_observed_free_entry(self):
        data=np.zeros((200,200),dtype=np.int8);r=.03;origin=np.array([-1.,-1.])
        def wall(a,b):
            pa=np.round((np.array(a)-origin)/r).astype(int)
            pb=np.round((np.array(b)-origin)/r).astype(int)
            cv2.line(data,tuple(pa),tuple(pb),100,3)
        wall([1,1],[3,1]);wall([1,2.5],[3,2.5]);wall([3,1],[3,2.5])
        grid=ObservedGrid(data,r,origin)
        bay=observed_bay(grid,[0,0,0]);self.assertIsNotNone(bay)
        self.assertGreater(bay['inside'][0],1.)
        data[65:100,40:80]=-1
        self.assertIsNone(observed_bay(ObservedGrid(data,r,origin),[0,0,0]))
    def test_forward_arm_fits_straight_aisle_but_cannot_turn_sideways(self):
        polygon,_=CollisionModel(ROOT).filter_and_footprint({},payload=[.025,0,0])
        cells=np.zeros((50,140),np.int8)
        cells[[3,46],:]=100
        grid=ObservedGrid(cells,.01,[-.7,-.25])
        pos=np.zeros(2);target=np.array([.15,0.])
        self.assertTrue(outline_path_free(grid,polygon,pos,0.,target,0.))
        self.assertFalse(outline_path_free(grid,polygon,pos,0.,target,np.pi/2))
if __name__=='__main__':unittest.main()
