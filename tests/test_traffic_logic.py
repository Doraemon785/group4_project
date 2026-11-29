"""Sensor-independent regressions for traffic lock behavior and recognition."""
from pathlib import Path
import unittest
import cv2
import numpy as np
from tony_slam_traffic.vision import TrafficPolicy, detect_markers, STOP, RED, GREEN


class TrafficPolicyTests(unittest.TestCase):
    def test_red_removal_never_releases_and_green_requires_confirmation(self):
        p=TrafficPolicy()
        p.observe([RED],1.,1.)
        for t in [1.1,1.5,2.,4.]:p.observe([],t,t)
        self.assertTrue(p.state(4.)['waiting_green'])
        p.observe([GREEN],4.1,4.1);self.assertTrue(p.state(4.1)['stop_required'])
        p.observe([GREEN],4.5,4.5);self.assertFalse(p.state(4.5)['stop_required'])

    def test_green_does_not_release_stop(self):
        p=TrafficPolicy();p.observe([STOP,RED],1.,1.)
        p.observe([STOP,GREEN],1.1,1.1);p.observe([STOP,GREEN],1.5,1.5)
        self.assertTrue(p.state(1.5)['stop_sign'])
        self.assertFalse(p.state(1.5)['waiting_green'])
        p.observe([],1.6,1.6);p.observe([],2.2,2.2)
        self.assertFalse(p.state(2.2)['stop_required'])

    def test_camera_loss_and_stale_data_do_not_clear_stop(self):
        p=TrafficPolicy();p.observe([STOP],1.,1.)
        p.observe([],2.,2.,healthy=False)
        self.assertTrue(p.state(2.)['stop_required'])
        p.observe([],1.,2.1)
        self.assertTrue(p.state(2.1)['stop_sign'])
        p.observe([],3.,3.);self.assertTrue(p.state(3.)['stop_sign'])
        p.observe([],3.6,3.6);self.assertFalse(p.state(3.6)['stop_required'])

    def test_sensor_timeouts_alone_do_not_request_stop(self):
        from unittest.mock import Mock
        from threading import RLock
        from types import SimpleNamespace
        from tony_slam_traffic.supervisor import TrafficSupervisor
        node = SimpleNamespace(get_clock=Mock(), lock=RLock(), policy=TrafficPolicy(), last_scan=0., signals_enabled=True,
                               get_parameter=lambda _: SimpleNamespace(value=1.2))
        node.get_clock.return_value.now.return_value.nanoseconds = 2_000_000_000
        state = TrafficSupervisor.state(node)
        self.assertTrue(state['vision_fault'] and state['scan_fault'])
        self.assertFalse(state['stop_required'])
        node.policy.observe([RED], 1., 1.)
        self.assertTrue(TrafficSupervisor.state(node)['stop_required'])

    def test_conflicting_colors_hold(self):
        p=TrafficPolicy();p.observe([RED,GREEN],1.,1.)
        p.observe([RED,GREEN],2.,2.)
        self.assertTrue(p.state(2.)['waiting_green'])


class VisionTests(unittest.TestCase):
    def test_stop_sign_is_not_a_red_ball_and_white_text_is_masked(self):
        path=Path(__file__).resolve().parents[1]/'gazebo/traffic/stop_face.png'
        source=cv2.imread(str(path),cv2.IMREAD_UNCHANGED)
        background=np.full((480,640,3),90,np.uint8)
        sign=cv2.resize(source,(130,130),interpolation=cv2.INTER_AREA)
        patch=background[100:230,250:380]
        patch[sign[:,:,3]>128]=sign[:,:,:3][sign[:,:,3]>128]
        mask,objects=detect_markers(background)
        self.assertIn(STOP,[o['kind'] for o in objects])
        self.assertNotIn(RED,[o['kind'] for o in objects])
        self.assertEqual(mask[165,315],STOP)

    def test_solid_red_and_green_spheres(self):
        for color,expected in [((0,0,255),RED),((0,255,0),GREEN)]:
            image=np.full((480,640,3),90,np.uint8)
            cv2.circle(image,(320,240),35,color,-1)
            _,objects=detect_markers(image)
            self.assertEqual([o['kind'] for o in objects],[expected])

    def test_colored_rectangular_box_is_not_a_marker(self):
        image=np.full((480,640,3),90,np.uint8)
        cv2.rectangle(image,(200,200),(270,270),(0,0,255),-1)
        mask,objects=detect_markers(image)
        self.assertFalse(objects)
        self.assertFalse(mask.any())


if __name__=='__main__':unittest.main()
