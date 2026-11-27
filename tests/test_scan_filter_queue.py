"""Traffic-triggered laser association and lossless bypass."""
import json
import time
from unittest import TestCase
from unittest.mock import Mock, patch

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tony_slam_traffic.scan_filter import SlamScanFilter
from tony_slam_traffic.vision import STOP, RED, GREEN, UNCERTAIN


class QueueTests(TestCase):
    def setUp(self):
        rclpy.init()
        self.node = SlamScanFilter()
        self.node.output = Mock()
        self.scan = LaserScan(ranges=[.4, float('nan'), 1.], intensities=[1., 2., 3.])
        self.scan.header.stamp.sec = 1

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def traffic(self, stop=False, red=False):
        self.node.on_traffic(String(data=json.dumps(dict(stop_sign=stop, waiting_green=red,
                                                        stop_required=True, scan_fault=True))))

    def test_no_traffic_target_forwards_original_without_camera(self):
        self.traffic()
        self.node.on_scan(self.scan)
        self.node.output.publish.assert_called_once_with(self.scan)
        self.assertFalse(self.node.pending)

    def test_missing_data_and_release_preserve_scan_order(self):
        self.traffic(stop=True)
        self.node.pending.append((self.scan, self.node.get_clock().now().nanoseconds/1e9-2))
        self.node.process()
        self.traffic(red=True)
        second = LaserScan()
        second.header.stamp.sec = 2
        self.node.on_scan(second)
        self.traffic()
        self.assertEqual([c.args[0] for c in self.node.output.publish.call_args_list],
                         [self.scan, second])
        self.assertFalse(self.node.pending)

    def test_expired_mask_window_does_not_block_the_next_scan(self):
        self.traffic(stop=True)
        image = self.node.bridge.cv2_to_imgmsg(np.array([[GREEN]], np.uint8), 'mono8')
        image.header.stamp.sec = 2
        self.node.masks.append(image)
        second = LaserScan()
        second.header.stamp.sec = 2
        self.node.on_scan(self.scan)
        self.node.on_scan(second)
        self.node.process()
        self.assertEqual([c.args[0] for c in self.node.output.publish.call_args_list],
                         [self.scan, second])
        self.assertFalse(self.node.pending)

    def test_only_matching_class_and_depth_are_removed(self):
        node = self.node
        labels = np.array([[STOP, RED, GREEN, UNCERTAIN, STOP, STOP, 0]], np.uint8)
        mask = node.bridge.cv2_to_imgmsg(labels, 'mono8')
        depth = node.bridge.cv2_to_imgmsg(np.array([[1,1,1,1,np.nan,2,1]], np.float32))
        transform = TransformStamped()
        transform.transform.rotation.w = 1.
        node.tf = Mock()
        node.tf.lookup_transform_full.return_value = transform
        node.camera = Mock()
        for method in (node.camera.fx, node.camera.fy): method.return_value = 1.
        for method in (node.camera.cx, node.camera.cy): method.return_value = 0.
        node.projector = Mock()
        pts = np.array([(float(i),0.,1.,i) for i in range(8)],
                       dtype=[('x','f4'),('y','f4'),('z','f4'),('index','i4')])
        self.scan.ranges = [1.]*8
        with patch('tony_slam_traffic.scan_filter.point_cloud2.read_points', return_value=pts):
            for stop, red, expected in [(True,False,[0]), (False,True,[1]), (True,True,[0,1])]:
                self.traffic(stop, red)
                result, _, _ = node.filter(self.scan, mask, depth)
                self.assertEqual(np.flatnonzero(np.isnan(result.ranges)).tolist(), expected)
