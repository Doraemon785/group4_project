"""Regression: an impossible camera match cannot block a newer usable scan."""
import time
import unittest
import numpy as np
import rclpy
from sensor_msgs.msg import Image, LaserScan
from tony_slam_traffic.scan_filter import SlamScanFilter


class QueueTests(unittest.TestCase):
    def test_skip_impossible_old_scan_and_publish_new_ready_scan_in_one_tick(self):
        rclpy.init();node=SlamScanFilter();published=[]
        try:
            node.camera.K=np.eye(3)
            image=Image();image.header.stamp.sec=1;image.header.stamp.nanosec=180000000
            node.masks.append(image);node.depths.append(image)
            old=LaserScan();old.header.stamp.sec=1
            ready=LaserScan();ready.header.stamp.sec=1;ready.header.stamp.nanosec=120000000
            node.pending.extend([(old,time.monotonic()),(ready,time.monotonic())])
            def observed(scan,mask,depth):
                published.append(scan.header.stamp.nanosec)
                return scan,np.empty((0,3)),dict(stamp=1.12,dropped=False,vision_matched=0)
            node.filter=observed
            node.process()
            self.assertEqual(published,[120000000])
            self.assertFalse(node.pending)
        finally:
            node.destroy_node();rclpy.shutdown()


if __name__=='__main__':unittest.main()
