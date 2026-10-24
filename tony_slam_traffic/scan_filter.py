"""Timestamped camera projection, foreground depth checks and scan-index masking."""
from collections import deque
from copy import deepcopy
import time
import numpy as np
import cv2
from cv_bridge import CvBridge
from image_geometry import PinholeCameraModel
from laser_geometry import LaserProjection
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException

from .common import matrix, publish_json, spin, stamp_seconds


class SlamScanFilter(Node):
    def __init__(self):
        super().__init__('slam_scan_filter')
        cv2.setNumThreads(1)
        for name, default in {'sync_tolerance': .075, 'pending_timeout': .4,
                              'depth_tolerance': .10, 'mask_margin_px': 4,
                              'front_half_angle': .65}.items():
            self.declare_parameter(name, default)
        self.bridge = CvBridge(); self.camera = PinholeCameraModel()
        self.tf = Buffer(node=self); self.listener = TransformListener(self.tf, self)
        self.projector = LaserProjection()
        self.masks = deque(maxlen=20); self.depths = deque(maxlen=20); self.pending = deque(maxlen=12)
        self.last_clock = None
        self.output = self.create_publisher(LaserScan, '/scan_slam', 10)
        self.removed = self.create_publisher(PointCloud2, '/perception/excluded_points', 5)
        self.diagnostics = self.create_publisher(String, '/perception/filter_status', 5)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.camera.fromCameraInfo, qos_profile_sensor_data)
        self.create_subscription(Image, '/perception/marker_mask',
            lambda m: self.masks.append(m), 5)
        self.create_subscription(Image, '/camera/depth/image_raw',
            lambda m: self.depths.append(m), qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(.025, self.process, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_scan(self, scan):
        stamp = stamp_seconds(scan.header.stamp)
        if self.last_clock is not None and stamp < self.last_clock:
            self.pending.clear(); self.masks.clear(); self.depths.clear()
        self.last_clock = stamp
        self.pending.append((scan, time.monotonic()))

    def closest(self, messages, stamp):
        if not messages:
            return None
        candidate = min(messages, key=lambda x: abs(stamp_seconds(x.header.stamp)-stamp))
        return candidate if abs(stamp_seconds(candidate.header.stamp)-stamp) <= self.get_parameter('sync_tolerance').value else None

    def process(self):
        # Drain a bounded batch: an unmatched old frame must not delay all
        # newer, fully synchronized scans behind it.
        for _ in range(4):
            count = len(self.pending)
            if not count:
                return
            self.process_one()
            if len(self.pending) == count:
                return

    def process_one(self):
        if not self.pending:
            return
        scan, received = self.pending[0]
        stamp = stamp_seconds(scan.header.stamp)
        # Wait for a frame acquired at/after the scan: an older empty image
        # must not authorize the first laser return of a newly inserted prop.
        after = [m for m in self.masks if stamp_seconds(m.header.stamp) >= stamp]
        mask_msg = self.closest(after, stamp)
        depth_msg = self.closest(self.depths, stamp_seconds(mask_msg.header.stamp)) if mask_msg else None
        ready = mask_msg is not None and depth_msg is not None and self.camera.K is not None
        try:
            if ready:
                result, removed, diagnostic = self.filter(scan, mask_msg, depth_msg)
                # Also inspect the preceding frame. It covers removal between
                # laser and image acquisition without pretending to see through it.
                before = [m for m in self.masks if stamp_seconds(m.header.stamp) < stamp]
                previous = self.closest(before, stamp)
                previous_depth = self.closest(self.depths,stamp_seconds(previous.header.stamp)) if previous else None
                if previous is not None and previous_depth is not None:
                    previous_result, previous_removed, previous_status = self.filter(scan,previous,previous_depth)
                    values=np.asarray(result.ranges,np.float32)
                    values[np.isnan(previous_result.ranges)]=np.nan
                    result.ranges=values.tolist()
                    removed=np.concatenate([removed,previous_removed])
                    diagnostic['vision_matched']=max(diagnostic['vision_matched'],previous_status['vision_matched'])
                diagnostic['excluded']=int(np.count_nonzero(np.isnan(result.ranges))-np.count_nonzero(np.isnan(scan.ranges)))
                self.output.publish(result)
                self.removed.publish(point_cloud2.create_cloud_xyz32(scan.header,removed.tolist()))
                publish_json(self.diagnostics,diagnostic)
                self.pending.popleft()
                return
        except (TransformException, ValueError, IndexError) as error:
            reason = str(error)
        else:
            reason = 'Waiting for synchronized RGB masks, depth, intrinsics and TF'
        missed_image = mask_msg is None and self.masks and stamp_seconds(self.masks[-1].header.stamp) > stamp+self.get_parameter('sync_tolerance').value
        if missed_image or time.monotonic()-received > self.get_parameter('pending_timeout').value:
            # No raw-scan fallback: a missing camera must never contaminate SLAM.
            self.pending.popleft()
            publish_json(self.diagnostics, {'stamp': stamp, 'dropped': True, 'reason': reason})

    def filter(self, scan, mask_msg, depth_msg):
        camera_frame = mask_msg.header.frame_id
        # Fixed odom frame permits motion compensation between acquisition times.
        transform = self.tf.lookup_transform_full(camera_frame,
            rclpy.time.Time.from_msg(mask_msg.header.stamp), scan.header.frame_id,
            rclpy.time.Time.from_msg(scan.header.stamp), 'odom')
        cloud = self.projector.projectLaser(scan, channel_options=LaserProjection.ChannelOption.INDEX)
        points = point_cloud2.read_points(cloud, field_names=['x', 'y', 'z', 'index'], skip_nans=True)
        if not len(points):
            raise ValueError('Scan has no valid returns')
        xyz = np.column_stack([points['x'], points['y'], points['z']])
        indexes = points['index'].astype(int)
        trans = matrix(transform)
        camera_points = xyz @ trans[:3, :3].T + trans[:3, 3]
        # A sequential scanner can expose per-ray acquisition times. Account for
        # those via endpoint TF interpolation; Gazebo's snapshot scan uses zero.
        if scan.time_increment > 0:
            end = rclpy.time.Time.from_msg(scan.header.stamp) + rclpy.duration.Duration(
                seconds=(len(scan.ranges)-1)*scan.time_increment)
            end_tf = matrix(self.tf.lookup_transform_full(camera_frame,
                rclpy.time.Time.from_msg(mask_msg.header.stamp), scan.header.frame_id, end, 'odom'))
            from scipy.spatial.transform import Rotation, Slerp
            fractions = indexes / max(len(scan.ranges)-1, 1)
            rotations = Slerp([0., 1.], Rotation.from_matrix([trans[:3,:3],end_tf[:3,:3]]))(fractions)
            camera_points = rotations.apply(xyz) + trans[:3,3] + fractions[:,None]*(end_tf[:3,3]-trans[:3,3])
        mask = self.bridge.imgmsg_to_cv2(mask_msg, 'mono8')
        margin = self.get_parameter('mask_margin_px').value
        mask = cv2.dilate(mask, np.ones((2*margin+1, 2*margin+1), np.uint8))
        depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='passthrough').astype(np.float32)
        if depth_msg.encoding == '16UC1':
            depth *= .001
        if depth.shape != mask.shape:
            raise ValueError('Depth must be aligned to the RGB image')
        z = camera_points[:,2]
        safe_z = np.where(z > 0, z, 1)
        u = np.rint(self.camera.fx()*camera_points[:,0]/safe_z+self.camera.cx()).astype(int)
        v = np.rint(self.camera.fy()*camera_points[:,1]/safe_z+self.camera.cy()).astype(int)
        visible = (z > 0) & (u >= 0) & (u < mask.shape[1]) & (v >= 0) & (v < mask.shape[0])
        # 'Front' uses the robot forward axis, independent of the lidar's pi yaw.
        to_base = matrix(self.tf.lookup_transform('base_link', scan.header.frame_id,
                            rclpy.time.Time.from_msg(scan.header.stamp)))
        base_points = xyz @ to_base[:3,:3].T + to_base[:3,3]
        front = np.abs(np.arctan2(base_points[:,1],base_points[:,0])) < self.get_parameter('front_half_angle').value
        reject = front & ~visible
        candidates = np.flatnonzero(visible)
        labels = mask[v[candidates],u[candidates]]
        target = candidates[labels > 0]
        if len(target):
            measured_depth = depth[v[target],u[target]]
            consistent = np.isfinite(measured_depth) & (np.abs(measured_depth-z[target]) <= self.get_parameter('depth_tolerance').value)
            reject[target[consistent]] = True
            # Ambiguous foreground is withheld; an explicitly deeper wall is retained.
            reject[target[~np.isfinite(measured_depth)]] = True
        result = deepcopy(scan)
        values = np.array(scan.ranges, np.float32)
        values[indexes[reject]] = np.nan
        result.ranges = values.tolist()
        return result, xyz[reject], {'stamp': stamp_seconds(scan.header.stamp),
            'dropped': False, 'valid_input': len(indexes), 'excluded': int(reject.sum()),
            'vision_matched': int(len(target))}


def main():
    spin(SlamScanFilter)
