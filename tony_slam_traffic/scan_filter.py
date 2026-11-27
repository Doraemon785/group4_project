"""Timestamped camera projection, foreground depth checks and scan-index masking."""
from collections import deque
from copy import deepcopy
import json
import time
import numpy as np
from cv_bridge import CvBridge
from image_geometry import PinholeCameraModel
from laser_geometry import LaserProjection
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException

from .vision import RED, STOP
from .common import ros_seconds, latched, matrix, publish_json, spin, stamp_seconds


class SlamScanFilter(Node):
    def __init__(self):
        super().__init__('slam_scan_filter')
        for name, default in {'sync_tolerance': .075, 'pending_timeout': .4,
                              'depth_tolerance': .10}.items():
            self.declare_parameter(name, default)
        self.bridge = CvBridge(); self.camera = PinholeCameraModel()
        self.tf = Buffer(node=self); self.listener = TransformListener(self.tf, self)
        self.projector = LaserProjection()
        self.masks = deque(maxlen=20); self.depths = deque(maxlen=20); self.pending = deque()
        self.active_labels = ()
        self.last_clock = None
        self.output = self.create_publisher(LaserScan, '/scan_slam', 10)
        self.removed = self.create_publisher(PointCloud2, '/perception/excluded_points', 5)
        self.diagnostics = self.create_publisher(String, '/perception/filter_status', 5)
        self.create_subscription(String, '/traffic/state', self.on_traffic, latched())
        self.create_subscription(CameraInfo, '/camera/camera_info', self.camera.fromCameraInfo, qos_profile_sensor_data)
        self.create_subscription(Image, '/perception/marker_mask',
            lambda m: self.masks.append(m), 5)
        self.create_subscription(Image, '/camera/depth/image_raw',
            lambda m: self.depths.append(m), qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(.025, self.process)

    def on_traffic(self, msg):
        state = json.loads(msg.data)
        labels = tuple(kind for key, kind in (('stop_sign', STOP), ('waiting_green', RED))
                       if state.get(key, False))
        if labels != self.active_labels:
            # A change of traffic episode must not apply a later mask to queued scans.
            while self.pending:
                self.passthrough(self.pending.popleft()[0])
            self.active_labels = labels

    def passthrough(self, scan):
        self.output.publish(scan)
        publish_json(self.diagnostics, {'stamp': stamp_seconds(scan.header.stamp),
                                        'dropped': False, 'excluded': 0, 'vision_matched': 0})

    def on_scan(self, scan):
        stamp = stamp_seconds(scan.header.stamp)
        if self.last_clock is not None and stamp < self.last_clock:
            self.pending.clear(); self.masks.clear(); self.depths.clear()
            self.active_labels = ()
        self.last_clock = stamp
        if not self.active_labels:
            self.passthrough(scan)
            return
        if len(self.pending) >= 12:
            self.passthrough(self.pending.popleft()[0])
        self.pending.append((scan, ros_seconds(self)))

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
        mask_msg = self.closest(self.masks, stamp)
        if mask_msg is not None:
            labels = self.bridge.imgmsg_to_cv2(mask_msg, 'mono8')
            if not np.isin(labels, self.active_labels).any():
                self.passthrough(scan)
                self.pending.popleft()
                return
            depth_msg = self.closest(self.depths, stamp_seconds(mask_msg.header.stamp))
            if depth_msg is not None and self.camera.K is not None:
                try:
                    result, removed, diagnostic = self.filter(scan, mask_msg, depth_msg)
                except (TransformException, ValueError, IndexError):
                    pass  # A matching TF or depth frame may still arrive.
                else:
                    self.output.publish(result)
                    self.removed.publish(point_cloud2.create_cloud_xyz32(scan.header, removed.tolist()))
                    publish_json(self.diagnostics, diagnostic)
                    self.pending.popleft()
                    return
        past_window = (mask_msg is None and self.masks and
                       stamp_seconds(self.masks[-1].header.stamp) > stamp + self.get_parameter('sync_tolerance').value)
        if past_window or ros_seconds(self) - received > self.get_parameter('pending_timeout').value:
            self.passthrough(scan)
            self.pending.popleft()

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
        reject = np.zeros(len(indexes), dtype=bool)
        candidates = np.flatnonzero(visible)
        target = candidates[np.isin(mask[v[candidates], u[candidates]], self.active_labels)]
        if len(target):
            measured_depth = depth[v[target], u[target]]
            consistent = (np.isfinite(measured_depth) & (measured_depth > 0)
                          & (np.abs(measured_depth-z[target]) <= self.get_parameter('depth_tolerance').value))
            reject[target[consistent]] = True
        result = deepcopy(scan)
        values = np.array(scan.ranges, np.float32)
        values[indexes[reject]] = np.nan
        result.ranges = values.tolist()
        return result, xyz[reject], {'stamp': stamp_seconds(scan.header.stamp),
            'dropped': False, 'valid_input': len(indexes), 'excluded': int(reject.sum()),
            'vision_matched': int(len(target))}


def main():
    spin(SlamScanFilter)
