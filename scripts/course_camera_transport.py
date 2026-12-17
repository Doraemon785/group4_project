#!/usr/bin/env python3
"""Decode onboard RGB-D and compress only the debug images requested by RViz."""
import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

from tony_slam_traffic.common import spin


PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'


def depth_image(message):
    if not message.format.startswith('16UC1; compressedDepth'):
        raise ValueError(f'Unsupported depth format: {message.format}')
    data = np.frombuffer(message.data, dtype=np.uint8)
    # PNG after the compressed_depth_image_transport configuration header.
    start = data[:24].tobytes().find(PNG_SIGNATURE)
    if start < 0:
        raise ValueError('Expected PNG compressed depth')
    depth = cv2.imdecode(data[start:], cv2.IMREAD_UNCHANGED)
    if depth is None or depth.dtype != np.uint16 or depth.ndim != 2:
        raise ValueError('Invalid uint16 depth image')
    return depth


class CourseCameraTransport(Node):
    def __init__(self):
        super().__init__('course_camera_transport')
        cv2.setNumThreads(1)
        self.bridge = CvBridge()
        latest = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.color = self.create_publisher(Image, '/course/hardware/rgb_raw', latest)
        self.depth = self.create_publisher(Image, '/course/hardware/depth_raw', latest)
        self.create_subscription(CompressedImage, '/camera_debug/rgb/compressed', self.on_rgb, latest)
        self.create_subscription(CompressedImage, '/course/hardware/depth/compressedDepth', self.on_depth, latest)

        # Humble's image_transport republish subscribes reliably, which cannot
        # receive our best-effort grasp and bowl overlays. Match both QoS here.
        self.previews = {topic: self.create_publisher(CompressedImage, topic + '/compressed', latest)
                         for topic in ('/perception/markers/image', '/course/grasp/image', '/course/bowl/image')}
        self.inputs = {}
        self.create_timer(1., self.update_previews)

    def update_previews(self):
        for topic, output in self.previews.items():
            if not output.get_subscription_count():
                if topic in self.inputs:
                    self.destroy_subscription(self.inputs.pop(topic))
            elif topic not in self.inputs:
                self.inputs[topic] = self.create_subscription(
                    Image, topic, lambda msg, pub=output: self.preview(msg, pub),
                    QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def preview(self, msg, output):
        try:
            pixels = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            ok, jpeg = cv2.imencode('.jpg', pixels, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                output.publish(CompressedImage(header=msg.header, format='bgr8; jpeg compressed bgr8',
                                               data=jpeg.tobytes()))
        except (cv2.error, CvBridgeError, ValueError) as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=3.)

    def on_rgb(self, msg):
        try:
            pixels = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
            self.color.publish(self.bridge.cv2_to_imgmsg(pixels, 'bgr8', header=msg.header))
        except (cv2.error, ValueError) as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=3.)

    def on_depth(self, msg):
        try:
            self.depth.publish(self.bridge.cv2_to_imgmsg(depth_image(msg), '16UC1', header=msg.header))
        except (cv2.error, ValueError) as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=3.)


if __name__ == '__main__':
    spin(CourseCameraTransport)
