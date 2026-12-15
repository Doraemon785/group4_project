#!/usr/bin/env python3
"""Send aligned RGB-D over Wi-Fi with the acquisition stamps intact."""
import struct

import cv2
from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


def encode(bridge, image, depth):
    if not depth:
        result = bridge.cv2_to_compressed_imgmsg(bridge.imgmsg_to_cv2(image, 'bgr8'), 'jpg')
    else:
        if image.encoding != '16UC1':
            raise ValueError(f'Expected aligned Z16 depth, got {image.encoding}')
        ok, png = cv2.imencode('.png', bridge.imgmsg_to_cv2(image, 'passthrough'))
        if not ok:
            raise ValueError('Depth compression failed')
        result = CompressedImage(format='16UC1; compressedDepth png')
        result.data = struct.pack('<iff', 0, 0., 0.) + png.tobytes()
    result.header = image.header
    return result


class Relay(Node):
    def __init__(self):
        super().__init__('course_camera_relay')
        self.bridge = CvBridge()
        self.stream('color', '/camera_debug/rgb/compressed', False)
        self.stream('aligned_depth_to_color', '/course/hardware/depth/compressedDepth', True)

    def stream(self, source, target, depth):
        publisher = self.create_publisher(CompressedImage, target, qos_profile_sensor_data)

        def send(image):
            try:
                publisher.publish(encode(self.bridge, image, depth))
            except (ValueError, CvBridgeError, cv2.error) as exc:
                self.get_logger().error(str(exc), throttle_duration_sec=3.)

        self.create_subscription(Image, f'/dock_camera/{source}/image_raw', send, qos_profile_sensor_data)


if __name__ == '__main__':
    cv2.setNumThreads(1)
    rclpy.init()
    rclpy.spin(Relay())
