import cv2
import numpy as np
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .common import publish_json, spin, stamp_seconds
from .vision import detect_markers


class FrontMarkerDetector(Node):
    def __init__(self):
        super().__init__('front_marker_detector')
        cv2.setNumThreads(1)
        for key, value in {'min_area': 100, 'min_saturation': 95, 'min_value': 65}.items():
            self.declare_parameter(key, value)
        self.bridge = CvBridge()
        self.mask_pub = self.create_publisher(Image, '/perception/marker_mask', 5)
        self.image_pub = self.create_publisher(Image, '/perception/markers/image', 5)
        self.events = self.create_publisher(String, '/perception/markers', 5)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)

    def on_image(self, message):
        try:
            bgr = self.bridge.imgmsg_to_cv2(message, 'bgr8')
            labels, found = detect_markers(bgr, **{p: self.get_parameter(p).value
                for p in ['min_area', 'min_saturation', 'min_value']})
            healthy = bool(np.std(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)) > 3)
            mask = self.bridge.cv2_to_imgmsg(labels, 'mono8')
            mask.header = message.header
            self.mask_pub.publish(mask)
            publish_json(self.events, {'stamp': stamp_seconds(message.header.stamp),
                'frame': message.header.frame_id, 'healthy': healthy, 'objects': found})
            names = {1: 'STOP', 2: 'RED', 3: 'GREEN', 4: 'UNCERTAIN'}
            debug = bgr.copy()
            for item in found:
                x, y, w, h = item['bbox']
                cv2.rectangle(debug, (x, y), (x+w, y+h), (0, 255, 255), 2)
                cv2.putText(debug, names[item['kind']], (x, max(18, y-5)),
                            cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 255, 255), 2)
            image = self.bridge.cv2_to_imgmsg(debug, 'bgr8'); image.header = message.header
            self.image_pub.publish(image)
        except (ValueError, cv2.error) as error:
            self.get_logger().error(str(error))


def main():
    spin(FrontMarkerDetector)
