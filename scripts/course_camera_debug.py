#!/usr/bin/env python3
"""Manually aim the course camera and label its live RGB image."""
import math
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml

from tony_slam_arm.field_targets import detect_pickup_tag
from tony_slam_arm.gazebo_pick import GIMBAL_JOINTS
from tony_slam_traffic.vision import GREEN, RED, STOP, detect_markers


TRAFFIC_LABELS = {
    STOP: ('STOP', (30, 175, 255)),
    RED: ('RED', (35, 35, 248)),
    GREEN: ('GREEN', (35, 205, 30)),
}


def annotate(bgr, marker_id, parameters, traffic):
    _, markers = detect_markers(bgr, **traffic)
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    quads, ids, _ = detect_pickup_tag(gray, marker_id, parameters, bgr=bgr)
    view = bgr.copy()
    for marker in markers:
        label = TRAFFIC_LABELS.get(marker['kind'])
        if label is None:
            continue
        name, color = label
        x, y, width, height = marker['bbox']
        cv2.rectangle(view, (x, y), (x + width - 1, y + height - 1), color, 2)
        caption(view, name, x, y, color)
    if ids is not None:
        for tag_id, quad in zip(ids.ravel(), quads):
            corners = np.rint(quad.reshape(4, 2)).astype(np.int32)
            color = (255, 210, 45)
            cv2.polylines(view, [corners], True, color, 2, cv2.LINE_AA)
            cv2.circle(view, tuple(corners[0]), 3, color, -1, cv2.LINE_AA)
            x, y = corners.min(axis=0)
            caption(view, f'AprilTag {tag_id}', x, y, color)
    return view


def caption(view, name, x, y, color):
    width = cv2.getTextSize(name, cv2.FONT_HERSHEY_SIMPLEX, .53, 1)[0][0]
    x = int(np.clip(x, 0, max(0, view.shape[1] - width - 6)))
    y = max(20, int(y))
    cv2.rectangle(view, (x, y - 20), (x + width + 6, y), color, -1)
    cv2.putText(view, name, (x + 3, y - 5), cv2.FONT_HERSHEY_SIMPLEX, .53,
                (20, 20, 20), 1, cv2.LINE_AA)


class CameraDebug(Node):
    def __init__(self):
        super().__init__('course_camera_debug')
        self.real = self.declare_parameter('real', False).value
        share = Path(get_package_share_directory('tony_slam'))
        task = yaml.safe_load((share / 'config/field_task.yaml').read_text())
        self.marker_id = task['marker']['id']
        self.gimbal = task['gimbal']
        self.traffic = yaml.safe_load((share / 'config/traffic.yaml').read_text())[
            'front_marker_detector']['ros__parameters']
        self.traffic.pop('use_sim_time', None)
        self.params = cv2.aruco.DetectorParameters_create()
        self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.params.cornerRefinementWinSize = 2
        self.bridge = CvBridge()
        self.angles = None
        self.frame = None
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        if self.real:
            from pan_tilt_msgs.msg import PanTiltCmdDeg
            self.command_type = PanTiltCmdDeg
            self.commands = self.create_publisher(PanTiltCmdDeg, '/pan_tilt_cmd_deg', 1)
            image_type, image_topic = CompressedImage, '/camera_debug/rgb/compressed'
            joints_topic = '/camera_debug/gimbal_joint_states'
        else:
            self.commands = self.create_publisher(
                JointTrajectory, '/px100/gimbal_controller/joint_trajectory', 1)
            image_type, image_topic = Image, '/dock_camera/image_raw'
            joints_topic = '/robot_joint_states'
        self.create_subscription(image_type, image_topic, self.on_image, latest)
        self.create_subscription(JointState, joints_topic, self.on_joints, latest)
        self.overlay = self.create_publisher(Image, '/course/camera_debug/image', latest)

    def on_image(self, message):
        self.frame = message

    def on_joints(self, message):
        poses = dict(zip(message.name, message.position))
        if all(name in poses and math.isfinite(poses[name]) for name in GIMBAL_JOINTS):
            self.angles = [poses[name] for name in GIMBAL_JOINTS]

    def aim(self, angles):
        if self.real:
            yaw, pitch = map(math.degrees, angles)
            self.commands.publish(self.command_type(yaw=yaw, pitch=pitch, speed=10))
            return
        duration = max(.08, max(abs(goal - measured) for goal, measured in zip(
            angles, self.angles)) / self.gimbal['rate_limit'])
        point = JointTrajectoryPoint(positions=angles, time_from_start=Duration(seconds=duration).to_msg())
        self.commands.publish(JointTrajectory(joint_names=list(GIMBAL_JOINTS), points=[point]))

    def next_frame(self):
        message, self.frame = self.frame, None
        if message is None:
            return None
        try:
            bgr = (self.bridge.compressed_imgmsg_to_cv2(message, 'bgr8') if self.real
                   else self.bridge.imgmsg_to_cv2(message, 'bgr8'))
            view = annotate(bgr, self.marker_id, self.params, self.traffic)
            self.overlay.publish(self.bridge.cv2_to_imgmsg(view, 'bgr8', header=message.header))
            return cv2.cvtColor(view, cv2.COLOR_BGR2RGB)
        except (CvBridgeError, cv2.error) as exc:
            self.get_logger().warning(f'Could not annotate camera frame: {exc}', throttle_duration_sec=2.)


class Preview(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.frame = QtGui.QImage()
        self.setMinimumSize(640, 480)

    def paintEvent(self, event):
        painter = QtGui.QPainter(self)
        painter.fillRect(self.rect(), QtGui.QColor('#1b1e23'))
        if self.frame.isNull():
            painter.setPen(QtGui.QColor('#eeeeee'))
            painter.drawText(self.rect(), QtCore.Qt.AlignCenter, '等待云台相机画面')
            return
        size = self.frame.size().scaled(self.size(), QtCore.Qt.KeepAspectRatio)
        rect = QtCore.QRect(QtCore.QPoint(), size)
        rect.moveCenter(self.rect().center())
        painter.setRenderHint(QtGui.QPainter.SmoothPixmapTransform)
        painter.drawImage(rect, self.frame)


class CameraWindow(QtWidgets.QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.setWindowTitle('真机相机调试 · Robot 129' if node.real else '课程相机调试 · Gazebo')
        layout = QtWidgets.QVBoxLayout(self)
        self.preview = Preview()
        layout.addWidget(self.preview, 1)
        self.sliders, self.readouts = [], []
        limit = math.floor(math.degrees(node.gimbal['angle_limit']) * 10)
        self.send_timer = QtCore.QTimer(self, singleShot=True, interval=70)
        self.send_timer.timeout.connect(self.send)
        for name in ('横转', '俯仰'):
            row = QtWidgets.QHBoxLayout()
            row.addWidget(QtWidgets.QLabel(name))
            slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            slider.setRange(-limit, limit)
            slider.setEnabled(False)
            slider.valueChanged.connect(self.queue_target)
            row.addWidget(slider, 1)
            readout = QtWidgets.QLabel('等待云台反馈')
            readout.setMinimumWidth(185)
            row.addWidget(readout)
            layout.addLayout(row)
            self.sliders.append(slider)
            self.readouts.append(readout)

        self.ros_timer = QtCore.QTimer(self, interval=6)
        self.ros_timer.timeout.connect(self.poll_ros)
        self.ros_timer.start()
        self.view_timer = QtCore.QTimer(self, interval=30)
        self.view_timer.timeout.connect(self.refresh)
        self.view_timer.start()
        self.resize(900, 730)

    def queue_target(self, _):
        if self.sliders[0].isEnabled():
            if not self.send_timer.isActive():
                self.send_timer.start()

    def send(self):
        if self.node.angles is not None and self.node.commands.get_subscription_count():
            self.node.aim([math.radians(slider.value() / 10) for slider in self.sliders])

    def poll_ros(self):
        if rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.)
        else:
            self.close()

    def refresh(self):
        frame = self.node.next_frame()
        if frame is not None:
            height, width, _ = frame.shape
            self.preview.frame = QtGui.QImage(
                frame.data, width, height, frame.strides[0], QtGui.QImage.Format_RGB888).copy()
            self.preview.update()
        if self.node.angles is None:
            return
        connected = bool(self.node.commands.get_subscription_count())
        for slider, readout, measured in zip(self.sliders, self.readouts, self.node.angles):
            angle = math.degrees(measured)
            if connected and not slider.isEnabled():
                blocker = QtCore.QSignalBlocker(slider)
                slider.setValue(round(angle * 10))
                del blocker
            slider.setEnabled(connected)
            readout.setText(f'目标 {slider.value()/10:+.1f}°   实测 {angle:+.1f}°'
                            if connected else '等待云台控制器')


def main():
    cv2.setNumThreads(1)
    rclpy.init()
    app = QtWidgets.QApplication(rclpy.utilities.remove_ros_args(sys.argv))
    node = CameraDebug()
    try:
        window = CameraWindow(node)
        window.show()
        app.exec_()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
