"""Live-course image transport preserves physical depth in millimetres."""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

import cv2
import numpy as np
import pytest
import yaml
from sensor_msgs.msg import CompressedImage


spec = spec_from_file_location('camera_transport', Path(__file__).resolve().parents[1] /
                               'scripts/course_camera_transport.py')
transport = module_from_spec(spec)
spec.loader.exec_module(transport)


def test_lossless_native_depth():
    expected = np.array([[0, 257], [1178, 8000]], dtype=np.uint16)
    ok, png = cv2.imencode('.png', expected)
    assert ok
    message = CompressedImage(format='16UC1; compressedDepth',
                              data=bytes(12) + png.tobytes())
    np.testing.assert_array_equal(transport.depth_image(message), expected)


def test_rejects_other_pixel_formats():
    with pytest.raises(ValueError, match='Unsupported depth format'):
        transport.depth_image(CompressedImage(format='rgb8; jpeg'))


def test_native_observation_bridge_has_no_path_to_create3():
    root = Path(__file__).resolve().parents[1] / 'hardware/tony_course_robot'
    config = yaml.safe_load((root / 'create3_observation_bridge.yaml').read_text())
    assert (config['from_domain'], config['to_domain']) == (29, 129)
    assert set(config['topics']) == {'/odom', '/tf', '/tf_static', '/joint_states', '/imu', '/hazard_detection'}
    for topic, value in config['topics'].items():
        assert value.get('from_domain', config['from_domain']) == 29
        assert value.get('to_domain', config['to_domain']) == 129
        assert 'cmd_vel' not in value.get('remap', topic)


def test_robot_relay_preserves_stamps_and_depth():
    from cv_bridge import CvBridge
    from hardware.tony_course_robot.camera_relay import encode

    bridge = CvBridge()
    for depth in (True, False):
        pixels = (np.array([[0, 257], [1178, 65535]], dtype=np.uint16) if depth
                  else np.full((8, 8, 3), 64, dtype=np.uint8))
        image = bridge.cv2_to_imgmsg(pixels, '16UC1' if depth else 'bgr8')
        image.header.stamp.sec = 42
        image.header.frame_id = 'camera'
        encoded = encode(bridge, image, depth)
        assert encoded.header == image.header
        decoded = (transport.depth_image(encoded) if depth else
                   bridge.compressed_imgmsg_to_cv2(encoded, 'bgr8'))
        np.testing.assert_array_equal(decoded, pixels)


def test_release_is_reproducible_and_contains_runtime_inputs(tmp_path):
    import subprocess
    import tarfile

    repo = Path(__file__).resolve().parents[1]
    for folder in ('hardware', 'scripts'):
        (tmp_path / folder).symlink_to(repo / folder, target_is_directory=True)
    runtime = tmp_path / 'build/real-runtime'
    runtime.mkdir(parents=True)
    for filename in ('controllers.yaml', 'real_robot.urdf', 'dds.xml'):
        (runtime / filename).write_text(filename)
    for name in ('a', 'b'):
        subprocess.run(['bash', 'scripts/package_real_course.sh', name], cwd=tmp_path, check=True)
    assert (tmp_path / 'a').read_bytes() == (tmp_path / 'b').read_bytes()
    with tarfile.open(tmp_path / 'a') as archive:
        names = set(archive.getnames())
        assert {'arm-env.sh', 'runtime/real_robot.urdf', 'runtime/controllers.yaml',
                'runtime/dds.xml', 'scripts/measure_base_turn.py', 'scripts/course_native_drive.py',
                'hardware/tony_arm_control/src/interbotix_arm.cpp',
                'hardware/tony_course_robot/camera_relay.py',
                'hardware/tony_course_robot/units/tony-arm-slider-sdk.service',
                'hardware/tony_course_robot/install_release.sh'} <= names
        assert not any('artifacts/' in path or '__pycache__' in path for path in names)


def test_viewer_preview_keeps_stamp_and_color():
    from unittest.mock import Mock
    from types import SimpleNamespace
    from cv_bridge import CvBridge
    bridge = CvBridge()
    data = np.full((32, 32, 3), (25, 110, 220), dtype=np.uint8)
    image = bridge.cv2_to_imgmsg(data, 'bgr8')
    image.header.stamp.sec = 45
    output = Mock()
    transport.CourseCameraTransport.preview(SimpleNamespace(bridge=bridge), image, output)
    preview, = output.publish.call_args.args
    assert preview.header == image.header
    assert preview.format == 'bgr8; jpeg compressed bgr8'
    np.testing.assert_allclose(bridge.compressed_imgmsg_to_cv2(preview, 'bgr8'), data, atol=4)
