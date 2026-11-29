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
