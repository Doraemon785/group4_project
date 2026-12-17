"""Regression tests for independent image evidence before crossing the plate face."""
from pathlib import Path

import cv2
import numpy as np

from tony_slam_arm.finger_vision import (alignment_metrics, finger_surfaces, fingertip_edges,
                                        insertion_alignment_ok, match_finger, project,
                                        trained_finger_edges, visible_fingertips)


def test_raised_tips_against_bowl_and_black_tape():
    # 2026-12-18 c278645b at base_insert. Only the debug image survived;
    # use the logged TCP projection for the 2-D test, never invent its depth.
    with np.load(Path(__file__).parent/'data/pick_fingertips.npz') as data:
        gray = np.zeros((480, 640), np.uint8)
        gray[300:, 220:460] = data['raised']
        args = (329, 365, 1.014)
        tips = visible_fingertips(gray, *args)
        np.testing.assert_allclose([np.median(p, axis=0) for p in tips],
                                   [[306, 382], [383, 373]], atol=2)
        for x in [280, 375]:
            hidden = gray.copy()
            hidden[352:400, x:x+42] = 150
            assert visible_fingertips(hidden, *args) is None
        gray[300:, 220:460] = data['tape']
        assert visible_fingertips(gray, *args) is None


def test_measured_tip_depth_when_palm_connects_the_fingers():
    # Real RGB-D pair 26 (2026-12-03), cropped with its original calibration.
    root = Path(__file__).resolve().parents[1]
    model = cv2.ml.RTrees_load(str(root/'config/field/finger_rgbd_rtrees.xml.gz'))
    with np.load(root/'tests/data/pick_fingertips.npz') as data:
        bgr = np.full((480, 640, 3), 150, np.uint8)
        depth = np.zeros((480, 640), np.float32)
        bgr[300:, 220:460] = data['bgr']
        depth[300:, 220:460] = data['depth']*.001
        args = data['k'], data['d'], data['camera'], data['tcp']
        baseline = trained_finger_edges(model, bgr, depth, *args)
        assert baseline is not None
        # Simulate a higher palm occluding the roots, retaining real tip measurements.
        bgr[415:, 280:450] = 22
        depth[415:, 280:450] = .323
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        assert trained_finger_edges(model, bgr, depth, *args) is None
        side, edges, pixels = fingertip_edges(gray, depth, *args)
        np.testing.assert_allclose(side, baseline[0])
        assert abs(np.mean(edges)-np.mean(baseline[1])) < .004
        assert all(p[:, 1].max() < 415 for p in pixels)
        for x in [280, 375]:
            missing = depth.copy()
            missing[:, x:x+60] = 0.
            assert fingertip_edges(gray, missing, *args) is None
        assert fingertip_edges(gray, np.full_like(depth, .48), *args) is None


def test_measured_shift_and_occlusion_on_original_finger_mesh():
    points = finger_surfaces(Path(__file__).resolve().parents[1])[0]
    transform = np.eye(4)
    transform[:3, 3] = [0., 0., .22]
    k = np.array([[375., 0., 160.], [0., 375., 120.], [0., 0., 1.]])
    camera = points + transform[:3, 3]
    uv = np.rint(project(camera, k)).astype(int) + [4, -3]
    depth = np.full((240, 320), .45, np.float32)
    np.minimum.at(depth, (uv[:, 1], uv[:, 0]), camera[:, 2])
    gray = np.where(depth < .4, 70, 140).astype('uint8')
    fit = match_finger(points, transform, k, gray, depth)
    assert fit is not None
    np.testing.assert_allclose(fit[0][:2]*375/.22, [4,-3], atol=1.2)
    # FK and expected pose remain identical even when the actual finger disappears.
    assert match_finger(points, transform, k, np.full_like(gray, 120),
                        np.full_like(depth, .22)) is None
    false_outline = cv2.Canny(gray, 10, 30)
    assert match_finger(points, transform, k, false_outline, np.full_like(depth, .4)) is None


def test_visible_tips_above_occluding_palm():
    # Oblique dock camera: both actual finger meshes point upward in the image.
    transform = np.eye(4)
    c, s = np.cos(np.pi/6), np.sin(np.pi/6)
    transform[:3, :3] = [[0, -1, 0], [-s, 0, -c], [c, 0, -s]]
    transform[:3, 3] = [.035, .14, .35]
    k = np.array([[380., 0., 160.], [0., 380., 120.], [0., 0., 1.]])
    shift = np.array([4, -3])
    for points in finger_surfaces(Path(__file__).resolve().parents[1]):
        camera = points @ transform[:3, :3].T + transform[:3, 3]
        uv = np.rint(project(camera, k)).astype(int) + shift
        background = .65
        depth = np.full((320, 320), background, np.float32)
        np.minimum.at(depth, (uv[:, 1], uv[:, 0]), camera[:, 2])
        gray = np.where(depth < background, 190, 140).astype('uint8')

        # An opaque palm cuts across the projected proximal finger at row 255.
        palm = np.s_[255:, :]
        depth[palm], gray[palm] = .21, 185
        fit = match_finger(points, transform, k, gray, depth)
        assert fit is not None
        np.testing.assert_allclose(fit[0][:2] * k[0, 0] / .38, shift, atol=1.2)
        assert abs(fit[0][2]) < .002

        # The same tip silhouette with a missing base against distant background.
        far = depth.copy()
        far[palm] = background
        assert match_finger(points, transform, k, gray, far) is None
        # Leave the nearby palm and the RGB finger in view, but erase measured tip depth.
        hidden_tip = depth.copy()
        hidden_tip[:255] = background
        assert match_finger(points, transform, k, gray, hidden_tip) is None


def test_gap_includes_upper_lower_plate_and_advance_to_stem():
    left = np.array([[-.011,.027,.010],[-.006,.030,-.012]])
    right = left * [1,-1,1]
    metrics = alignment_metrics(left, right, np.zeros(3), np.array([1.,0.,0.]),
                                np.array([0.,0.,1.]), 0., 0., np.array([.035,.004,.003]))
    np.testing.assert_allclose([metrics[k] for k in ('front','upper','lower','lateral','height')],
                               [.006,.007,.008,.004,-.001])


def test_insertion_alignment_uses_measured_aperture_and_full_sweep():
    import yaml
    recipe = yaml.safe_load((Path(__file__).resolve().parents[1] /
                             'config/field_task.yaml').read_text())['arm']

    def evaluate(gap, offset, drift=0., z=0.):
        left = np.array([[-.01, offset + gap/2, z]])
        right = np.array([[-.01, offset - gap/2, z]])
        metrics = alignment_metrics(left, right, np.zeros(3), np.array([1., 0., 0.]),
                                    np.array([0., 0., 1.]), 0., 0., np.array([.04, drift, 0.]))
        np.testing.assert_allclose(metrics['lateral_limit'], gap/2 - .005)
        return insertion_alignment_ok(metrics, recipe)

    for sign in (-1, 1):
        assert evaluate(.050, sign*.0199)
        assert not evaluate(.050, sign*.0201)
        assert not evaluate(.050, 0., sign*.0201)
        assert not evaluate(.050, sign*.021, -sign*.021)
    assert not evaluate(.030, .011)
    assert evaluate(.050, .0042, z=-.0021)
    assert evaluate(.050, .0042, z=-.003)
    assert not evaluate(.050, .0042, z=-.019)
    assert not evaluate(.050, .0042, z=.019)
