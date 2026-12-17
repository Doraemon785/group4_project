"""A low beige frustum may be visible even when the tag is absent."""
import math
from pathlib import Path

import cv2
import numpy as np

from tony_slam_arm.bowl_vision import UprightBowlModel, _ground, detect_bowl, draw_bowl


def scene(with_bowl, pitch=.19):
    k = np.array([[605., 0., 320.], [0., 605., 246.], [0., 0., 1.]])
    camera = np.eye(4)
    s, c = math.sin(pitch), math.cos(pitch)
    camera[:3, :3] = [[0., -s, c], [-1., 0., 0.], [0., -c, -s]]
    camera[:3, 3] = [0., 0., .415]
    v, u = np.mgrid[:480, :640]
    rays = np.stack([(u-k[0, 2])/k[0, 0], (v-k[1, 2])/k[1, 1], np.ones_like(u)], axis=-1)
    rz = (rays @ camera[:3, :3].T)[:, :, 2]
    depth = np.full(rz.shape, np.inf)
    np.divide(-camera[2, 3], rz, out=depth, where=rz<-.01)
    image = np.full((480, 640, 3), 173, np.uint8)
    center = np.array([1.25, -.10])
    def project(p):
        optical = (p - camera[:3, 3]) @ camera[:3, :3]
        q = optical @ k.T
        return np.rint(q[:, :2]/q[:, 2:3]).astype(np.int32)
    for half, value in ((.095, 65), (.082, 173)):
        corners = np.array([[-1.,-1.], [1.,-1.], [1.,1.], [-1.,1.]]) * half + center
        cv2.fillConvexPoly(image, project(np.c_[corners, np.zeros(4)]), (value, value, value))
    if with_bowl:
        circ = np.column_stack((np.cos(np.linspace(0., 2*np.pi, 42)), np.sin(np.linspace(0., 2*np.pi, 42))))
        for height in np.linspace(.001, .056, 28):
            xy = center + (.0775-.024*height/.056)*circ
            polygon = project(np.c_[xy, np.full(len(xy), height)])
            mask = cv2.fillConvexPoly(np.zeros_like(u, dtype=np.uint8), polygon, 1).astype(bool)
            dist = (height-camera[2, 3])/rz[mask]
            depth[mask] = np.minimum(depth[mask], dist)
            image[mask] = (101, 136, 148)
    depth[~np.isfinite(depth)] = 0.
    return image, depth, k, camera, center


def test_pickup_floor_rejects_wall_base_at_different_camera_angles():
    for pitch in (.19, .26, .34):
        image, depth, k, camera, center = scene(True, pitch)
        # A wall just behind the tape contributes many points near ground level.
        v = np.arange(depth.shape[0])[:, None]
        wall = 1.4 / (camera[0, 2] + (v-k[1, 2])/k[1, 1]*camera[0, 1])
        depth = np.minimum(wall, np.where(depth > 0, depth, np.inf))
        plane = _ground(depth, camera, k, foreground=True)
        assert plane is not None
        assert abs(plane[:2] @ center + plane[2]) < .004
        bowl = detect_bowl(image, depth, k, camera, diameter=.155, height=.056)
        assert bowl is not None
        np.testing.assert_allclose(bowl.center, [*center, .056], atol=.02)


def test_pickup_floor_fallback_and_missing_depth():
    image, depth, k, camera, _ = scene(False)
    depth[int(.70 * len(depth)):] = 0.
    plane = _ground(depth, camera, k, foreground=True)
    np.testing.assert_allclose(plane, np.zeros(3), atol=1e-6)
    depth.fill(0.)
    assert detect_bowl(image, depth, k, camera, diameter=.155, height=.056) is None


def test_rgbd_bowl_without_tag_and_reject_tape_alone():
    image, depth, k, camera, center = scene(True)
    bowl = detect_bowl(image, depth, k, camera, diameter=.155, height=.056)
    assert bowl is not None
    np.testing.assert_allclose(bowl.center, [*center, .056], atol=.04)
    assert bowl.radius == .0775
    labelled = draw_bowl(image, bowl)
    assert np.any(labelled != image)
    assert not np.shares_memory(labelled, image)
    image, depth, k, camera, _ = scene(False)
    assert detect_bowl(image, depth, k, camera, diameter=.155, height=.056) is None


def test_upright_bowl_detects_open_rim_and_requires_measured_height():
    model = UprightBowlModel(Path(__file__).resolve().parents[1]/'config/field/upright_bowl_model.json')
    for target in ([1.39, .10, .056], [.95, -.12, .056]):
        image, floor, k, camera, _ = scene(False)
        optical = camera[:3, :3].T @ (target - camera[:3, 3])
        center = (k @ optical)[:2] / optical[2]
        w = round(k[0, 0] * .155 / optical[2])
        h = round(w * model.aspect)
        x = round(center[0] - w/2)
        y = round(center[1] - h*model.rim_fraction)
        gray = cv2.resize(model.template, (w, h)).astype(int)
        image[y:y+h, x:x+w] = np.clip(gray[..., None] + [-22, 2, 10], 0, 255)
        depth = floor.copy()
        # Known synthetic bowl side is 3.4 cm above the adjacent floor.
        depth[y:y+h, x:x+w] *= (camera[2, 3] - .034)/camera[2, 3]
        bowl = model.detect(image, depth, k, camera, diameter=.155, height=.056)
        assert bowl is not None
        np.testing.assert_allclose(bowl.center, target, atol=.04)
        assert model.detect(image, floor, k, camera, diameter=.155, height=.056) is None


def test_upright_bowl_rejects_inverted_bowl():
    model = UprightBowlModel(Path(__file__).resolve().parents[1]/'config/field/upright_bowl_model.json')
    image, depth, k, camera, _ = scene(True)
    assert model.detect(image, depth, k, camera, diameter=.155, height=.056) is None
