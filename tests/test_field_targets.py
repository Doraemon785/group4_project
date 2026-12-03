"""Regression cases for field target geometry, with no ROS graph required."""
import math
import unittest

import cv2
import numpy as np

from tony_slam_arm.field_scene import MARKER_BITS
from tony_slam_arm.field_targets import TAG_FAMILY, bowl_geometry, detect_pickup_tag, docking_pose, floor_squares, marker_pose


class FieldTargetTests(unittest.TestCase):
    def test_oblique_pickup_reads_id_and_returns_oriented_camera_pixels(self):
        # Supersample a tilted top plate, including its thin quiet zone and stem.
        scale = 8
        corners = np.float32([[60, 45], [81, 49], [71, 57], [50, 52]])
        square = np.float32([[12, 12], [92, 12], [92, 92], [12, 92]]) - .5
        warp = cv2.getPerspectiveTransform(square, corners * scale)
        parameters = cv2.aruco.DetectorParameters_create()
        for tag in (2, 3):
            for quarter in range(4):
                with self.subTest(tag=tag, quarter=quarter):
                    plate = np.full((104, 104, 3), [0, 185, 195], np.uint8)
                    plate[8:96, 8:96] = 205
                    bits = cv2.aruco.drawMarker(TAG_FAMILY, tag, 80)
                    plate[12:92, 12:92] = np.rot90(bits, quarter)[:, :, None]
                    image = np.full((110*scale, 150*scale, 3), 28, np.uint8)
                    cv2.rectangle(image, (55*scale, 72*scale), (82*scale, 77*scale), (0, 160, 190), -1)
                    cv2.rectangle(image, (64*scale, 49*scale), (67*scale, 73*scale), (0, 160, 190), -1)
                    size = (image.shape[1], image.shape[0])
                    cover = cv2.warpPerspective(np.full(plate.shape[:2], 255, np.uint8), warp, size) > 0
                    image[cover] = cv2.warpPerspective(plate, warp, size)[cover]
                    image = cv2.resize(image, (150, 110), interpolation=cv2.INTER_AREA)
                    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
                    quads, ids, _ = detect_pickup_tag(gray, parameters, bgr=image)
                    self.assertIsNotNone(ids)
                    self.assertIn(tag, ids)
                    expected = np.roll(corners, quarter, axis=0) - .5 + .5/scale
                    np.testing.assert_allclose(quads[list(ids.ravel()).index(tag)][0], expected, atol=3.)

    def test_unrestricted_ids_preserve_canonical_yaw(self):
        intrinsics = np.array([[520., 0, 250], [0, 520., 200], [0, 0, 1.]])
        optical_to_base = np.diag([1., -1., -1., 1.])
        optical_to_base[2, 3] = .50
        for tag_id in (0, 4, len(TAG_FAMILY.bytesList)-1):
            bits = cv2.aruco.drawMarker(TAG_FAMILY, tag_id, 64)
            for quarter in range(4):
                with self.subTest(tag_id=tag_id, quarter=quarter):
                    image = np.full((400, 500), 220, dtype=np.uint8)
                    image[168:232, 218:282] = np.rot90(bits, quarter)
                    _, _, rotation = marker_pose(image, intrinsics, np.zeros(5), .048, optical_to_base)
                    angle = quarter * math.pi / 2
                    np.testing.assert_allclose(rotation[:2, 0], [math.cos(angle), math.sin(angle)], atol=.01)

    def test_depth_and_oblique_view_recover_flat_tag_center_and_yaw(self):
        side, yaw = .043, .31
        K = np.array([[382., 0., 319.5], [0., 382., 239.5], [0., 0., 1.]])
        angle = .67
        camera = np.eye(4)
        camera[:3, :3] = [[0., -math.sin(angle), math.cos(angle)], [-1., 0., 0.],
                           [0., -math.cos(angle), -math.sin(angle)]]
        camera[:3, 3] = [.02, .025, .41]
        center = np.array([.35, .01, .106])
        cs, sn = math.cos(yaw), math.sin(yaw)
        axes = np.array([[cs, -sn, 0], [sn, cs, 0], [0, 0, 1.]])
        corners = np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]]) * side/2
        optical = (center + corners @ axes.T - camera[:3, 3]) @ camera[:3, :3]
        pixels, _ = cv2.projectPoints(optical, np.zeros(3), np.zeros(3), K, None)
        detections = ([pixels.reshape(1, 4, 2)], np.array([[2]]), [])
        depth = np.full((480, 640), ((center-camera[:3, 3]) @ camera[:3, :3])[2])
        args = (None, K, np.zeros(5), side, camera)
        _, point, rotation = marker_pose(*args, detections=detections, depth=depth)
        np.testing.assert_allclose(point, center, atol=1e-5)
        np.testing.assert_allclose(rotation, axes, atol=1e-5)
        _, shifted, _ = marker_pose(*args, detections=detections, depth=depth + .15)
        self.assertAlmostEqual(((shifted - point) @ camera[:3, :3])[2], .15)
        self.assertIsNone(marker_pose(*args, detections=detections, depth=depth * 0))

    def test_marker_keeps_its_orientation_through_four_rotations(self):
        image = np.full((400, 500), 220, dtype=np.uint8)
        intrinsics = np.array([[520., 0, 250], [0, 520., 200], [0, 0, 1.]])
        optical_to_base = np.diag([1., -1., -1., 1.])
        optical_to_base[2, 3] = .50
        bits = np.array([[int(bit) for bit in row] for row in MARKER_BITS])
        tag = np.kron(np.pad(bits, 1), np.ones((8, 8))).astype(np.uint8) * 255
        for quarter in range(4):
            image[168:232, 218:282] = np.rot90(tag, quarter)
            estimate = marker_pose(image, intrinsics, np.zeros(5), .048, optical_to_base)
            self.assertIsNotNone(estimate)
            _, _, orientation = estimate
            np.testing.assert_allclose(orientation[:2, 0],
                                       [math.cos(quarter * math.pi / 2), math.sin(quarter * math.pi / 2)],
                                       atol=.01)

    def test_floor_square_from_oblique_view_without_depth_on_black_tape(self):
        k = np.array([[420., 0., 320.], [0., 420., 240.], [0., 0., 1.]])
        a = .52
        camera = np.eye(4)
        camera[:3,:3] = [[0., -math.sin(a), math.cos(a)], [-1., 0., 0.],
                          [0., -math.cos(a), -math.sin(a)]]
        camera[2,3] = .40
        v, u = np.indices((480, 640))
        rays = np.stack(((u-320.)/420., (v-240.)/420., np.ones_like(u)), axis=-1) @ camera[:3,:3].T
        depth = -.40 / np.minimum(rays[:,:,2], -.001)
        xyz = rays * depth[:,:,None] + camera[:3,3]
        for side, distance, angle in ((.15, .66, .24), (.15, 1.10, -.33), (.222, .85, .27)):
            xy = xyz[:,:,:2]-[distance, .03]
            radius = np.max(abs(xy @ [[math.cos(angle), -math.sin(angle)],
                                      [math.sin(angle), math.cos(angle)]]), axis=2)
            tape = (radius < side/2) & (radius > side/2-.009)
            image = np.where(tape, 28, 170).astype(np.uint8)
            black_invalid = np.where(tape, 0., depth)
            squares = floor_squares(image, black_invalid, k, None, camera, side)
            self.assertEqual(len(squares), 1)
            self.assertTrue(floor_squares(image, black_invalid, k, None, camera, side, strict=True))
            self.assertFalse(floor_squares(image, black_invalid, k, None, camera, side * 1.3, strict=True))
            stripe = np.where(tape & (xy[:, :, 0] < -.04), 28, 170).astype(np.uint8)
            self.assertFalse(floor_squares(stripe, black_invalid, k, None, camera, side, strict=True))
            np.testing.assert_allclose(squares[0][0], [distance,.03,0.], atol=.009)
            # Project the top and side of a low offset bowl. It can cover the
            # far line and the centre of the frame in the RGB image.
            bowl_image = image.copy()
            bowl_depth = black_invalid.copy()
            for z in np.linspace(.0, .056, 25):
                dz = (z-.40)/np.minimum(rays[:,:,2], -.001)
                bx = dz*rays[:,:,0]-distance-.012
                by = dz*rays[:,:,1]-.03
                visible = bx*bx+by*by < .0775**2
                bowl_image[visible] = 118
                bowl_depth[visible] = dz[visible]
            with self.subTest(side=side, distance=distance):
                partial = floor_squares(bowl_image, bowl_depth, k, None, camera, side)
                self.assertTrue(partial)
                np.testing.assert_allclose(partial[0][0], [distance,.03,0.], atol=.018)
            solid = np.where(radius < side/2, 28, 170).astype(np.uint8)
            self.assertFalse(floor_squares(solid, depth, k, None, camera, side))
            self.assertFalse(floor_squares(image, depth*.70, k, None, camera, side))
        for width, expected in ((.078, False), (.125, True), (.203, True), (.247, False)):
            r = np.max(np.abs(xyz[:, :, :2] - [.7, .03]), axis=2)
            stripe = (r < width/2) & (r > width/2-.006)
            image = np.where(stripe, 28, 170).astype(np.uint8)
            found = floor_squares(image, depth, k, None, camera, .15, strict=True, side_bounds=(.10, .22))
            self.assertEqual(bool(found), expected)

    def test_place_outside_bowl_roi_is_rejected_and_partial_tape_keeps_its_own_center(self):
        k = np.array([[420., 0., 320.], [0., 420., 240.], [0., 0., 1.]])
        pitch = .55
        camera = np.eye(4)
        camera[:3, :3] = [[0., -math.sin(pitch), math.cos(pitch)], [-1., 0., 0.],
                          [0., -math.cos(pitch), -math.sin(pitch)]]
        camera[2, 3] = .40
        v, u = np.indices((480, 640))
        rays = np.stack(((u-320.)/420., (v-240.)/420., np.ones_like(u)), axis=-1) @ camera[:3,:3].T
        depth = -.40 / np.minimum(rays[:,:,2], -.001)
        xy = (rays * depth[:,:,None] + camera[:3,3])[:,:,:2] - [.65, .03]
        close = (abs(xy[:,:,0] + .075) < .004) & (abs(xy[:,:,1]) < .075)
        side = (abs(xy[:,:,1] - .075) < .004) & (abs(xy[:,:,0]) < .075)
        bowl = np.array([.666, .021, .056])
        for tape in (close, close | side):
            image = np.where(tape, 28, 170).astype(np.uint8)
            black_invalid = np.where(tape, 0., depth)
            found = floor_squares(image, black_invalid, k, None, camera, .15,
                                  strict=True, bowl_hint=bowl)
            self.assertTrue(found)
            np.testing.assert_allclose(found[0][0], [.65, .03, 0.], atol=.009)
            if not np.any(tape & side):
                self.assertFalse(floor_squares(image, black_invalid, k, None, camera, .15,
                                               strict=True, bowl_hint=[.692, .03, .056]))
            self.assertFalse(floor_squares(image, black_invalid, k, None, camera, .15,
                                           strict=True, bowl_hint=[.90, .03, .056]))

    def test_bowl_center_is_not_tape_center(self):
        x, y = np.meshgrid(np.linspace(-.078, .078, 35), np.linspace(-.078, .078, 35))
        mask = x*x + y*y < .0775**2
        points = np.c_[.76 + x[mask], .16 + y[mask], np.full(mask.sum(), .060)]
        center, radius = bowl_geometry(points, .155, .056, tape=[.70, .10, 0])
        np.testing.assert_allclose(center, [.76, .16, .060], atol=.004)
        self.assertAlmostEqual(radius, .0775, delta=.004)
        self.assertIsNone(bowl_geometry(points * [1, 1, 0], .155, .056, tape=[.70, .10, 0]))

    def test_visible_sidewall_does_not_lower_reported_top(self):
        angles = np.arange(120) * (2 * np.pi / 120)
        xy = np.array([np.cos(angles), np.sin(angles)]).T
        rim = np.c_[.077 * xy + [.6, .1], np.full(len(xy), .047)]
        rings = [np.c_[r * xy + [.6, .1], np.full(len(xy), .058)] for r in np.arange(.006, .078, .006)]
        center, _ = bowl_geometry(np.vstack([*rings, *([rim] * 16)]), .155, .056)
        np.testing.assert_allclose(center, [.6, .1, .058], atol=.0001)

    def test_docking_follows_face_normal(self):
        target = np.array([1., 2., .08])
        for yaw in [.37, .37 + math.pi / 2, .37 + math.pi, .37 + 3 * math.pi / 2]:
            xy, heading = docking_pose(target, yaw, .32)
            np.testing.assert_allclose(xy + .32 * np.array([math.cos(heading), math.sin(heading)]),
                                       target[:2], atol=1e-9)


if __name__ == '__main__':
    unittest.main()
