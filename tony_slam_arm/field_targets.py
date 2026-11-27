"""Camera geometry for the field workpiece and its low support."""
import math
from functools import lru_cache

import cv2
import numpy as np

TAG_FAMILY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)


# Canonical patch with a ten-pixel sampling pitch for each of the 8x8 cells.
_PATCH_SIZE = 112
_FACE = np.float32([[16, 16], [96, 16], [96, 96], [16, 96]])
_PATCH_MASK = np.zeros((_PATCH_SIZE, _PATCH_SIZE), np.uint8)
_PATCH_MASK[18:94, 18:94] = 255
_PATCH_FAMILY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
_PATCH_FAMILY.maxCorrectionBits = 1
_PATCH_PARAMS = cv2.aruco.DetectorParameters_create()
_PATCH_PARAMS.errorCorrectionRate = 1.


@lru_cache(maxsize=4)
def _tag_rotations(marker_id):
    patch = np.full((_PATCH_SIZE, _PATCH_SIZE), 255, np.uint8)
    patch[16:96, 16:96] = cv2.aruco.drawMarker(TAG_FAMILY, marker_id, 80)
    return [np.ascontiguousarray(np.rot90(patch, k)) for k in range(4)]


def _face_warps(bgr, gray):
    # Yellow locates the workpiece; printed bits on its upper plate must still
    # decode in the original camera data. The red channel separates black ink
    # from the yellow backing without conflating both as dark blue pixels.
    yellow = cv2.inRange(cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV), (15, 60, 45), (42, 255, 255))
    contours, _ = cv2.findContours(yellow, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        if min(w, h) < 8:
            continue
        left, top = max(0, x-3), max(0, y-h//4)
        roi = bgr[top:y+round(.68*h), left:x+w+3, 2]
        dark, bright = np.percentile(roi, [3, 97])
        for fraction in (.09, .40):
            ink = cv2.findNonZero(np.uint8(roi < dark + fraction*(bright-dark)))
            if ink is None:
                continue
            hull = cv2.convexHull(ink)
            perimeter = cv2.arcLength(hull, True)
            for epsilon in (.02, .045, .07):
                corners = cv2.approxPolyDP(hull, epsilon*perimeter, True)
                if len(corners) == 4:
                    break
            if len(corners) != 4 or cv2.contourArea(corners) < 16:
                continue
            quad = np.float32(corners.reshape(4, 2) + [left, top])
            # Dark pixel centres underestimate the width of the blurred border.
            quad = quad.mean(axis=0) + 1.12*(quad - quad.mean(axis=0))
            warp = cv2.getPerspectiveTransform(quad, _FACE)
            yield warp, cv2.warpPerspective(gray, warp, (_PATCH_SIZE, _PATCH_SIZE))


def _decode_oblique_face(bgr, gray, marker_id):
    refs = _tag_rotations(marker_id)
    hypotheses = []
    for warp, patch in _face_warps(bgr, gray):
        ink = patch[20:92, 20:92].astype(np.float32)
        ink -= ink.mean()
        ink /= max(1., ink.std())
        score, rotation = max((np.mean(ink*(ref[20:92, 20:92]/127.5 - 1)), k)
                              for k, ref in enumerate(refs))
        hypotheses.append((score, rotation, warp, patch))
    # Bound the expensive subpixel alignment to the two best image matches.
    for _, rotation, warp, patch in sorted(hypotheses, key=lambda item: -item[0])[:2]:
        try:
            score, affine = cv2.findTransformECC(
                refs[rotation], patch, np.eye(2, 3, dtype=np.float32), cv2.MOTION_AFFINE,
                (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 35, .0001), _PATCH_MASK, 5)
        except cv2.error:
            continue  # A singular or non-converging fit supplies no observation.
        if not np.isfinite(score) or score < .65:
            continue
        aligned = cv2.warpAffine(patch, affine, (_PATCH_SIZE, _PATCH_SIZE),
                                 flags=cv2.WARP_INVERSE_MAP | cv2.INTER_LINEAR)
        # Normalize the quiet zone only. The black border and all data cells
        # come from the image, including for the final full-dictionary decode.
        aligned[:15] = aligned[97:] = 255
        aligned[:, :15] = aligned[:, 97:] = 255
        corners, ids, _ = cv2.aruco.detectMarkers(aligned, _PATCH_FAMILY, parameters=_PATCH_PARAMS)
        if ids is not None and marker_id in ids:
            quad = corners[list(ids.ravel()).index(marker_id)]
            original = cv2.perspectiveTransform(cv2.transform(quad, affine), np.linalg.inv(warp))
            return [original], np.array([[marker_id]], dtype=np.int32), []
    return None


def detect_pickup_tag(gray, marker_id, parameters, *, bgr=None):
    detection = cv2.aruco.detectMarkers(gray, TAG_FAMILY, parameters=parameters)
    if detection[1] is not None and marker_id in detection[1]:
        return detection
    # Near-horizontal views compress the top of the tag to a few pixel rows.
    # A second decode at twice the raster size recovers some of these candidates.
    for interpolation in (cv2.INTER_LINEAR, cv2.INTER_NEAREST):
        enlarged = cv2.resize(gray, None, fx=2, fy=2, interpolation=interpolation)
        corners, ids, _ = cv2.aruco.detectMarkers(enlarged, TAG_FAMILY, parameters=parameters)
        if ids is not None and marker_id in ids:
            return [(quad + .5) / 2 - .5 for quad in corners], ids, []
    if bgr is not None:
        recovered = _decode_oblique_face(bgr, gray, marker_id)
        if recovered is not None:
            return recovered
    return detection


def marker_pose(gray, intrinsics, distortion, side, optical_to_base, marker_id=2, *,
                detections=None, depth=None):
    """Detect the AprilTag and return its center and +X axis in base_link."""
    quads, ids, _ = (cv2.aruco.detectMarkers(gray, TAG_FAMILY)
                    if detections is None else detections)
    if ids is None:
        return None
    half = side / 2
    corners = np.array([[-half, half, 0], [half, half, 0],
                        [half, -half, 0], [-half, -half, 0]], dtype=float)
    best = None
    for quad, tag_id in zip(quads, ids.ravel()):
        if tag_id != marker_id:
            continue
        # The decoder orders pixel corners by the marker's orientation.
        method = cv2.SOLVEPNP_ITERATIVE if detections is None else cv2.SOLVEPNP_IPPE_SQUARE
        count, vectors, translations, errors = cv2.solvePnPGeneric(
            corners, quad.reshape(4, 2), intrinsics, distortion, flags=method)
        for vector, translation, error in zip(vectors, translations, errors):
            score = float(error.item())
            if not count or not np.isfinite(score) or translation[2, 0] <= 0:
                continue
            if depth is not None:
                pixel, _ = cv2.projectPoints(np.zeros((1, 3)), vector, translation, intrinsics, distortion)
                u, v = np.rint(pixel.reshape(2)).astype(int)
                roi = depth[max(0, v-1):max(0, v+2), max(0, u-1):max(0, u+2)]
                depths = roi[np.isfinite(roi) & (roi > 0.)]
                if len(depths) < 5:
                    continue
                measured = float(np.median(depths))
                if abs(measured - translation[2, 0]) > .06:
                    continue
                translation = translation * (measured / translation[2, 0])
            orientation = optical_to_base[:3, :3] @ cv2.Rodrigues(vector)[0]
            position = optical_to_base[:3, :3] @ translation.ravel() + optical_to_base[:3, 3]
            if orientation[2, 2] < .85 or not .075 < position[2] < .145:
                continue
            if depth is not None:
                # The tag lies flat on its pedestal. Intersect the four corner rays
                # with the measured top plane and fit both tag axes to one planar yaw.
                xy = cv2.undistortPoints(quad, intrinsics, distortion).reshape(4, 2)
                rays = np.column_stack((xy, np.ones(4))) @ optical_to_base[:3, :3].T
                if np.any(rays[:, 2] >= -1e-4):
                    continue
                origin = optical_to_base[:3, 3]
                points = origin + rays * ((position[2] - origin[2]) / rays[:, 2])[:, None]
                dx = points[1] + points[2] - points[0] - points[3]
                dy = points[0] + points[1] - points[2] - points[3]
                yaw = math.atan2(dx[1] - dy[0], dx[0] + dy[1])
                c, s = math.cos(yaw), math.sin(yaw)
                orientation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
                position = points.mean(axis=0)
            if best is None or score < best[0]:
                best = score, position, orientation
    return best


def tape_center(points, gray):
    """Find a dark rectangular outline in near-floor RGB-D points."""
    dark = points[(gray < 90) & (points[:, 2] > -.018) & (points[:, 2] < .022) &
                  (points[:, 0] > .20) & (points[:, 0] < 2.0)]
    if len(dark) < 12:
        return None
    xy = dark[:, :2].astype(np.float32)
    # A local candidate is evaluated by rectangle extent, not its proximity to
    # the bowl's eventual center.
    best = None
    for seed in xy[::max(1, len(xy)//18)]:
        ids = np.flatnonzero(np.sum((xy - seed)**2, axis=1) < .25**2)
        if len(ids) < 12:
            continue
        center, (w, h), _ = cv2.minAreaRect(xy[ids])
        if min(w, h) < .12 or max(w, h) > .32:
            continue
        area = cv2.contourArea(cv2.convexHull(xy[ids]))
        if area < .70 * w * h:
            continue
        score = abs(w - .22) + abs(h - .22)
        if best is None or score < best[0]:
            best = score, np.array([*center, np.median(dark[ids, 2])])
    return None if best is None else best[1]


def bowl_geometry(base_points, diameter, height, tape=None):
    """Fit the center and radius of the visible circular top in depth data."""
    points = base_points[(base_points[:, 2] > height - .012) &
                         (base_points[:, 2] < height + .030) &
                         (base_points[:, 0] > .18)]
    if len(points) < 12:
        return None
    step = .008
    points = points[(points[:, 0] < 2.0) & (abs(points[:, 1]) < 1.30)]
    if not len(points):
        return None
    ij = np.floor((points[:, :2] + [0, 1.30]) / step).astype(int)
    mask = np.zeros((327, 252), np.uint8)
    mask[ij[:, 1], ij[:, 0]] = 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    n, labels, _, _ = cv2.connectedComponentsWithStats(mask)
    candidates = []
    for i in range(1, n):
        group = points[labels[ij[:, 1], ij[:, 0]] == i]
        if len(group) < 12:
            continue
        xy = group[:, :2]
        hull = cv2.convexHull(xy.astype(np.float32)).reshape(-1, 2)
        if len(hull) < 5:
            continue
        (x, y), r = cv2.minEnclosingCircle(hull)
        if not .82 * diameter / 2 <= r <= 1.17 * diameter / 2:
            continue
        # Reject narrow strips and small visible crescents. Wait for a clear view.
        area = cv2.contourArea(hull)
        if area < .57 * math.pi * (diameter / 2)**2:
            continue
        hint = 0. if tape is None else .2 * min(.30, np.linalg.norm(np.asarray(tape[:2]) - [x, y]))
        # The visible rim includes the vertical sidewall. Estimate top height
        # from the interior of the fitted disc; retain the last observation if occluded.
        interior = group[np.linalg.norm(xy - [x, y], axis=1) < .8 * r]
        if len(interior) < 3:
            continue
        candidates.append((abs(r - diameter / 2) + hint, np.array([x, y, np.median(interior[:, 2])]), r))
    if candidates:
        _, center, radius = min(candidates, key=lambda item: item[0])
        return center, radius
    return None


def docking_pose(center, normal_yaw, distance):
    """Return the pose along the specified outward normal, facing the target."""
    normal = np.array([math.cos(normal_yaw), math.sin(normal_yaw)])
    xy = np.asarray(center)[:2] + distance * normal
    return xy, math.atan2(-normal[1], -normal[0])
