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
# 36h11 has minimum code distance 11. Allow three bit errors on the
# rectified patch, and require the dictionary to confirm the fitted template.
_PATCH_FAMILY.maxCorrectionBits = 3
_PATCH_PARAMS = cv2.aruco.DetectorParameters_create()
_PATCH_PARAMS.errorCorrectionRate = 1.


@lru_cache(maxsize=4)
def _tag_rotations(marker_id):
    patch = np.full((_PATCH_SIZE, _PATCH_SIZE), 255, np.uint8)
    patch[16:96, 16:96] = cv2.aruco.drawMarker(TAG_FAMILY, marker_id, 80)
    return [np.ascontiguousarray(np.rot90(patch, k)) for k in range(4)]


@lru_cache(maxsize=1)
def _family_patterns():
    # Compare all canonical data-cell patterns at cell resolution. Only the
    # best hypotheses need the expensive full-resolution ECC refinement.
    patterns = []
    for tag_id in range(len(TAG_FAMILY.bytesList)):
        bits = cv2.aruco.drawMarker(TAG_FAMILY, tag_id, 8)[1:-1, 1:-1]
        patterns.extend(np.rot90(bits, k).flatten() for k in range(4))
    patterns = np.asarray(patterns, dtype=np.float32)
    patterns -= patterns.mean(axis=1, keepdims=True)
    return patterns / np.linalg.norm(patterns, axis=1, keepdims=True)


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


def _white_face_warps(gray):
    # Dark ink on the light physical top plate, including under uneven lighting.
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (19, 19))
    contrast = cv2.morphologyEx(gray, cv2.MORPH_BLACKHAT, kernel)
    for threshold in (12, 22, 32, 42):
        mask = np.uint8(contrast > threshold) * 255
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            _, _, width, height = cv2.boundingRect(contour)
            if not (9 <= width <= 120 and height >= 4 and 1.3 <= width / height <= 8):
                continue
            hull = cv2.convexHull(contour)
            quad = cv2.approxPolyDP(hull, .03 * cv2.arcLength(hull, True), True)
            if len(quad) != 4 or cv2.contourArea(quad) < 22:
                continue
            quad = quad.reshape(4, 2).astype(np.float32)
            for scale in (1., 1.10):
                corners = quad.mean(axis=0) + scale * (quad - quad.mean(axis=0))
                warp = cv2.getPerspectiveTransform(corners, _FACE)
                yield warp, cv2.warpPerspective(gray, warp, (_PATCH_SIZE, _PATCH_SIZE))


def _decode_oblique_face(bgr, gray, white_plate=False):
    hypotheses = []
    warps = _white_face_warps(gray) if white_plate else _face_warps(bgr, gray)
    for warp, patch in warps:
        cells = cv2.resize(patch[26:86, 26:86], (6, 6), interpolation=cv2.INTER_AREA)
        values = cells.astype(np.float32).ravel()
        values -= values.mean()
        values /= max(1., np.linalg.norm(values))
        scores = np.einsum('ij,j->i', _family_patterns(), values)
        index = int(np.argmax(scores))
        tag_id, rotation = divmod(index, 4)
        hypotheses.append((scores[index], tag_id, rotation, warp, patch))
    for _, marker_id, rotation, warp, patch in sorted(hypotheses, key=lambda item: -item[0])[:2]:
        refs = _tag_rotations(marker_id)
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


def detect_pickup_tag(gray, parameters, *, bgr=None, white_plate=False):
    detection = cv2.aruco.detectMarkers(gray, TAG_FAMILY, parameters=parameters)
    if detection[1] is not None:
        return detection
    # Near-horizontal views compress the top of the tag to a few pixel rows.
    # A second decode at twice the raster size recovers some of these candidates.
    for interpolation in (cv2.INTER_LINEAR, cv2.INTER_NEAREST):
        enlarged = cv2.resize(gray, None, fx=2, fy=2, interpolation=interpolation)
        corners, ids, _ = cv2.aruco.detectMarkers(enlarged, TAG_FAMILY, parameters=parameters)
        if ids is not None:
            return [(quad + .5) / 2 - .5 for quad in corners], ids, []
    if bgr is not None:
        recovered = _decode_oblique_face(bgr, gray, white_plate)
        if recovered is not None:
            return recovered
    return detection


def depth_tag_pose(quad, depth, intrinsics, distortion, optical_to_base):
    """Back-project the diagonal intersection using aligned optical-axis depth."""
    xy = cv2.undistortPoints(quad, intrinsics, distortion).reshape(4, 2)
    rays = np.column_stack((xy, np.ones(4)))
    center = np.cross(np.cross(rays[0], rays[2]), np.cross(rays[1], rays[3]))
    if abs(center[2]) < 1e-12:
        return None
    center /= center[2]
    pixel, _ = cv2.projectPoints(center, np.zeros(3), np.zeros(3), intrinsics, distortion)
    u, v = np.rint(pixel.ravel()).astype(int)
    if not (0 <= u < depth.shape[1] and 0 <= v < depth.shape[0]):
        return None
    roi = depth[max(0, v-1):v+2, max(0, u-1):u+2]
    valid = roi[np.isfinite(roi) & (roi > 0)]
    if not len(valid):
        return None
    origin = optical_to_base[:3, 3]
    rotation = optical_to_base[:3, :3]
    position = origin + rotation @ (center * np.median(valid))
    # Recover yaw on the horizontal tag plane through the measured center.
    rays = rays @ rotation.T
    if np.any(abs(rays[:, 2]) < 1e-9):
        return None
    scales = (position[2] - origin[2]) / rays[:, 2]
    if np.any(scales <= 0):
        return None
    points = origin + rays * scales[:, None]
    dx = points[1] + points[2] - points[0] - points[3]
    dy = points[0] + points[1] - points[2] - points[3]
    yaw = math.atan2(dx[1] - dy[0], dx[0] + dy[1])
    c, s = math.cos(yaw), math.sin(yaw)
    return position, np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def marker_pose(gray, intrinsics, distortion, side, optical_to_base, *,
                detections=None, depth=None):
    """Detect the AprilTag and return its center and +X axis in base_link."""
    quads, ids, _ = (cv2.aruco.detectMarkers(gray, TAG_FAMILY)
                    if detections is None else detections)
    if ids is None:
        return None
    if depth is not None:
        for quad in quads:
            measured = depth_tag_pose(quad, depth, intrinsics, distortion, optical_to_base)
            if measured is not None:
                return None, *measured
        return None
    half = side / 2
    corners = np.array([[-half, half, 0], [half, half, 0],
                        [half, -half, 0], [-half, -half, 0]], dtype=float)
    best = None
    for quad in quads:
        # The decoder orders pixel corners by the marker's orientation.
        method = cv2.SOLVEPNP_ITERATIVE if detections is None else cv2.SOLVEPNP_IPPE_SQUARE
        count, vectors, translations, errors = cv2.solvePnPGeneric(
            corners, quad.reshape(4, 2), intrinsics, distortion, flags=method)
        for vector, translation, error in zip(vectors, translations, errors):
            score = float(error.item())
            if not count or not np.isfinite(score) or translation[2, 0] <= 0:
                continue
            orientation = optical_to_base[:3, :3] @ cv2.Rodrigues(vector)[0]
            position = optical_to_base[:3, :3] @ translation.ravel() + optical_to_base[:3, 3]
            if orientation[2, 2] < .85 or not .075 < position[2] < .145:
                continue
            if best is None or score < best[0]:
                best = score, position, orientation
    return best


def _floor_square_candidates(gray, intrinsics, distortion, camera, side, *, nominal_partial=False):
    """Project complete outlines and reconstruct candidates behind an occluded edge."""
    dark = cv2.inRange(gray, 0, 90)
    contours, _ = cv2.findContours(dark, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    origin = camera[:3, 3]
    for contour in contours:
        if cv2.contourArea(contour) < 20:
            continue
        hull = cv2.convexHull(contour)
        uv = cv2.approxPolyDP(hull, .025 * cv2.arcLength(hull, True), True)
        if len(uv) < (2 if nominal_partial else 3):
            continue
        rays = cv2.undistortPoints(uv.astype(float), intrinsics, distortion).reshape(-1, 2)
        directions = np.c_[rays, np.ones(len(uv))] @ camera[:3, :3].T
        if np.any(directions[:, 2] >= -.01):
            continue
        corners = origin - directions * (origin[2] / directions[:, 2:3])
        if len(corners) == 4:
            yield corners, 0.
        for start, end in zip(corners, np.roll(corners, -1, axis=0)):
            edge = end - start
            length = np.linalg.norm(edge)
            if abs(length-side) > .18*side:
                continue
            if nominal_partial:
                midpoint = (start + end) / 2
                start, end = midpoint - edge * (side / (2 * length)), midpoint + edge * (side / (2 * length))
                edge = end - start
            normal = np.array([-edge[1], edge[0], 0.])
            for offset in (normal, -normal):
                yield np.array([start, end, end+offset, start+offset]), .04


def floor_squares(gray, depth, intrinsics, distortion, camera, side, *, strict=False, side_bounds=None,
                  bowl_hint=None, bowl_edge_limit=.10):
    """Fit outlines in metres. Black tape can have invalid depth, so project its
    pixels onto the floor and require adjacent measured floor for confirmation.
    Returns (base centre, image corners) ordered by agreement with nominal size.
    """
    candidates = []
    origin = camera[:3, 3]
    tolerance = (.10 if strict else .25) * side
    minimum, maximum = side_bounds if side_bounds is not None else (side - tolerance, side + tolerance)
    partial = bowl_hint is not None
    for corners, penalty in _floor_square_candidates(gray, intrinsics, distortion, camera, side,
                                                    nominal_partial=partial):
        if strict and penalty and not partial:
            continue
        center = corners.mean(axis=0)
        if not .15 < center[0] < 2.:
            continue
        edges = np.roll(corners, -1, axis=0) - corners
        lengths = np.linalg.norm(edges, axis=1)
        if np.any((lengths < minimum) | (lengths > maximum)):
            continue
        unit = edges / lengths[:, None]
        if np.max(abs(np.sum(unit * np.roll(unit, 1, axis=0), axis=1))) > (.18 if strict else .28):
            continue
        if partial:
            delta = np.asarray(bowl_hint[:2]) - center[:2]
            # A single edge admits two mirror squares. Only keep the square
            # on the bowl side; the centre itself comes entirely from the tape.
            if np.any(abs(unit[:, :2] @ delta) > lengths / 2):
                continue
            near_edges = np.linalg.norm((corners + np.roll(corners, -1, axis=0))[:, :2] / 2
                                        - bowl_hint[:2], axis=1) <= bowl_edge_limit
            if not np.any(near_edges):
                continue
        # Sample both sides of each edge. Either the inner or the outer
        # boundary of the tape may have supplied the contour.
        along = corners[:, None, :] + np.linspace(.1, .9, 11)[None, :, None] * edges[:, None, :]
        scales = np.array([.74, .92, 1., 1.08, 1.23])
        samples = center + (along[None] - center) * scales[:, None, None, None]
        optical = (samples.reshape(-1, 3) - origin) @ camera[:3, :3]
        pixels, _ = cv2.projectPoints(optical, np.zeros(3), np.zeros(3), intrinsics, distortion)
        u, v = np.rint(pixels.reshape(5, 4, 11, 2)).astype(int).transpose(3, 0, 1, 2)
        inside = (u >= 0) & (v >= 0) & (u < gray.shape[1]) & (v < gray.shape[0])
        if not partial and not inside.all():
            continue
        u, v = np.clip(u, 0, gray.shape[1]-1), np.clip(v, 0, gray.shape[0]-1)
        levels = gray[v, u].astype(float)
        stripe = levels[1:4].min(axis=0)
        contrast = (levels[-1] - stripe > 20) & (levels[0] - stripe > 15) & (stripe < 90)
        contrast &= inside.all(axis=0)
        # The bowl can hide one edge. Require three tape-like sides, even if
        # some are only partially visible.
        coverage = contrast.mean(axis=1)
        supported = coverage >= .25
        if partial:
            supported &= near_edges
            # For a reconstructed square, its generating edge must be visible
            # and in range, rather than a different edge of the hypothesis.
            if not supported.any() or (penalty and not supported[0]):
                continue
        elif np.count_nonzero(supported) < 3 or (not strict and contrast.mean() < .35):
            continue
        measured = depth[v[-1], u[-1]]
        floor_depth = optical[:, 2].reshape(5, 4, 11)[-1]
        floor_z = origin[2] * (1. - measured / floor_depth)
        valid_floor = (measured > 0) & (abs(floor_z) < .025) & inside[-1]
        if partial:
            valid_floor &= supported[:, None]
        if np.count_nonzero(valid_floor) < 8:
            continue
        score = penalty + abs(lengths-side).mean() / side + .2 * (1.-contrast.mean())
        if partial:
            score += np.linalg.norm(delta) / side - np.count_nonzero(supported)
        vertices = (corners-origin) @ camera[:3, :3]
        quad, _ = cv2.projectPoints(vertices, np.zeros(3), np.zeros(3), intrinsics, distortion)
        candidates.append((score, center, np.rint(quad.reshape(4, 2)).astype(np.int32)))
    result = []
    for _, center, uv in sorted(candidates, key=lambda item: item[0]):
        if all(np.linalg.norm(center-other) > side/2 for other, _ in result):
            result.append((center, uv))
    return result


def place_target_from_square(points, square, diameter, height):
    """Square centre in odom XY, measured upper bowl surface in odom Z."""
    xy = np.asarray(square[:2])
    radius = diameter / 2
    distance = np.linalg.norm(points[:, :2] - xy, axis=1)
    z = points[:, 2]
    floor = z[(distance > 1.3*radius) & (distance < 2*radius) & np.isfinite(z)]
    if len(floor) < 12:
        return None
    floor_z = np.median(floor)
    upper = z[(distance < radius) & (z > floor_z + height*.5) &
              (z < floor_z + height*1.5)]
    if len(upper) < 12:
        return None
    return [float(xy[0]), float(xy[1]), float(np.percentile(upper, 95))]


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
