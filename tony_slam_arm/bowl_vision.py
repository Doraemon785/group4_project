"""Recognize the inverted light-coloured course bowl in aligned RGB-D."""
from dataclasses import dataclass
from functools import lru_cache
import json
import math

import cv2
import numpy as np


# Silhouette of the real bowl, seen from the front at a shallow angle.
_PROFILE = np.array([[.45, .08], [.65, .08], [.78, .18], [.87, .36],
                     [.96, .65], [.97, .83], [.87, .91], [.65, .95],
                     [.32, .95], [.11, .90], [.03, .82], [.05, .64],
                     [.14, .37], [.25, .18]])


@dataclass
class BowlView:
    center: np.ndarray
    radius: float
    outline: np.ndarray
    pixel: tuple


@lru_cache(maxsize=64)
def _template(width, height):
    outline = np.rint(_PROFILE * [width - 1, height - 1]).astype(np.int32)
    body = cv2.fillConvexPoly(np.zeros((height, width), np.uint8), outline, 1).astype(bool)
    outside = np.zeros_like(body)
    outside[height*2//5:, :width//5] = True
    outside[height*2//5:, -width//5:] = True
    outside[-2:] = True
    outside &= ~body
    weights = (body / body.sum() - .55 * outside / outside.sum()).astype(np.float32)
    return weights, body, outline


def _ground(depth, camera, k, *, foreground=False):
    """Estimate the floor in the actual image, including small pitch/roll offsets."""
    v, u = np.mgrid[0:depth.shape[0]:6, 0:depth.shape[1]:6]
    z = depth[v, u]
    valid = np.isfinite(z) & (z > .20) & (z < 3.2)
    p = _points(u[valid], v[valid], z[valid], camera, k)
    x, y, z = p.T
    keep = (x > .20) & (x < 2.8) & (abs(y) < 1.4) & (abs(z) < .12)
    design = np.column_stack((x, y, np.ones(len(x))))
    if foreground:
        # At a shallow pickup angle the bottom of a wall also lies within
        # 12 cm of nominal ground. Seed from the lower part of this frame,
        # then admit matching floor points anywhere, including near the bowl.
        near = keep & (v[valid] >= .70 * depth.shape[0])
        if np.count_nonzero(near) >= 50 and np.ptp(x[near]) >= .10 and np.ptp(y[near]) >= .10:
            seed, _, rank, _ = np.linalg.lstsq(design[near], z[near], rcond=None)
            if rank == 3 and np.linalg.norm(seed[:2]) <= .10:
                keep &= abs(z - (x*seed[0] + y*seed[1] + seed[2])) < .024
    for error in (.024, .015, .012):
        if np.count_nonzero(keep) < 50:
            return None
        a, _, rank, _ = np.linalg.lstsq(design[keep], z[keep], rcond=None)
        if rank < 3 or np.linalg.norm(a[:2]) > .10:
            return None
        keep &= abs(z - (x*a[0] + y*a[1] + a[2])) < error
    return a if np.count_nonzero(keep) >= 50 else None


def _points(u, v, depth, camera, k):
    rays = np.column_stack(((u-k[0, 2])/k[0, 0], (v-k[1, 2])/k[1, 1], np.ones_like(depth)))
    return (rays * depth[:, None]) @ camera[:3, :3].T + camera[:3, 3]


def detect_bowl(bgr, depth, k, camera, *, diameter, height):
    """Match shape and colour, then verify metric size and nearby measured floor."""
    ground = _ground(depth, camera, k, foreground=True)
    if ground is None:
        return None
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    grey = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    beige = cv2.inRange(hsv, (9, 16, 99), (34, 85, 235)).astype(np.float32) / 255
    # Propose at half resolution, but validate and draw in the original raster.
    # MatchTemplate runs on colour evidence, not a stored photograph.
    search = cv2.resize(beige, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
    best = None
    for size in (33, 40, 46, 55, 66, 80, 94, 112, 134, 161, 190, 224):
        w = round(size * bgr.shape[1] / 640)
        if w < 18 or w >= bgr.shape[1]:
            continue
        for aspect in (.42, .55):
            h = round(w * aspect)
            if h >= bgr.shape[0]:
                continue
            sw, sh = round(w/2), round(h/2)
            weights = _template(sw, sh)[0]
            _, shape, outline = _template(w, h)
            scores = cv2.matchTemplate(search, weights, cv2.TM_CCORR)
            for _ in range(3):
                _, score, _, (x, y) = cv2.minMaxLoc(scores)
                if score < .64:
                    break
                scores[max(0, y-sh//3):y+sh//3+1, max(0, x-sw//2):x+sw//2+1] = -1.
                x, y = 2*x, 2*y
                bottom = y+h+max(5, w//5)
                if bottom >= depth.shape[0] or x+w > depth.shape[1]:
                    continue
                foot = grey[y+round(.72*h):bottom, x+w//8:x+7*w//8]
                dark_rows = np.count_nonzero(((foot < 103).mean(axis=1)) > .22)
                # A short dark strip followed by the light floor is typical of
                # the bowl and its tape. A continuous dark wall base is not.
                if not 1 <= dark_rows <= math.ceil(.36*h) or np.median(foot[-2:]) < 145:
                    continue
                roi = depth[y:y+h, x:x+w]
                v, u = np.nonzero(shape & np.isfinite(roi) & (roi > .20))
                if len(u) < 12:
                    continue
                d = roi[v, u]
                measured = float(np.median(d))
                size_error = abs(w * measured / k[0, 0] - diameter)
                if size_error > .30 * diameter:
                    continue
                p = _points(u+x, v+y, d, camera, k)
                above = p[:, 2] - p[:, :2] @ ground[:2] - ground[2]
                low, top = np.quantile(above, [.30, .80])
                if not .30*height < top < 1.34*height or low > .68*height:
                    continue
                floor = depth[y+h+2:bottom, x+w//5:x+4*w//5]
                fv, fu = np.nonzero(np.isfinite(floor) & (floor > .20))
                if len(fu) < .35 * floor.size:
                    continue
                p = _points(fu+x+w//5, fv+y+h+2, floor[fv, fu], camera, k)
                if np.count_nonzero(abs(p[:, 2] - p[:, :2] @ ground[:2] - ground[2]) < .015) < .35*floor.size:
                    continue
                uv = (x+w//2, y+round(.35*h))
                # Use depth from the fitted bowl pixels, not the depth behind
                # its silhouette. At grazing angle the centre pixel can be invalid.
                center = _points(np.array([uv[0]]), np.array([uv[1]]),
                                 np.array([measured]), camera, k)[0]
                view = center[:2] - camera[:2, 3]
                # A shallow view samples mostly the near face of the frustum.
                # Shift by its effective radius, so the target is the bowl's
                # axis instead of the front edge. Taper the shift for high views.
                center[:2] += .30 * diameter * view / np.linalg.norm(center-camera[:3, 3])
                if center[0] <= .22 or np.linalg.norm(center[:2]) > 2.35:
                    continue
                center[2] = center[:2] @ ground[:2] + ground[2] + height
                score -= .35 * size_error / diameter
                if best is None or score > best[0]:
                    best = (score, BowlView(center, diameter/2, outline+[x, y], uv))
    return best[1] if best else None


class UprightBowlModel:
    """Learned open-rim appearance with an aligned-depth and floor-plane check."""

    def __init__(self, path):
        model = json.loads(path.read_text())
        self.template = np.asarray(model['template'], dtype=np.uint8)
        self.hsv_low, self.hsv_high = tuple(model['hsv_low']), tuple(model['hsv_high'])
        self.aspect, self.rim_fraction = model['aspect'], model['rim_fraction']

    @lru_cache(maxsize=100)
    def scaled(self, w, h):
        return cv2.resize(self.template, (w, h), interpolation=cv2.INTER_LINEAR)

    def detect(self, bgr, depth, k, camera, *, diameter, height):
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        search = cv2.resize(gray, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
        candidates, shapes = [], set()
        for scale in (36, 43, 50, 59, 68, 78, 90, 105, 123, 144, 170, 200, 232, 270, 303):
            w = round(scale * gray.shape[1] / 1280)
            if not 10 <= w < search.shape[1]:
                continue
            for aspect in (.85 * self.aspect, self.aspect, 1.20 * self.aspect):
                h = round(w * aspect)
                if not 5 <= h < search.shape[0] or (w, h) in shapes:
                    continue
                shapes.add((w, h))
                scores = cv2.matchTemplate(search, self.scaled(w, h), cv2.TM_CCOEFF_NORMED)
                for _ in range(3):
                    _, score, _, (x, y) = cv2.minMaxLoc(scores)
                    if score < .68:
                        break
                    candidates.append((score, 2*x, 2*y, 2*w, 2*h))
                    scores[max(0, y-h//2):y+h//2+1, max(0, x-w//2):x+w//2+1] = -1.
        if not candidates:
            return None
        ground = _ground(depth, camera, k)
        if ground is None:
            return None
        origin = camera[:3, 3]
        for _, x, y, w, h in sorted(candidates, reverse=True):
            rim_start, rim_end = y+round(.13*h), y+round(.38*h)
            rim = cv2.cvtColor(bgr[rim_start:rim_end, x+w//8:x+7*w//8], cv2.COLOR_BGR2HSV)
            if (cv2.inRange(rim, self.hsv_low, self.hsv_high) != 0).mean() < .58:
                continue  # An open, wide rim must actually be in the upper band.
            u0, u1, v0, v1 = x+w//4, x+3*w//4, y+h//4, y+3*h//4
            roi = depth[v0:v1, u0:u1]
            hsv = cv2.cvtColor(bgr[v0:v1, u0:u1], cv2.COLOR_BGR2HSV)
            beige = cv2.inRange(hsv, self.hsv_low, self.hsv_high) != 0
            valid = beige & np.isfinite(roi) & (roi > .20) & (roi < 2.65)
            if valid.sum() < max(12, .35 * roi.size):
                continue
            v, u = np.nonzero(valid)
            distances = roi[v, u]
            median = float(np.median(distances))
            # Use the whole rim diameter to reject tape, wall seams and cropped rims.
            if abs(w*median/k[0, 0] - diameter) > .24*diameter:
                continue
            points = _points(u+u0, v+v0, distances, camera, k)
            above = points[:, 2] - points[:, :2] @ ground[:2] - ground[2]
            solid = (above > .20*height) & (above < 1.30*height) & (abs(distances-median) < .08)
            if solid.mean() < .60:
                continue
            uv = (x+w//2, y+round(self.rim_fraction*h))
            ray = camera[:3, :3] @ [(uv[0]-k[0, 2])/k[0, 0], (uv[1]-k[1, 2])/k[1, 1], 1.]
            # Ray through the mouth centre, intersected at rim height above local
            # floor. This avoids steering toward the nearest visible front wall.
            divisor = ray[2] - ground[:2] @ ray[:2]
            if divisor >= -.035:
                continue
            rim_depth = (height + ground[2] + ground[:2] @ origin[:2] - origin[2]) / divisor
            if abs(rim_depth-median) > .11 or not .22 < rim_depth < 2.35:
                continue
            center = origin + rim_depth * ray
            outline = np.rint(_PROFILE * [w-1, 1-h] + [0, h-1]).astype(np.int32)
            return BowlView(center, diameter/2, outline+[x, y], uv)
        return None


def draw_bowl(bgr, bowl):
    if bowl is None:
        return bgr
    view = bgr.copy()
    colour = (30, 235, 40)
    cv2.polylines(view, [bowl.outline.astype(np.int32)], True, colour, 2, cv2.LINE_AA)
    cv2.drawMarker(view, bowl.pixel, (0, 215, 255), cv2.MARKER_CROSS, 16, 2)
    label = f'BOWL {math.hypot(*bowl.center[:2]):.2f} m'
    cv2.putText(view, label, (max(0, bowl.pixel[0]-38), max(18, int(bowl.outline[:, 1].min())-6)),
                cv2.FONT_HERSHEY_SIMPLEX, .50, colour, 1, cv2.LINE_AA)
    return view
