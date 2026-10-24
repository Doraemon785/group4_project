"""Deterministic HSV/contour recognition for the specified handheld markers."""
import cv2
import numpy as np


STOP, RED, GREEN, UNCERTAIN = 1, 2, 3, 4


def detect_markers(bgr, min_area=100, min_saturation=95, min_value=65):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    red = cv2.inRange(hsv, (0, min_saturation, min_value), (12, 255, 255))
    red |= cv2.inRange(hsv, (168, min_saturation, min_value), (179, 255, 255))
    green = cv2.inRange(hsv, (38, min_saturation, min_value), (88, 255, 255))
    labels = np.zeros(bgr.shape[:2], np.uint8)
    detections = []
    kernel = np.ones((3, 3), np.uint8)
    for color, binary in [('red', red), ('green', green)]:
        binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < min_area:
                continue
            x, y, w, h = cv2.boundingRect(contour)
            perimeter = cv2.arcLength(contour, True)
            hull_area = cv2.contourArea(cv2.convexHull(contour))
            circularity = 4 * np.pi * area / max(perimeter ** 2, 1)
            solidity = area / max(hull_area, 1)
            if not (0.48 < w / max(h, 1) < 2.1 and solidity > .75):
                continue
            outer = np.zeros(labels.shape, np.uint8)
            cv2.drawContours(outer, [contour], -1, 255, cv2.FILLED)
            # Inspect the interior, excluding the white external STOP border.
            inner = cv2.erode(outer, np.ones((5, 5), np.uint8)) > 0
            white = (hsv[:, :, 1] < 65) & (hsv[:, :, 2] > 150) & inner
            white_fraction = np.count_nonzero(white) / max(np.count_nonzero(inner), 1)
            approx = cv2.approxPolyDP(contour, .025 * perimeter, True)
            # Multiple interior letter strokes distinguish STOP from a solid sphere.
            count, _, stats, _ = cv2.connectedComponentsWithStats(white.astype(np.uint8))
            strokes = sum(stats[i, cv2.CC_STAT_AREA] > max(3, area * .004)
                          for i in range(1, count))
            is_stop = (color == 'red' and 6 <= len(approx) <= 10 and
                       white_fraction > .045 and strokes >= 2)
            if is_stop:
                kind = STOP
            elif circularity > .82 and len(approx) >= 7 and solidity > .86 and .62 < w / h < 1.6:
                kind = RED if color == 'red' else GREEN
                # A polygon with significant white print is not a red ball.
                if color == 'red' and white_fraction > .045:
                    kind = UNCERTAIN
            else:
                if len(approx) < 6:
                    continue  # Colored rectangular boxes are ordinary map obstacles.
                kind = UNCERTAIN
            labels[outer > 0] = kind
            detections.append({'kind': kind, 'bbox': [x, y, w, h],
                               'area': float(area), 'circularity': float(circularity),
                               'white_fraction': float(white_fraction)})
    return labels, detections


class TrafficPolicy:
    """Independent STOP-presence lock and red-until-green latch."""
    def __init__(self, stop_clear=.5, green_confirm=.3, stale_timeout=.8):
        self.stop_clear = stop_clear
        self.green_confirm = green_confirm
        self.stale_timeout = stale_timeout
        self.stop_lock = False
        self.red_lock = False
        self.last_frame = None
        self.no_stop_since = None
        self.green_since = None
        self.last_sensor_stamp = None

    def observe(self, kinds, sensor_stamp, now, healthy=True):
        if self.last_sensor_stamp is not None and sensor_stamp <= self.last_sensor_stamp:
            return  # Duplicate/out-of-order data cannot clear a lock.
        self.last_sensor_stamp = sensor_stamp
        if not healthy:
            self.no_stop_since = self.green_since = None
            return
        if self.last_frame is None or now - self.last_frame > self.stale_timeout:
            self.no_stop_since = self.green_since = None
        self.last_frame = now
        if STOP in kinds:
            self.stop_lock = True
            self.no_stop_since = None
        else:
            if self.no_stop_since is None:
                self.no_stop_since = now
            if now - self.no_stop_since >= self.stop_clear:
                self.stop_lock = False
        if RED in kinds:
            self.red_lock = True
            self.green_since = None
        elif GREEN in kinds:
            if self.green_since is None:
                self.green_since = now
            if now - self.green_since >= self.green_confirm:
                self.red_lock = False
        else:
            self.green_since = None

    def state(self, now):
        fault = self.last_frame is None or now - self.last_frame > self.stale_timeout
        return {'stop_required': fault or self.stop_lock or self.red_lock,
                'stop_sign': self.stop_lock, 'waiting_green': self.red_lock,
                'vision_fault': fault}
