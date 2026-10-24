"""Local boundary interpretation from observed occupancy only; no scene inputs."""
from dataclasses import dataclass
import math
import cv2
import numpy as np


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def direction(angle):
    return np.array([math.cos(angle), math.sin(angle)])


def angle_difference(a, b):
    return math.atan2(math.sin(a-b), math.cos(a-b))


@dataclass
class Segment:
    first: np.ndarray
    second: np.ndarray

    @property
    def tangent(self):
        value = self.second-self.first
        return value/np.linalg.norm(value)

    @property
    def length(self):
        return float(np.linalg.norm(self.second-self.first))


class ObservedGrid:
    def __init__(self, grid, resolution, origin, origin_yaw=0.):
        self.grid = np.asarray(grid, dtype=np.int16)
        self.resolution = resolution
        self.origin = np.array(origin, dtype=float)
        c, s = math.cos(origin_yaw), math.sin(origin_yaw)
        self.rotation = np.array([[c, -s], [s, c]])
        self.clearance = cv2.distanceTransform(((self.grid >= 0) & (self.grid < 50)).astype(np.uint8), cv2.DIST_L2, 5)*resolution
        mask = (self.grid > 65).astype(np.uint8)*255
        lines = cv2.HoughLinesP(mask, 1, np.pi/720, max(6, round(.24/resolution)),
                               minLineLength=max(5, round(.30/resolution)),
                               maxLineGap=max(2, round(.12/resolution)))
        self.lines = []
        if lines is not None:
            for line in lines[:, 0]:
                endpoints = (line.reshape(2, 2)+.5)*resolution@self.rotation.T+self.origin
                self.lines.append(Segment(*endpoints))
        ys, xs = np.nonzero(mask)
        self.occupied = np.column_stack([xs+.5, ys+.5])*resolution@self.rotation.T+self.origin
        self.map_occupied = self.occupied.copy()
        self.map_lines = list(self.lines)

    def supplement_scan(self, points):
        """Recent measured returns can support walls cropped at map boundaries.

        This does not paint/update /map or change which goals are known free.
        """
        self.occupied = np.concatenate([self.map_occupied,points])
        self.lines = list(self.map_lines)
        if len(points)<8:
            return
        origin=points.min(axis=0)-self.resolution*2
        cells=np.floor((points-origin)/self.resolution).astype(int)
        shape=cells.max(axis=0)+3
        if shape.max()>2000:
            return
        mask=np.zeros((shape[1],shape[0]),np.uint8)
        mask[cells[:,1],cells[:,0]]=255
        lines=cv2.HoughLinesP(mask,1,np.pi/720,max(6,round(.24/self.resolution)),
            minLineLength=max(5,round(.30/self.resolution)),maxLineGap=max(2,round(.12/self.resolution)))
        if lines is not None:
            for line in lines[:,0]:
                self.lines.append(Segment(*((line.reshape(2,2)+.5)*self.resolution+origin)))

    def distance(self, points):
        points = np.atleast_2d(points)
        cells = np.floor(((points-self.origin)@self.rotation)/self.resolution).astype(int)
        good = (cells[:, 0] >= 0) & (cells[:, 1] >= 0) & (cells[:, 0] < self.grid.shape[1]) & (cells[:, 1] < self.grid.shape[0])
        values = np.zeros(len(points))
        values[good] = self.clearance[cells[good, 1], cells[good, 0]]
        return values

    def reachable_straight(self, position, target, radius):
        length = np.linalg.norm(target-position)
        count = max(3, int(length/(self.resolution*.7)))
        points = position+(target-position)*np.linspace(0, 1, count)[:, None]
        return bool(np.all(self.distance(points) >= radius))

    def boundary(self, position, heading, preferred, radius, lookahead):
        """Associate a right wall, then its observed connecting forward wall."""
        expected = direction(heading)
        right = np.array([expected[1], -expected[0]])
        candidates = []
        for line in self.lines:
            tangent = line.tangent
            if abs(np.dot(tangent, expected)) < math.cos(.18):
                continue
            f = tangent if np.dot(tangent, expected) > 0 else -tangent
            r = np.array([f[1], -f[0]])
            a = np.array([line.first@f, line.second@f])
            distance = (line.first-position)@r
            if .12 < distance < 1.4 and a.min()-.45 < position@f < a.max()+.45:
                candidates.append((distance-.04*min(line.length, 3.), line, f, r))
        if not candidates:
            raise ValueError('No observed associated right boundary')
        _, wall, f, r = min(candidates, key=lambda item: item[0])
        wall_b = float((wall.first+wall.second)@r/2)
        # Hough may split one physical wall into several finite segments.
        # Merge only collinear, overlapping/adjacent support; never bridge a large gap.
        wall_min, wall_end = sorted([wall.first@f, wall.second@f])
        for _ in range(3):
            for segment in self.lines:
                if abs(segment.tangent@f) < math.cos(.06):
                    continue
                if abs((segment.first+segment.second)@r/2-wall_b) > .08:
                    continue
                low, high = sorted([segment.first@f, segment.second@f])
                if low <= wall_end+.20 and high >= wall_min-.20:
                    wall_min, wall_end = min(wall_min,low), max(wall_end,high)
        current_a = position@f
        # Only parallel walls define corridor width. A transverse end wall
        # near the lookahead cross-section is the corner, not a narrow aisle.
        left=[]
        for segment in self.lines:
            if abs(segment.tangent@f)<math.cos(.18):
                continue
            low,high=sorted([segment.first@f,segment.second@f])
            b=float((segment.first+segment.second)@r/2)
            if low-.15<current_a+.25<high+.15 and b<wall_b-.18:
                left.append(b)
        width = wall_b-max(left) if left else None
        offset = min(preferred, width/2) if width is not None else preferred
        if offset < radius+.015:
            raise ValueError('Observed corridor has insufficient robot clearance')
        fronts = []
        for line in self.lines:
            tangent = line.tangent
            if abs(tangent@f) > math.sin(.18):
                continue
            next_f = tangent if tangent@np.array([-f[1], f[0]]) > 0 else -tangent
            normal = np.array([next_f[1], -next_f[0]])
            if normal@f < 0:
                normal = -normal
            try:
                intersection = np.linalg.solve(np.vstack([r, normal]), [wall_b, line.first@normal])
            except np.linalg.LinAlgError:
                continue
            ahead = (intersection-position)@f
            bs = np.array([line.first@r, line.second@r])
            if ahead > .15 and bs.min()-.20 <= wall_b <= bs.max()+.20:
                # Both finite wall segments must support their common junction.
                if intersection@f <= wall_end+2*radius+.04:
                    fronts.append((ahead, intersection, normal, next_f))
        front = min(fronts, key=lambda value: value[0]) if fronts else None
        result = dict(forward=f, right=r, wall=wall, offset=offset, width=width,
                      heading=math.atan2(f[1], f[0]), front=front)
        if front and front[0] <= lookahead+preferred+.20:
            _, intersection, normal, next_f = front
            options = []
            for old_offset in [offset, *np.linspace(radius+.045, preferred, 5)]:
                for new_offset in np.linspace(radius+.045, preferred, 6):
                    target = intersection-r*old_offset-normal*new_offset
                    if self.reachable_straight(position, target, radius):
                        score = abs(old_offset-offset)+.4*abs(new_offset-preferred)
                        options.append((score, target))
            if options:
                result.update(kind='corner', target=min(options, key=lambda v: v[0])[1],
                              yaw=math.atan2(next_f[1], next_f[0]))
                return result
        for advance in [lookahead, lookahead*.7, lookahead*.45]:
            if front:
                advance = min(advance, front[0]-offset)
            if advance < .18:
                continue
            for extra in [0., -.04, .04, -.08]:
                target = f*(current_a+advance)+r*(wall_b-offset+extra)
                if self.reachable_straight(position, target, radius):
                    result.update(kind='advance', target=target, yaw=result['heading'])
                    return result
        raise ValueError('No locally observed free goal; waiting for geometry')
