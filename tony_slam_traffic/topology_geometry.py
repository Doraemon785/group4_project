"""Local boundary interpretation from observed occupancy only; no scene inputs."""
from dataclasses import dataclass
import math
import cv2
import numpy as np


MIN_SEMANTIC_DISTANCE = 0.10  # metres from the measured base centre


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

    def distance_to(self, point):
        delta = self.second - self.first
        t = np.clip((point - self.first) @ delta / (delta @ delta), 0., 1.)
        return float(np.linalg.norm(point - (self.first + t * delta)))


class CenterCostmap:
    """Final axis-aligned Nav2 master grid, in map coordinates (raw uint8 costs)."""
    def __init__(self, costs, resolution, origin):
        self.costs = costs
        self.resolution = resolution
        self.origin = np.asarray(origin)

    def cells(self, points):
        return np.floor((np.atleast_2d(points) - self.origin) / self.resolution).astype(int)

    def centers(self, points):
        return self.origin + (self.cells(points) + .5) * self.resolution

    def free(self, points, *, allow_unknown=False, excluded=()):
        cells = self.cells(points)
        x, y = cells.T
        inside = (x >= 0) & (x < self.costs.shape[1]) & (y >= 0) & (y < self.costs.shape[0])
        free = np.zeros(len(cells), dtype=bool)
        costs = self.costs[y[inside], x[inside]]
        free[inside] = (costs < 253) | (allow_unknown & (costs == 255))
        if len(excluded):
            for cell in self.cells(excluded):
                free &= np.any(cells != cell, axis=1)
        return free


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

    def mapped_outer_corners(self, start, learned, inset):
        """Match the four left turns of the field route to measured outer walls in /map."""
        lines = sorted(self.map_lines, key=lambda wall: -wall.length)[:16]
        if len(lines) < 4:
            return None
        # Fourfold orientation represents both directions of both wall families.
        angles = np.array([math.atan2(*line.tangent[::-1]) for line in lines])
        weights = np.square([line.length for line in lines])
        mean = np.average(np.exp(4j * angles), weights=weights)
        if abs(mean) < .8:
            return None
        alpha = np.angle(mean)/4
        alpha += round((start[2]-alpha)/(math.pi/2)) * math.pi/2
        axes = np.column_stack([direction(alpha), direction(alpha+math.pi/2)])
        observed = self.map_occupied @ axes
        anchors = np.asarray([node['pose'][:2] for node in learned[:2]]).reshape(-1, 2) @ axes
        origin = np.asarray(start[:2]) @ axes
        bounds = []
        for axis in (0, 1):
            offsets = sorted((float((line.first+line.second) @ axes[:,axis]/2), line.length)
                             for line in lines if abs(line.tangent @ axes[:,1-axis]) > math.cos(.18))
            groups = []
            for offset, length in offsets:
                if not groups or offset-groups[-1][0][0] > max(4*self.resolution, .12):
                    groups.append([])
                groups[-1].append((offset, length))
            groups.sort(key=lambda group: -max(length for _, length in group))
            if len(groups) < 2:
                return None
            bounds.append(sorted(np.average(np.array(g)[:,0], weights=np.array(g)[:,1])
                                 for g in groups[:2]))
        (lo, hi), (bottom, top) = bounds
        if min(hi-lo, top-bottom) <= 4*inset:
            return None
        # Every fitted side needs occupied support distributed along its length.
        for axis, (a, b) in enumerate(bounds):
            low, high = bounds[1-axis]
            for edge in (a, b):
                along = observed[np.abs(observed[:,axis]-edge) <= max(.10, 3*self.resolution), 1-axis]
                coverage, _ = np.histogram(along, bins=12, range=(low, high))
                if np.count_nonzero(coverage) < 8:
                    return None
        points = np.array([[hi-inset,bottom+inset], [hi-inset,top-inset],
                           [lo+inset,top-inset], [lo+inset,bottom+inset]])
        if (not lo <= origin[0] <= hi or abs(origin[1]-bottom) > 3*inset or
                np.any(np.linalg.norm(anchors-points[:len(anchors)], axis=1) > 3*inset)):
            return None
        return points @ axes.T, [alpha+(i+1)*math.pi/2 for i in range(4)]

    def reachable_straight(self, position, target, radius):
        length = np.linalg.norm(target-position)
        count = max(3, int(length/(self.resolution*.7)))
        points = position+(target-position)*np.linspace(0, 1, count)[:, None]
        return bool(np.all(self.distance(points) >= radius))

    def nearest_right_wall(self, position, heading):
        """Trust the closest measured hit on the start pose's right half-plane."""
        expected = direction(heading)
        right = np.array([expected[1], -expected[0]])
        delta = self.occupied - position
        hits = self.occupied[(delta @ right > 0) & np.isfinite(delta).all(axis=1)]
        if not len(hits):
            raise ValueError('等待起点右侧的障碍物回波')
        anchor = hits[np.argmin(np.linalg.norm(hits - position, axis=1))]
        support = [(line.distance_to(anchor), -line.length, line) for line in self.lines]
        attached = [candidate for candidate in support if candidate[0] <= math.sqrt(2)*self.resolution]
        if attached:
            # A fit can describe the chosen obstacle, but cannot replace it with a farther one.
            wall = min(attached, key=lambda x: x[:2])[2]
            tangent = wall.tangent
        else:
            # Short obstacles still count. Estimate direction from nearby returns
            # when possible; a lone hit uses the starting heading.
            nearby = hits[np.linalg.norm(hits - anchor, axis=1) <= 3*self.resolution]
            tangent = expected
            if len(nearby) > 1:
                _, singular, axes = np.linalg.svd(nearby - nearby.mean(axis=0), full_matrices=False)
                if singular[0] > 0:
                    tangent = axes[0]
            projection = (nearby - anchor) @ tangent
            lo, hi = projection.min(), projection.max()
            if hi - lo < self.resolution:
                lo, hi = -.5*self.resolution, .5*self.resolution
            wall = Segment(anchor + lo*tangent, anchor + hi*tangent)
        if np.array([tangent[1], -tangent[0]]) @ (anchor - position) < 0:
            tangent = -tangent
        return wall, math.atan2(tangent[1], tangent[0])

    def advance_destination(self, position, f, r, wall_b, offset, radius, low, high, costmap, eligible):
        forward_goal = min(position @ f + max(2*radius, offset), high)
        nominal = f*forward_goal + r*(wall_b-offset)
        if low < nominal @ f <= high and eligible(nominal)[0]:
            return nominal
        if costmap is None:
            return None
        rows, cols = np.nonzero(costmap.costs < 253)
        cells = np.column_stack([cols+.5, rows+.5])*costmap.resolution + costmap.origin
        a, b = cells @ f, cells @ r
        along = (a > low) & (a <= high) & (b <= wall_b-radius)
        cells = cells[along]
        if not len(cells):
            return None
        order = np.argsort(np.sum((cells - nominal)**2, axis=1))
        for begin in range(0, len(order), 64):
            chunk = cells[order[begin:begin+64]]
            valid = eligible(chunk)
            if valid.any():
                return chunk[valid][0]
        return None

    def boundary(self, position, heading, preferred, radius, center_costmap=None, *, goal_radius=None,
                 excluded=(), initial_wall=None):
        """Associate a right wall, then its observed connecting forward wall."""
        envelope = radius if goal_radius is None else goal_radius
        def eligible(targets):
            if center_costmap is None:
                return np.ones(len(np.atleast_2d(targets)), dtype=bool)
            return center_costmap.free(targets, allow_unknown=len(excluded) == 0, excluded=excluded)

        expected = direction(heading)
        right = np.array([expected[1], -expected[0]])
        if initial_wall is not None:
            wall, wall_heading = initial_wall
            f = direction(wall_heading)
            r = np.array([f[1], -f[0]])
        else:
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
        preferred = max(preferred, radius + .015)
        offset = min(preferred, width/2) if width is not None else preferred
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
        if front:
            _, intersection, normal, next_f = front
            target = intersection-r*offset-normal*preferred
            # Alternatives remain on the approach side of the same observed junction.
            for candidate in (target, target-f*self.resolution, target-r*self.resolution,
                              target-(f+r)*self.resolution):
                if eligible(candidate)[0]:
                    result.update(kind='corner', target=candidate, yaw=math.atan2(next_f[1], next_f[0]))
                    return result

        # Wall direction guides progress even when observations end mid-corridor.
        high = current_a + front[0] - preferred if front else math.inf
        def eligible_advance(points):
            distance = np.linalg.norm(np.atleast_2d(points) - position, axis=1)
            return eligible(points) & (distance > MIN_SEMANTIC_DISTANCE)

        target = self.advance_destination(position, f, r, wall_b, offset, envelope,
                                          current_a, high, center_costmap, eligible_advance)
        if target is not None:
            result.update(kind='advance', target=target, yaw=result['heading'])
            return result
        raise ValueError('Waiting for an eligible destination on the next topological edge')
