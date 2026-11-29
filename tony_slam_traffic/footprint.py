"""Conservative XY projection of the frozen simulation's actual URDF collisions."""
from pathlib import Path
import math
import struct
import xml.etree.ElementTree as ET
import cv2
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation


def origin(element):
    result = np.eye(4)
    if element is not None:
        result[:3, :3] = Rotation.from_euler('xyz', [float(v) for v in element.get('rpy', '0 0 0').split()]).as_matrix()
        result[:3, 3] = [float(v) for v in element.get('xyz', '0 0 0').split()]
    return result


def projected_footprint(share):
    """Joint zeros match gazebo_course's frozen arm. Fail on unsupported assets."""
    share = Path(share)
    robot = ET.parse(share/'urdf/robot.urdf').getroot()
    transforms = {'base_link': np.eye(4)}
    remaining = list(robot.findall('joint'))
    while remaining:
        pending = []
        for joint in remaining:
            parent = joint.find('parent').get('link')
            if parent not in transforms:
                pending.append(joint)
            else:
                transforms[joint.find('child').get('link')] = transforms[parent] @ origin(joint.find('origin'))
        if len(pending) == len(remaining):
            raise ValueError('Disconnected collision URDF')
        remaining = pending
    clouds = []
    for link in robot.findall('link'):
        for collision in link.findall('collision'):
            shape = list(collision.find('geometry'))[0]
            if shape.tag == 'mesh':
                path = share / shape.get('filename').removeprefix('package://tony_slam/')
                data = path.read_bytes()
                count = struct.unpack_from('<I', data, 80)[0]
                if len(data) == 84+50*count:
                    triangles = np.frombuffer(data, dtype=np.dtype([('normal', '<f4', 3),
                        ('vertices', '<f4', (3, 3)), ('attribute', '<u2')]), offset=84)
                    points = triangles['vertices'].reshape(-1, 3).astype(float)
                else:
                    points = np.array([[float(v) for v in row.split()[1:]]
                        for row in data.decode().splitlines() if row.strip().startswith('vertex ')])
                points *= np.array([float(v) for v in shape.get('scale', '1 1 1').split()])
            elif shape.tag == 'box':
                points = np.array(np.meshgrid(*[[-1, 1]]*3)).reshape(3, -1).T
                points = points*np.array([float(v) for v in shape.get('size').split()])/2
            elif shape.tag in ('cylinder', 'sphere'):
                # Circumscribed ring, so approximation never cuts inside the solid.
                a = np.arange(64)*2*np.pi/64
                radius = float(shape.get('radius'))/np.cos(np.pi/64)
                h = float(shape.get('length'))/2 if shape.tag == 'cylinder' else radius
                points = np.array([[radius*np.cos(t), radius*np.sin(t), z] for t in a for z in [-h, h]])
            else:
                raise ValueError('Unsupported collision shape: '+shape.tag)
            transform = transforms[link.get('name')] @ origin(collision.find('origin'))
            clouds.append((points @ transform[:3, :3].T + transform[:3, 3])[:, :2])
    # The visual bumper extends to .1775m, beyond the simplified collision body.
    a = np.arange(64)*2*np.pi/64
    clouds.append(.1775/np.cos(np.pi/64)*np.column_stack([np.cos(a), np.sin(a)]))
    points = np.concatenate(clouds)
    return points[ConvexHull(points).vertices]


def padded_radius(vertices, padding):
    """Outer radius about base_link, including Nav2's per-axis footprint padding."""
    padded = vertices + np.sign(vertices) * padding
    return float(np.linalg.norm(padded, axis=1).max())


def swept_free(grid, polygon, position, angle, laser_points, turn=0., travel=0., padding=.015,
               recovery_contacts=None):
    """Known-free filled polygon sweep plus current, unfiltered laser obstacles."""
    count = max(2, int(abs(turn)/.035)+1, int(abs(travel)/.02)+1)
    for fraction in np.linspace(0, 1, count):
        a = angle+fraction*turn
        rotation = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        p = position+fraction*travel*np.array([np.cos(angle), np.sin(angle)])
        vertices = polygon @ rotation.T+p
        cells = np.floor((vertices-grid.origin) @ grid.rotation/grid.resolution).astype(np.int32)
        lo, hi = cells.min(axis=0)-1, cells.max(axis=0)+2
        if np.any(lo < 0) or hi[0] > grid.grid.shape[1] or hi[1] > grid.grid.shape[0]:
            return False
        mask = np.zeros((hi[1]-lo[1], hi[0]-lo[0]), np.uint8)
        cv2.fillPoly(mask, [cells-lo], 1)
        blocked = (grid.clearance[lo[1]:hi[1], lo[0]:hi[0]] < padding) & (mask != 0)
        if recovery_contacts is None:
            if blocked.any():
                return False
        else:
            # During escape an existing overlap may shrink. Reject new cells,
            # re-entry, and motion that pushes the outline deeper into a cell.
            ys, xs = np.nonzero(blocked)
            contacts = {}
            contour = vertices.astype(np.float32)
            for x, y in zip(xs + lo[0], ys + lo[1]):
                center = ((np.array([x, y]) + .5) * grid.resolution) @ grid.rotation.T + grid.origin
                contacts[x, y] = cv2.pointPolygonTest(contour, tuple(center), True)
            previous = recovery_contacts.get('previous')
            if previous is not None and any(
                    cell not in previous or depth > previous[cell] + 1e-6
                    for cell, depth in contacts.items()):
                return False
            recovery_contacts['previous'] = contacts
        if len(laser_points):
            # Convex CCW half-plane test, expanded by padding.
            edge = np.roll(vertices, -1, axis=0)-vertices
            relative = laser_points[:, None, :]-vertices
            cross = edge[None, :, 0]*relative[:, :, 1]-edge[None, :, 1]*relative[:, :, 0]
            if np.any(np.all(cross >= -padding*np.linalg.norm(edge, axis=1), axis=1)):
                return False
    return True

def outline_path_free(grid, polygon, position, yaw, target, final_yaw):
    """Check the oriented footprint during entry turn, translation and exit turn."""
    delta = np.asarray(target) - position
    distance = np.linalg.norm(delta)
    bearing = math.atan2(delta[1], delta[0]) if distance > 1e-9 else yaw
    def turn(start, end):
        return math.atan2(math.sin(end-start), math.cos(end-start))
    return (swept_free(grid, polygon, position, yaw, (), turn=turn(yaw, bearing))
            and swept_free(grid, polygon, position, bearing, (), travel=distance)
            and swept_free(grid, polygon, target, bearing, (), turn=turn(bearing, final_yaw)))
