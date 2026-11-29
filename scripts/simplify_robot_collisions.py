#!/usr/bin/env python3
"""Offline authoring: fit simple collisions from preserved source convex meshes.

Updates the single canonical URDF; Gazebo never runs this script. Source meshes
stay untouched. SciPy builds the per-link convex arm and finger hulls.
"""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull


def source_triangles(directory):
    triangles = []
    for path in sorted(directory.glob('convex_*.stl')):
        data = path.read_bytes()
        count = struct.unpack_from('<I', data, 80)[0]
        if len(data) == 84 + 50 * count:
            records = np.frombuffer(data, dtype=np.dtype([
                ('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')]), offset=84)
            triangles.append(records['vertices'].astype(float))
        else:
            vertices = [[float(v) for v in line.split()[1:]]
                        for line in data.decode().splitlines() if line.strip().startswith('vertex ')]
            triangles.append(np.array(vertices).reshape(-1, 3, 3))
    if not triangles:
        raise ValueError('No source collision meshes in ' + str(directory))
    return np.concatenate(triangles)


def slab_points(triangles, axis, lower, upper):
    """Include exact edge/plane crossings so slices have no missing boundary."""
    vertices = triangles.reshape(-1, 3)
    inside = (vertices[:, axis] >= lower) & (vertices[:, axis] <= upper)
    pieces = [vertices[inside]]
    starts = triangles[:, [0, 1, 2]].reshape(-1, 3)
    ends = triangles[:, [1, 2, 0]].reshape(-1, 3)
    for boundary in (lower, upper):
        delta = ends[:, axis] - starts[:, axis]
        crosses = ((starts[:, axis] < boundary) & (ends[:, axis] > boundary)) | (
            (ends[:, axis] < boundary) & (starts[:, axis] > boundary))
        fraction = (boundary - starts[crosses, axis]) / delta[crosses]
        pieces.append(starts[crosses] + fraction[:, None] * (ends[crosses] - starts[crosses]))
    return np.unique(np.concatenate(pieces), axis=0)


def write_hull(path, points):
    hull = ConvexHull(points)
    triangles = points[hull.simplices].copy()
    normals = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    reverse = np.sum(normals * hull.equations[:, :3], axis=1) < 0
    triangles[reverse] = triangles[reverse][:, [0, 2, 1]]
    records = np.zeros(len(triangles), dtype=np.dtype([
        ('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')]))
    records['normal'] = hull.equations[:, :3]
    records['vertices'] = triangles
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(b'tony_slam simplified convex collision'.ljust(80, b'\0') +
                     struct.pack('<I', len(records)) + records.tobytes())
    return hull


def add_collision(link, name, kind, attributes, xyz=(0., 0., 0.)):
    collision = ET.SubElement(link, 'collision', {'name': name})
    ET.SubElement(collision, 'origin', {'xyz': ' '.join(f'{v:.12g}' for v in xyz), 'rpy': '0 0 0'})
    ET.SubElement(ET.SubElement(collision, 'geometry'), kind, attributes)


def simplify(workspace):
    urdf = workspace / 'urdf/robot.urdf'
    tree = ET.parse(urdf)
    robot = tree.getroot()
    sources = workspace / 'meshes/collision_model/assets'
    output = workspace / 'meshes/collision_model/simplified'
    report = {'source': 'preserved per-link convex assets', 'collision_shapes': {}, 'hull_faces': {}}

    def reset(name):
        link = robot.find(f"link[@name='{name}']")
        for collision in list(link.findall('collision')):
            link.remove(collision)
        return link

    def triangles(name):
        return source_triangles(sources / name.replace('/', '__'))

    def mesh(link, name, points):
        path = output / (name + '.stl')
        hull = write_hull(path, points)
        add_collision(link, name, 'mesh', {
            'filename': 'package://tony_slam/' + path.relative_to(workspace).as_posix(), 'scale': '1 1 1'})
        report['hull_faces'][name] = len(hull.simplices)

    # The main tower front points along +X, toward the arm. Size it from the
    # support and pan/tilt body, excluding camera/lidar and the thin roof lip.
    support = triangles('top_fix_link')
    cut, padding = .14, .0005
    low = slab_points(support, 2, -1., cut)
    support_vertices = support.reshape(-1, 3)
    roof = support_vertices[support_vertices[:, 2] >= .449]
    roof_bottom = roof[:, 2].min()
    upper = slab_points(support, 2, cut, .44)
    for name in ('pan_tilt_base_link', 'pan_tilt_yaw_link', 'pan_tilt_pitch_link'):
        mount = next(j for j in robot.findall('joint') if j.find('child').get('link') == name)
        if mount.get('type') != 'fixed':
            raise ValueError('Cannot absorb a movable pan/tilt link into the support envelope')
        # These three source links are fixed, with translations only in the URDF.
        # Use the actual chain rather than duplicating mount offsets here.
        transforms = {'top_fix_link': np.zeros(3)}
        pending = list(robot.findall('joint'))
        while name not in transforms:
            changed = False
            for joint in pending:
                parent = joint.find('parent').get('link')
                child = joint.find('child').get('link')
                if parent in transforms and child not in transforms:
                    origin = joint.find('origin')
                    rpy = np.array([float(v) for v in origin.get('rpy', '0 0 0').split()]) if origin is not None else np.zeros(3)
                    if not np.allclose(rpy, 0.):
                        continue
                    xyz = np.array([float(v) for v in origin.get('xyz', '0 0 0').split()]) if origin is not None else np.zeros(3)
                    transforms[child] = transforms[parent] + xyz
                    changed = True
            if not changed:
                raise ValueError('Expected fixed unrotated pan/tilt chain')
        upper = np.concatenate([upper, triangles(name).reshape(-1, 3) + transforms[name]])
        reset(name)
    link = reset('top_fix_link')
    lower_radius = np.linalg.norm(low[:, :2], axis=1).max() + padding
    zmin = low[:, 2].min()
    add_collision(link, 'lower_support_envelope', 'cylinder', {
        'radius': f'{lower_radius:.12g}', 'length': f'{cut-zmin:.12g}'}, (0., 0., (zmin+cut)/2))
    lo, hi = upper.min(0)-padding, upper.max(0)+padding
    hi[0] += 0.003  # Extend only the arm-facing face of the tower.
    lo[2], hi[2] = cut, roof_bottom+padding
    add_collision(link, 'upper_support_envelope', 'box', {
        'size': ' '.join(f'{v:.12g}' for v in hi-lo)}, (lo+hi)/2)
    roof_lo, roof_hi = roof.min(0)-padding, roof.max(0)+padding
    add_collision(link, 'upper_roof_lip', 'box', {
        'size': ' '.join(f'{v:.12g}' for v in roof_hi-roof_lo)}, (roof_lo+roof_hi)/2)
    report['tower'] = {'split_z_m': cut, 'lower_radius_m': lower_radius,
                       'upper_main_bounds_m': [lo.tolist(), hi.tolist()],
                       'roof_bounds_m': [roof_lo.tolist(), roof_hi.tolist()],
                       'front_direction': '+X', 'camera_and_lidar_excluded_from_main_bounds': True}

    # The camera retains its own link and tight box. Lidar is already a cylinder.
    camera = triangles('camera_link').reshape(-1, 3)
    lo, hi = camera.min(0)-padding, camera.max(0)+padding
    add_collision(reset('camera_link'), 'camera_envelope', 'box', {
        'size': ' '.join(f'{v:.12g}' for v in hi-lo)}, (lo+hi)/2)

    # One conservative hull per main arm link, always in its own joint frame.
    for name in ('px100/base_link', 'px100/shoulder_link', 'px100/upper_arm_link', 'px100/forearm_link', 'px100/gripper_prop_link'):
        mesh(reset(name), name.replace('/', '__')+'_hull', np.unique(triangles(name).reshape(-1, 3), axis=0))

    # Split the wrist housing and finger-driving bar to avoid a large filled hull.
    # Fingers have extra longitudinal sections around the mounting step and tip.
    partitions = {
        'px100/gripper_link': (0, [-1., .035, 1.]),
        'px100/gripper_bar_link': (1, [-1., -.012, .012, 1.]),
        'px100/left_finger_link': (0, [-1., 0., .012, .018, .032, .037, 1.]),
        'px100/right_finger_link': (0, [-1., 0., .012, .018, .032, .037, 1.]),
    }
    for name, (axis, cuts) in partitions.items():
        link = reset(name)
        source = triangles(name)
        for index, (lo, hi) in enumerate(zip(cuts, cuts[1:])):
            mesh(link, name.replace('/', '__')+f'_section_{index}', slab_points(source, axis, lo, hi))

    ET.indent(tree, space='  ')
    urdf.write_bytes(ET.tostring(robot, encoding='utf-8', xml_declaration=True))
    digest = hashlib.sha256(urdf.read_bytes()).hexdigest()
    count = len(robot.findall('link/collision'))
    for name in ('model_manifest.json', 'urdf/description_manifest.json'):
        path = workspace / name
        manifest = json.loads(path.read_text())
        manifest.update(collisions=count, packaged_urdf_sha256=digest,
                        collision_geometry_note='Single canonical URDF; primitive support/sensor envelopes and per-link convex arm/finger sections. Preserved source assets are unchanged.')
        resource_key = 'resource_sha256' if name == 'model_manifest.json' else 'resources'
        for asset in sorted(output.glob('*.stl')):
            manifest[resource_key][asset.relative_to(workspace / 'meshes').as_posix()] = hashlib.sha256(asset.read_bytes()).hexdigest()
        if 'resource_count' in manifest:
            manifest['resource_count'] = len(manifest[resource_key])
        path.write_text(json.dumps(manifest, ensure_ascii=False, indent=2)+'\n')
    report['collision_shapes'] = {link.get('name'): len(link.findall('collision'))
                                  for link in robot.findall('link') if link.findall('collision')}
    report['total_shapes'] = count
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, default=Path(__file__).resolve().parents[1])
    args = parser.parse_args()
    print(json.dumps(simplify(args.workspace.resolve()), indent=2))
