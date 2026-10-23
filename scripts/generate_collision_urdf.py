#!/usr/bin/env python3
"""Build the collision-only RViz model from the robot description URDF."""
from pathlib import Path
from copy import deepcopy
import argparse
import xml.etree.ElementTree as ET


def replace_collisions(link, name, origin_xyz, shape_attrs):
    for collision in list(link.findall('collision')):
        link.remove(collision)
    collision = ET.SubElement(link, 'collision', {'name': name})
    ET.SubElement(collision, 'origin', {'xyz': origin_xyz, 'rpy': '0 0 0'})
    geometry = ET.SubElement(collision, 'geometry')
    shape, attrs = shape_attrs
    ET.SubElement(geometry, shape, attrs)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--input', default='urdf/robot.urdf')
    parser.add_argument('--output', default='urdf/robot_collision.urdf')
    args = parser.parse_args()

    tree = ET.parse(args.input)
    robot = tree.getroot()
    robot.set('name', 'robot124_collision_only')

    # Wheel geometry lives in its own link frame. The wheel-drop parent joint
    # already rotates the cylinder axis onto the axle; do not rotate it twice.
    # Use the visual's geometry and local origin as the single source of truth.
    for link_name in ('left_wheel', 'right_wheel', 'front_caster_link'):
        link = robot.find(f"link[@name='{link_name}']")
        visuals = link.findall('visual')
        if not visuals:
            raise ValueError(f'Missing wheel visual geometry: {link_name}')
        for collision in list(link.findall('collision')):
            link.remove(collision)
        for index, visual in enumerate(visuals):
            collision = ET.SubElement(link, 'collision',
                                      {'name': f'{link_name}_aligned_{index:03d}'})
            origin = visual.find('origin')
            collision.append(deepcopy(origin) if origin is not None else
                             ET.Element('origin', {'xyz': '0 0 0', 'rpy': '0 0 0'}))
            collision.append(deepcopy(visual.find('geometry')))

    # Keep one cylinder with the source body's top/radius. Its lower face
    # matches the original side silhouette at the drive-wheel centerline:
    # shell z=0.011865008165 m, tire bottom z=0.00445 m -> 7.415008 mm exposed.
    # Measured on transformed body_visual.dae at x=0, beyond y=+/-0.124 m.
    # This intentionally simplifies away lower local features and wheel bays.
    replace_collisions(robot.find("link[@name='base_link']"), 'base_envelope',
                       '0 0 0.0532825165825',
                       ('cylinder', {'radius': '0.16741978',
                                     'length': '0.082835016835'}))
    # The chassis cylinder approximates the body only. Remove the source bumper mesh
    # because it is much more detailed than requested for this visualization model.
    for collision in list(robot.find("link[@name='bumper']").findall('collision')):
        robot.find("link[@name='bumper']").remove(collision)

    # Keep the source per-link collision meshes for the pan-tilt assembly and
    # camera. Do not add the oversized cylinder used by the earlier preview.

    # RViz collision comparison must contain no visual geometry at all.
    for link in robot.findall('link'):
        for visual in list(link.findall('visual')):
            link.remove(visual)
    for gazebo in list(robot.findall('gazebo')):
        robot.remove(gazebo)

    # Give every frame in the second robot its own name. This avoids collisions in
    # TF and lets RViz use an empty TF Prefix, which is easier to diagnose than
    # applying a prefix both in robot_state_publisher and RobotModel.
    suffix = '_collision'
    for link in robot.findall('link'):
        link.set('name', link.get('name') + suffix)
    for joint in robot.findall('joint'):
        parent = joint.find('parent')
        child = joint.find('child')
        if parent is not None:
            parent.set('link', parent.get('link') + suffix)
        if child is not None:
            child.set('link', child.get('link') + suffix)

    ET.indent(tree, space='  ')
    Path(args.output).write_bytes(ET.tostring(robot, encoding='utf-8', xml_declaration=True))
    print(f'Wrote collision-only model: {args.output}')


if __name__ == '__main__':
    main()
