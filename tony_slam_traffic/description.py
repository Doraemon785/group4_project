"""Derive a separate inspection model from the canonical robot description."""
from copy import deepcopy


def collision_preview(robot):
    """Copy collision geometry without changing the source or its real TF names."""
    preview = deepcopy(robot)
    preview.set('name', robot.get('name', 'robot') + '_collision_preview')
    for link in preview.findall('link'):
        for visual in list(link.findall('visual')):
            link.remove(visual)
        link.set('name', link.get('name') + '_collision')
    for joint in preview.findall('joint'):
        for tag in ('parent', 'child'):
            endpoint = joint.find(tag)
            endpoint.set('link', endpoint.get('link') + '_collision')
    for gazebo in list(preview.findall('gazebo')):
        preview.remove(gazebo)
    return preview
