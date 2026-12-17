"""Build an isolated Mock model without changing the navigation URDF/SRDF."""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml


ARM_JOINTS = ('waist', 'shoulder', 'elbow', 'wrist_angle')
CONTROL_JOINTS = ARM_JOINTS + ('left_finger',)


def add_field_arm_states(semantic, arm):
    """Expose the field recipe in MoveIt's named arm goals."""
    waist = ET.SubElement(semantic, 'group', name='pick_waist')
    ET.SubElement(waist, 'joint', name='waist')
    wrist = ET.SubElement(semantic, 'group', name='pick_wrist')
    ET.SubElement(wrist, 'joint', name='wrist_angle')
    for key in ('travel', 'pregrasp_seed', 'lift', 'retract'):
        state = ET.SubElement(semantic, 'group_state', group='arm', name='course_' + key)
        for joint, value in zip(ARM_JOINTS, arm[key], strict=True):
            ET.SubElement(state, 'joint', name=joint, value=str(value))


def write_arm_view_params(path, urdf, srdf, kinematics, limits):
    """Give the main course RViz the same planning geometry as move_group."""
    if path:
        params = dict(robot_description=urdf, robot_description_semantic=srdf,
                      robot_description_kinematics=kinematics, robot_description_planning=limits)
        Path(path).write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))


def mock_descriptions(urdf_text, srdf_text, initial_positions):
    robot = ET.fromstring(urdf_text)
    semantic = ET.fromstring(srdf_text)
    if robot.get('name') != semantic.get('name'):
        raise ValueError('URDF and SRDF robot names differ')
    if robot.find('ros2_control') is not None:
        raise ValueError('Mock entry requires an unactuated canonical description')
    initial = dict(initial_positions)
    initial['right_finger'] = -initial['left_finger']
    movable = set(CONTROL_JOINTS) | {'right_finger'}
    joints = {j.get('name'): j for j in robot.findall('joint')}
    if not movable <= joints.keys():
        raise ValueError('Canonical arm joint set is incomplete')
    for name in movable:
        limit = joints[name].find('limit')
        if not math.isfinite(initial[name]) or not (
                float(limit.get('lower')) <= initial[name] <= float(limit.get('upper'))):
            raise ValueError(f'Invalid initial position for {name}')
    # Only the arm and coupled fingers move in this standalone demo.
    for name, joint in joints.items():
        if name not in movable and joint.get('type') != 'fixed':
            joint.set('type', 'fixed')
            for tag in ('axis', 'limit', 'dynamics', 'mimic', 'safety_controller'):
                for child in list(joint.findall(tag)):
                    joint.remove(child)
    right = joints['right_finger']
    for child in list(right.findall('mimic')):
        right.remove(child)
    ET.SubElement(right, 'mimic', joint='left_finger', multiplier='-1', offset='0')
    control = ET.SubElement(robot, 'ros2_control', name='ArmMockSystem', type='system')
    hardware = ET.SubElement(control, 'hardware')
    ET.SubElement(hardware, 'plugin').text = 'mock_components/GenericSystem'
    for name in (*CONTROL_JOINTS, 'right_finger'):
        item = ET.SubElement(control, 'joint', name=name)
        if name == 'right_finger':
            ET.SubElement(item, 'param', name='mimic').text = 'left_finger'
            ET.SubElement(item, 'param', name='multiplier').text = '-1'
        else:
            command = ET.SubElement(item, 'command_interface', name='position')
            limit = joints[name].find('limit')
            for key in ('min', 'max'):
                ET.SubElement(command, 'param', name=key).text = limit.get(
                    'lower' if key == 'min' else 'upper')
        state = ET.SubElement(item, 'state_interface', name='position')
        ET.SubElement(state, 'param', name='initial_value').text = str(initial[name])
    # Unavailable file textures in the historical snapshot are render-only.
    for material in robot.iter('material'):
        texture = material.find('texture')
        if texture is not None and texture.get('filename', '').startswith('file://'):
            material.remove(texture)
            if material.find('color') is None:
                ET.SubElement(material, 'color', rgba='0.18 0.22 0.28 1')
    for joint in list(semantic.findall('virtual_joint')):
        semantic.remove(joint)
    ET.SubElement(semantic, 'virtual_joint', name='fixed_base', type='fixed',
                  parent_frame='world', child_link='base_link')
    for group in semantic.findall('group'):
        if group.get('name') == 'hand':
            group.clear()
            group.set('name', 'hand')
            ET.SubElement(group, 'joint', name='left_finger')
            ET.SubElement(group, 'joint', name='right_finger')
    poses = {
        'home': dict(zip(ARM_JOINTS, (0., 0., 0., 0.))),
        'ready': dict(zip(ARM_JOINTS, (0., .4, -.4, 0.))),
        'look_left': dict(zip(ARM_JOINTS, (.5, .4, -.4, 0.))),
    }
    for name, values in poses.items():
        state = ET.SubElement(semantic, 'group_state', name=name, group='arm')
        for joint, value in values.items():
            ET.SubElement(state, 'joint', name=joint, value=str(value))
    finger_limits = joints['left_finger'].find('limit')
    for name, value in [('open', float(finger_limits.get('upper'))),
                        ('half_open', initial['left_finger']),
                        ('min_closed', float(finger_limits.get('lower')))]:
        state = ET.SubElement(semantic, 'group_state', name=name, group='hand')
        ET.SubElement(state, 'joint', name='left_finger', value=str(value))
        ET.SubElement(state, 'joint', name='right_finger', value=str(-value))
    return {'robot_description': ET.tostring(robot, encoding='unicode'),
            'robot_description_semantic': ET.tostring(semantic, encoding='unicode')}
