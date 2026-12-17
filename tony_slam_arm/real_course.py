"""Physical sensor and MoveIt model inputs for the complete field course."""
import xml.etree.ElementTree as ET

import yaml
from launch_ros.actions import Node

from .geometry import moving_gimbal_joints
from .description import add_field_arm_states, write_arm_view_params


CAMERA_REMAPS = [
    ('/camera/image_raw', '/course/hardware/rgb_raw'),
    ('/camera/camera_info', '/dock_camera/color/camera_info'),
    ('/camera/depth/image_raw', '/course/hardware/depth_raw'),
    ('/dock_camera/image_raw', '/course/hardware/rgb_raw'),
    ('/dock_camera/camera_info', '/dock_camera/color/camera_info'),
    ('/dock_camera/depth/image_raw', '/course/hardware/depth_raw'),
]

SIM_GIMBAL_CAMERA_REMAPS = [
    (f'/camera/{topic}', f'/dock_camera/{topic}')
    for topic in ('image_raw', 'camera_info', 'depth/image_raw')
]


def system_time(params):
    """Remove simulation time overrides inside nested ROS parameter files."""
    for key, value in params.items():
        if key == 'use_sim_time':
            params[key] = False
        elif isinstance(value, dict):
            system_time(value)


def course_descriptions(share):
    robot = ET.parse(share / 'urdf/robot.urdf').getroot()
    semantic = ET.parse(share / 'urdf/robot.srdf').getroot()
    for joint in semantic.findall('virtual_joint'):
        semantic.remove(joint)
    for name in ('left_wheel_joint', 'right_wheel_joint'):
        # Create 3 supplies chassis odometry and TF, but no wheel JointState.
        joint = robot.find(f"joint[@name='{name}']")
        joint.set('type', 'fixed')
        for tag in ('axis', 'limit', 'dynamics'):
            element = joint.find(tag)
            if element is not None:
                joint.remove(element)
    arm = yaml.safe_load((share / 'config/field_task.yaml').read_text())
    add_field_arm_states(semantic, arm['arm'])
    for joint in moving_gimbal_joints(robot):
        limit = arm['gimbal']['angle_limit']
        ET.SubElement(joint, 'limit', lower=str(-limit), upper=str(limit), effort='1',
                      velocity=str(arm['gimbal']['rate_limit']))
    # Driver TF is disabled. Use the physical camera mounting from the URDF and
    # alias the RealSense optical frame used by the aligned RGB and depth.
    camera_frame = 'dock_camera_color_optical_frame'
    ET.SubElement(robot, 'link', name=camera_frame)
    joint = ET.SubElement(robot, 'joint', name='realsense_color_alias', type='fixed')
    ET.SubElement(joint, 'parent', link='camera_color_optical_frame')
    ET.SubElement(joint, 'child', link=camera_frame)
    for material in robot.iter('material'):
        texture = material.find('texture')
        if texture is not None and texture.get('filename', '').startswith('file://'):
            material.remove(texture)
            if material.find('color') is None:
                ET.SubElement(material, 'color', rgba='0.18 0.22 0.28 1')
    physical = ET.tostring(robot, encoding='unicode')
    cylinder = robot.find("link[@name='base_link']/collision[@name='base_envelope']/geometry/cylinder")
    margin = arm['arm']['chassis_planning_margin']
    cylinder.set('radius', str(float(cylinder.attrib['radius']) + margin))
    cylinder.set('length', str(float(cylinder.attrib['length']) + 2 * margin))
    return physical, ET.tostring(robot, encoding='unicode'), ET.tostring(semantic, encoding='unicode')


def _moveit_config(share, name):
    return yaml.safe_load((share / 'config/moveit' / (name + '.yaml')).read_text())


def arm_model(share, arm_view_params):
    physical, planning, semantic = course_descriptions(share)

    kinematics = _moveit_config(share, 'kinematics')
    kinematics['arm']['position_only_ik'] = False
    limits = _moveit_config(share, 'joint_limits')
    write_arm_view_params(arm_view_params, planning, semantic, kinematics, limits)
    return physical, planning, semantic, kinematics, limits


def stack(share, motion, arm_view_params=''):
    physical, planning, semantic, kinematics, limits = arm_model(share, arm_view_params)

    ompl = _moveit_config(share, 'ompl_planning')
    ompl['arm']['longest_valid_segment_fraction'] = .001
    ompl['pick_waist'] = dict(ompl['arm'])
    ompl['pick_wrist'] = dict(ompl['arm'])
    ompl['path_tolerance'] = .002
    execution = _moveit_config(share, 'trajectory_execution')
    execution['trajectory_execution']['allowed_start_tolerance'] = 0.0
    execution['trajectory_execution']['execution_duration_monitoring'] = False
    return [
        Node(package='tony_slam', executable='course_camera_transport.py',
             parameters=[{'use_sim_time': False}], output='screen'),
        Node(package='tony_slam', executable='course_robot_state.py',
             parameters=[{'use_sim_time': False, 'gimbal': True, 'real': True,
                          'global_full_footprint': True, 'payload_half_size': .025}], output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'use_sim_time': False, 'robot_description': physical}],
             remappings=[('joint_states', '/robot_joint_states')], output='screen'),
        Node(package='tony_slam', executable='arm_sparse_jtc.py',
             remappings=[('/arm_sparse_jtc/active', '/arm_debug/sequential_active')],
             parameters=[{'use_sim_time': False, 'forward': motion, 'require_feedback': True}], output='screen'),
        Node(package='moveit_ros_move_group', executable='move_group', parameters=[
             {'use_sim_time': False, 'robot_description': planning,
              'robot_description_semantic': semantic, 'robot_description_kinematics': kinematics,
              'robot_description_planning': limits, 'planning_pipelines': ['ompl'],
              'default_planning_pipeline': 'ompl', 'ompl': ompl,
              'capabilities': 'tony_slam/PickPathPreview'},
             _moveit_config(share, 'sparse_jtc_moveit_controllers'), execution],
             remappings=[('joint_states', '/robot_joint_states')], output='screen'),
    ]
