from pathlib import Path
from copy import deepcopy
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    share = Path(get_package_share_directory('tony_slam'))
    visual_urdf = share / 'urdf' / 'robot.urdf'
    collision_urdf = share / 'urdf' / 'robot_collision.urdf'
    default_rviz = share / 'rviz' / 'collision_compare_side_by_side.rviz'
    rviz_config = LaunchConfiguration('rviz_config').perform(context)
    if not rviz_config:
        rviz_config = str(default_rviz)

    visual_tree = ET.parse(visual_urdf)
    visual_root = visual_tree.getroot()
    for material in visual_root.findall('material'):
        texture = material.find('texture')
        if texture is not None:
            uri = texture.get('filename', '')
            if uri.startswith('file://') and not Path(uri[7:]).exists():
                material.remove(texture)
                ET.SubElement(material, 'color', {'rgba': '0.16 0.16 0.16 1'})

    # This launch is a static geometry comparison at the zero-joint pose. Convert
    # movable joints to fixed only in the in-memory descriptions so TF is complete
    # even without an external joint-state source; the repository URDFs stay movable.
    def freeze_at_zero(root):
        for joint in root.findall('joint'):
            if joint.get('type') == 'fixed':
                continue
            joint.set('type', 'fixed')
            for tag in ('axis', 'limit', 'dynamics', 'mimic', 'safety_controller'):
                element = joint.find(tag)
                if element is not None:
                    joint.remove(element)

    freeze_at_zero(visual_root)
    visual_description = ET.tostring(visual_root, encoding='unicode')
    collision_tree = ET.parse(collision_urdf)
    collision_root = collision_tree.getroot()
    freeze_at_zero(collision_root)
    # RViz's collision mesh material is very dark and hides small parts against a
    # dark theme. Add render-only copies of every collision shape with semantic
    # colors; each copy uses the exact same origin and geometry as its collision.
    collision_colors = {
        'base_link_collision': ('chassis_preview', '0.12 0.42 0.95 1'),
        'left_wheel_collision': ('left_wheel_preview', '0.95 0.28 0.08 1'),
        'right_wheel_collision': ('right_wheel_preview', '1 0.76 0.08 1'),
        'front_caster_link_collision': ('caster_preview', '1 0.82 0.08 1'),
        'pan_tilt_base_link_collision': ('sensor_preview', '0.05 0.72 0.72 1'),
        'laser_link_collision': ('lidar_preview', '0.85 0.2 0.72 1'),
        'top_fix_link_collision': ('mast_preview', '0.28 0.42 0.58 1'),
    }
    arm_material = ('arm_preview', '0.05 0.62 0.95 1')
    materials = {}
    for link in collision_root.findall('link'):
        link_name = link.get('name', '')
        if link_name in collision_colors:
            material_name, rgba = collision_colors[link_name]
        elif link_name.startswith('px100/'):
            material_name, rgba = arm_material
        else:
            material_name, rgba = ('other_preview', '0.35 0.55 0.72 1')
        materials[material_name] = rgba
        for collision in link.findall('collision'):
            visual = ET.SubElement(link, 'visual', {'name': f"{collision.get('name', 'shape')}_preview"})
            origin = collision.find('origin')
            if origin is not None:
                visual.append(deepcopy(origin))
            geometry = collision.find('geometry')
            if geometry is not None:
                visual.append(deepcopy(geometry))
            ET.SubElement(visual, 'material', {'name': material_name})
    for material_name, rgba in materials.items():
        material = ET.SubElement(collision_root, 'material', {'name': material_name})
        ET.SubElement(material, 'color', {'rgba': rgba})
    collision_description = ET.tostring(collision_root, encoding='unicode')

    visual_rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        namespace='visual_model', name='robot_state_publisher',
        parameters=[{'robot_description': visual_description, 'frame_prefix': ''}],
        output='screen')
    collision_rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        namespace='collision_model', name='robot_state_publisher',
        parameters=[{'robot_description': collision_description,
                     'frame_prefix': ''}],
        output='screen')
    visual_root_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='visual_model_root_tf',
        arguments=['--x', '0', '--y', '-0.9', '--z', '0', '--roll', '0', '--pitch', '0',
                   '--yaw', '1.5707963267948966', '--frame-id', 'comparison_world', '--child-frame-id', 'base_link'],
        output='screen')
    collision_root_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='collision_model_root_tf',
        arguments=['--x', '0', '--y', '0.9', '--z', '0', '--roll', '0', '--pitch', '0',
                   '--yaw', '1.5707963267948966', '--frame-id', 'comparison_world',
                   '--child-frame-id', 'base_link_collision'],
        output='screen')
    rviz = Node(package='rviz2', executable='rviz2',
                arguments=['-d', rviz_config],
                additional_env={'GTK_PATH': '', 'GTK_MODULES': '', 'GTK_EXE_PREFIX': ''},
                output='screen')
    return [visual_rsp, collision_rsp, visual_root_tf, collision_root_tf, rviz]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz_config', default_value=''),
        OpaqueFunction(function=_setup),
    ])
