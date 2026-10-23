"""Present the course and accepted robot colliders in a fixed START pose."""
from copy import deepcopy
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def _prepare_scene(context):
    share = Path(get_package_share_directory('tony_slam'))
    robot = ET.parse(share / 'urdf' / 'robot.urdf').getroot()
    colliders = ET.parse(share / 'urdf' / 'robot_collision.urdf').getroot()
    collision_links = {link.get('name'): link for link in colliders.findall('link')}
    for link in robot.findall('link'):
        source = collision_links[link.get('name') + '_collision']
        for collision in list(link.findall('collision')):
            link.remove(collision)
        for collision in source.findall('collision'):
            link.append(deepcopy(collision))

    # Static initial-pose presentation: fixed-joint reduction retains massless
    # sensor visuals. Repository joint types remain movable for later control.
    for joint in robot.findall('joint'):
        joint.set('type', 'fixed')
        for tag in ('axis', 'limit', 'dynamics', 'mimic', 'safety_controller'):
            for element in list(joint.findall(tag)):
                joint.remove(element)
    gazebo = ET.SubElement(robot, 'gazebo')
    ET.SubElement(gazebo, 'static').text = 'true'
    for mesh in robot.iter('mesh'):
        uri = mesh.get('filename', '')
        if uri.startswith('package://tony_slam/'):
            mesh.set('filename', str(share / uri[len('package://tony_slam/'):]))
    for material in robot.iter('material'):
        texture = material.find('texture')
        if texture is not None:
            uri = texture.get('filename', '')
            if uri.startswith('file://') and not Path(uri[7:]).exists():
                material.remove(texture)
                if material.find('color') is None:
                    ET.SubElement(material, 'color', {'rgba': '0.16 0.16 0.16 1'})

    runtime = Path(tempfile.mkdtemp(prefix='tony_slam_gazebo_'))
    robot_path = runtime / 'robot_with_collisions.urdf'
    robot_path.write_text(ET.tostring(robot, encoding='unicode'))
    # Embed the converted robot so it exists on the first simulated frame.
    converted = subprocess.run(['gz', 'sdf', '-p', str(robot_path)],
                               check=True, capture_output=True, text=True, timeout=30)
    model = ET.fromstring(converted.stdout).find('model')
    if model is None:
        raise RuntimeError('Gazebo did not convert the robot model')
    for tag in ('visual', 'collision'):
        before = len(robot.findall(f'link/{tag}'))
        after = len(model.findall(f'link/{tag}'))
        if before != after:
            raise RuntimeError(f'Gazebo dropped {tag} geometry: {before} -> {after}')
    model.set('name', 'tony_slam_robot')
    pose = model.find('pose')
    if pose is None:
        pose = ET.SubElement(model, 'pose')
    coords = [LaunchConfiguration(n).perform(context)
              for n in ('robot_x', 'robot_y', 'robot_z')]
    yaw = LaunchConfiguration('robot_yaw').perform(context)
    pose.text = ' '.join([*coords, '0', '0', yaw])
    (runtime / 'robot_with_collisions.sdf').write_text(
        ET.tostring(model, encoding='unicode'))

    tree = ET.parse(LaunchConfiguration('world').perform(context))
    world = tree.getroot().find('world')
    if world.find("model[@name='tony_slam_robot']") is not None:
        raise ValueError('The source world already contains tony_slam_robot')
    world.append(model)
    if world.find('gui') is None:
        gui = ET.SubElement(world, 'gui')
        camera = ET.SubElement(gui, 'camera', {'name': 'course_camera'})
        ET.SubElement(camera, 'pose').text = '0 -8.5 10 0 0.85 1.57079632679'
        ET.SubElement(camera, 'view_controller').text = 'orbit'
    world_path = runtime / 'course_with_robot.world'
    tree.write(world_path, encoding='utf-8', xml_declaration=True)
    # This is a static presentation, so no ROS simulation plugins are required.
    # Keep Gazebo transport local instead of advertising the Wi-Fi interface.
    env = {'GAZEBO_IP': '127.0.0.1',
           'GAZEBO_MASTER_URI': 'http://127.0.0.1:11345',
           'GAZEBO_MODEL_DATABASE_URI': '',
           'GTK_PATH': '', 'GTK_MODULES': '', 'GTK_EXE_PREFIX': ''}
    return [
        LogInfo(msg=f'Robot at START: {pose.text}; reviewed colliders retained. Runtime scene: {world_path}'),
        ExecuteProcess(cmd=['gzserver', str(world_path)], additional_env=env, output='screen'),
        ExecuteProcess(cmd=['gzclient'], additional_env=env, output='screen',
                       condition=IfCondition(LaunchConfiguration('gui'))),
        TimerAction(period=8.0, actions=[ExecuteProcess(
            cmd=['gz', 'topic', '-p', f"/gazebo/{world.get('name')}/request", '-m',
                 'id: 1 request: "show_collision" data: "tony_slam_robot"'],
            condition=IfCondition(LaunchConfiguration('show_collisions')),
            additional_env=env, output='screen')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=PathJoinSubstitution(
            [FindPackageShare('tony_slam'), 'gazebo', 'course_world.sdf'])),
        DeclareLaunchArgument('robot_x', default_value='-1.901803'),
        DeclareLaunchArgument('robot_y', default_value='3.055563'),
        # Floor top=0.020 m; caster minimum=0.0022 m in base_link.
        DeclareLaunchArgument('robot_z', default_value='0.0178'),
        DeclareLaunchArgument('robot_yaw', default_value='3.141593'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('show_collisions', default_value='true'),
        OpaqueFunction(function=_prepare_scene),
    ])
