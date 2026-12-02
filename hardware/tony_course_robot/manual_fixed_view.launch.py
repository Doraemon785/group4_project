"""Display the saved field in both historic robot129 windows and allow AMCL seeding."""
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('tony_slam_robot'))
    field_view = Path(__file__).resolve().parents[2] / 'rviz/real_field.rviz'
    field_displays = yaml.safe_load(field_view.read_text())['Visualization Manager']['Displays']
    particles = next(d for d in field_displays if d['Class'] == 'nav2_rviz_plugins/ParticleCloud')
    cache = TemporaryDirectory(prefix='real_field_rviz_')
    views = []
    for name, profile in [('robot129_navigation_view', 'navigation'),
                          ('robot129_fixed_map_view', 'slam_raw_map')]:
        layout = yaml.safe_load((share / 'rviz' / (profile + '.rviz')).read_text())
        manager = layout['Visualization Manager']
        for display in manager['Displays']:
            if display.get('Topic', {}).get('Value') == '/map':
                display['Name'] = '真实场地固定地图'
        manager['Views']['Current'].update(X=-0.4, Y=-7.0, Scale=75)
        manager['Displays'].append(particles)
        if profile == 'navigation':
            manager['Tools'].append({'Class': 'rviz_default_plugins/SetInitialPose',
                                     'Topic': {'Value': '/initialpose'}})
        path = Path(cache.name) / (name + '.rviz')
        path.write_text(yaml.safe_dump(layout, allow_unicode=True))
        views.append(Node(package='rviz2', executable='rviz2', name=name, arguments=['-d', str(path)],
                          remappings=[('/tf', '/robot129/tf'), ('/tf_static', '/robot129/tf_static')]))
    return LaunchDescription([
        DeclareLaunchArgument('description_file'),
        Node(package='tony_slam_robot', executable='description_view',
             parameters=[{'description_file': LaunchConfiguration('description_file')}]),
        *views,
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _: cache.cleanup())])),
    ])
