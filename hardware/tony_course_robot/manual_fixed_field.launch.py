"""Fixed-field navigation for the historical robot129 manual RViz stack (domain 29)."""
from pathlib import Path
from runpy import run_path
from tempfile import TemporaryDirectory

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    root = Path(__file__).resolve().parents[2]
    manual = Path(get_package_share_directory('tony_slam_robot'))
    bringup = Path(get_package_share_directory('nav2_bringup')) / 'launch'
    model = Path(get_package_share_directory('iqr_tb4_description')) / 'urdf/tb_full.urdf.xacro'

    # Retain the hardware-tested manual velocity chain and local collision checks.
    params = yaml.safe_load((manual / 'config/nav2.yaml').read_text())
    global_grid = params['global_costmap']['global_costmap']['ros__parameters']
    global_grid['plugins'] = ['static_layer', 'inflation_layer']
    global_grid['static_layer'].update(map_topic='/map', subscribe_to_updates=False,
                                      footprint_clearing_enabled=False)
    localization = yaml.safe_load((root / 'config/field/real_localization.yaml').read_text())
    localization['amcl']['ros__parameters']['scan_topic'] = '/scan'
    params.update(localization)
    cache = TemporaryDirectory(prefix='robot129_fixed_')
    # This standalone deployment does not install the workstation ROS package.
    configure = run_path(str(root / 'tony_slam_traffic/field_inflation.py'))['configure_field_inflation']
    mask = configure(global_grid, root, cache.name)
    settings = Path(cache.name) / 'nav2.yaml'
    settings.write_text(yaml.safe_dump(params))
    options = dict(params_file=str(settings), autostart='true',
                   use_sim_time='false', use_composition='False')
    return LaunchDescription([
        Node(package='nav2_map_server', executable='map_server', name='field_blocks_server',
             parameters=[dict(yaml_filename=str(mask), topic_name='field_blocks')], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_field_blocks',
             parameters=[dict(autostart=True, node_names=['field_blocks_server'])]),
        Node(package='rplidar_ros', executable='rplidar_node', name='rplidar_node',
             parameters=[dict(serial_port='/dev/rplidar', serial_baudrate=256000,
                              frame_id='laser_link', inverted=False,
                              angle_compensate=True, channel_type='serial')], output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(Command(['xacro ', str(model)]),
                                                              value_type=str)}]),
        Node(package='tony_slam_robot', executable='viewer_tf'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bringup / 'localization_launch.py')),
                                 launch_arguments=dict(options, map=str(root / 'maps/real_field.yaml')).items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bringup / 'navigation_launch.py')),
                                 launch_arguments=options.items()),
        Node(package='tony_slam_robot', executable='click_to_nav_goal', output='screen'),
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _: cache.cleanup())])),
    ])
