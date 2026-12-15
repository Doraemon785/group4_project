"""Gazebo mapping or fixed-field AMCL with shared Nav2 and traffic control."""
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, GroupAction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from nav2_common.launch import RewrittenYaml
from tony_slam_arm.real_course import CAMERA_REMAPS, SIM_GIMBAL_CAMERA_REMAPS
from tony_slam_traffic.desktop import native_gui_environment
from tony_slam_traffic.field_inflation import configure_field_inflation


def navigation_nodes(sim_time, context, field_root=None):
    servers = {
        'controller_server': 'nav2_controller', 'smoother_server': 'nav2_smoother',
        'planner_server': 'nav2_planner', 'behavior_server': 'nav2_behaviors',
        'bt_navigator': 'nav2_bt_navigator', 'waypoint_follower': 'nav2_waypoint_follower',
    }
    source = LaunchConfiguration('nav2_params').perform(context)
    names = list(servers)
    field_actions = []
    if field_root is not None:
        cache = TemporaryDirectory(prefix='tony_field_grid_')
        config = yaml.safe_load(Path(source).read_text())
        grid = config['global_costmap']['global_costmap']['ros__parameters']
        mask = configure_field_inflation(grid, field_root, cache.name)
        source = str(Path(cache.name) / 'nav2.yaml')
        Path(source).write_text(yaml.safe_dump(config))
        names.insert(0, 'field_blocks_server')
        field_actions = [
            Node(package='nav2_map_server', executable='map_server', name='field_blocks_server',
                 parameters=[dict(use_sim_time=sim_time, yaml_filename=str(mask),
                                  topic_name='field_blocks')], output='screen'),
            RegisterEventHandler(OnShutdown(on_shutdown=[
                OpaqueFunction(function=lambda _: cache.cleanup())])),
        ]
    params = ParameterFile(RewrittenYaml(source_file=source,
        param_rewrites={'use_sim_time': str(sim_time).lower(), 'autostart': 'true'},
        convert_types=True), allow_substs=True)
    tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    return [
        *field_actions,
        *[Node(package=package, executable=name, name=name, output='screen',
               parameters=[params], remappings=tf_remaps + (
                   [('cmd_vel', '/traffic/nav_cmd_vel')]
                   if name in ('controller_server', 'behavior_server') else []))
          for name, package in servers.items()],
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[dict(use_sim_time=sim_time, autostart=True, node_names=names)]),
    ]


def setup(_context):
    share = Path(get_package_share_directory('tony_slam'))
    nav = Path(get_package_share_directory('nav2_bringup'))
    real = IfCondition(LaunchConfiguration('real')).evaluate(_context)
    motion = IfCondition(LaunchConfiguration('enable_motion')).evaluate(_context)
    sim_turn = not real and IfCondition(LaunchConfiguration('sim_native_turn')).evaluate(_context)
    fixed_field = real or IfCondition(LaunchConfiguration('use_surveyed_field')).evaluate(_context)
    moving_camera = fixed_field and IfCondition(LaunchConfiguration('mobile_arm')).evaluate(_context)
    camera_remaps = CAMERA_REMAPS if real else SIM_GIMBAL_CAMERA_REMAPS if moving_camera else []
    sim_time = not real
    arm_view_params = LaunchConfiguration('arm_view_params').perform(_context)
    rviz_env = native_gui_environment(_context.environment)
    if real:
        rviz_env.setdefault('LIBGL_ALWAYS_SOFTWARE', '1')

    def include(path, arguments, condition=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)),
            launch_arguments=arguments.items(), condition=condition)

    drive_topic = ('/course/hardware/cmd_vel' if motion else '/course/debug/cmd_vel') if real else (
        '/course/native_drive_cmd' if sim_turn else None)

    if real:
        config = yaml.safe_load((share / 'config/field/real_localization.yaml').read_text())
        x, y, yaw = yaml.safe_load((share / 'maps/real_field_landmarks.yaml').read_text())['start']
        amcl = config['amcl']['ros__parameters']
        amcl.update(set_initial_pose=True, initial_pose=dict(x=x, y=y, z=0., yaw=yaw))
        map_params = config['map_server']['ros__parameters']
        map_params['yaml_filename'] = str(share / 'maps/real_field.yaml')
        # These processes are local to the managed course launch. Sequence
        # lifecycle transitions by readback, not a single DDS reply or bond.
        localization = GroupAction([
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 parameters=[map_params], output='screen'),
            Node(package='nav2_amcl', executable='amcl', name='amcl',
                 parameters=[amcl], output='screen'),
            Node(package='tony_slam', executable='course_localization_startup.py',
                 output='screen'),
        ])
    elif fixed_field:
        localization = include(nav / 'launch/localization_launch.py', {
            'map': str(share / 'maps/real_field.yaml'),
            'params_file': str(share / 'config/field/real_localization.yaml'),
            'use_sim_time': 'true', 'autostart': 'true', 'use_composition': 'False',
        })
    else:
        mapping = Path(get_package_share_directory('slam_toolbox'))
        localization = include(mapping / 'launch/online_async_launch.py', {
            'use_sim_time': 'true', 'slam_params_file': str(share / 'config/slam_toolbox.yaml'),
        })

    return [
        include(share / 'launch/gazebo_course.launch.py', {
            'dynamic': 'true', 'enable_imu': 'true',
            'mobile_arm': LaunchConfiguration('mobile_arm'),
            'world': LaunchConfiguration('world'),
            'use_surveyed_field': LaunchConfiguration('use_surveyed_field'),
            **{key:LaunchConfiguration(key) for key in ['robot_x','robot_y','robot_yaw']},
            'gui': LaunchConfiguration('gui'), 'show_collisions': 'false',
            'gazebo_master_uri': LaunchConfiguration('gazebo_master_uri'),
            'traffic_test': LaunchConfiguration('traffic_test'),
            'initial_stop': LaunchConfiguration('initial_stop'),
            'scene_scale_x': LaunchConfiguration('scene_scale_x'),
            'scene_scale_y': LaunchConfiguration('scene_scale_y'),
        }, IfCondition(LaunchConfiguration('start_gazebo'))),
        *([] if real else [Node(package='tony_slam', executable='reset_safe_ekf_node',
             name='ekf_filter_node',
             parameters=[str(share / 'config/ekf.yaml')], output='screen')]),
        *([Node(package='tony_slam', executable='course_native_drive.py',
                parameters=[{'use_sim_time': True}], output='screen')] if sim_turn else []),
        localization,
        GroupAction([
                     # Humble action transports must be remapped individually.
                     *[SetRemap(src='/'+action+'/_action/'+part,
                                dst='/traffic/nav2_'+action+'/_action/'+part)
                       for action in ['navigate_to_pose','navigate_through_poses']
                       for part in ['send_goal','get_result','cancel_goal','feedback','status']],
                     *navigation_nodes(sim_time, _context, share if fixed_field else None)]),
        *[Node(package='tony_slam', executable=name+'.py',
               parameters=[str(share / 'config/traffic.yaml'),
                           {'use_sim_time': sim_time, 'course_control':ParameterValue(LaunchConfiguration('mobile_arm'),value_type=bool)},
                           *([{'stop_clear_seconds':ParameterValue(LaunchConfiguration('stop_clear_seconds'),value_type=float)}]
                             if name == 'traffic_supervisor' else []),
                           *([{'native_turn': True}] if (sim_turn or (real and motion))
                             and name == 'traffic_velocity_gate' else []),
                           *([{'signals_enabled': False if real and _context.environment.get('TONY_IGNORE_TRAFFIC_SIGNALS') == '1'
                               else ParameterValue(LaunchConfiguration('traffic_signals'), value_type=bool)}]
                             if name == 'traffic_supervisor' else [])],
               remappings=camera_remaps + ([('/cmd_vel', drive_topic)]
                                            if drive_topic and name == 'traffic_velocity_gate' else []),
               output='screen')
          for name in ['front_marker_detector','slam_scan_filter','traffic_supervisor','traffic_velocity_gate']],
        Node(package='tony_slam', executable='traffic_test_scene.py',
             parameters=[str(share/'config/traffic.yaml'),
                         {'require_gui_confirmation':ParameterValue(LaunchConfiguration('gui'),value_type=bool),
                          'initial_stop':ParameterValue(LaunchConfiguration('initial_stop'),value_type=bool)}],
             # Initial test prop is embedded before the first sensor update.
             output='screen',condition=IfCondition(LaunchConfiguration('traffic_test'))),
        Node(package='tony_slam', executable='click_to_nav_goal.py',
             parameters=[{'use_sim_time': sim_time}], output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', LaunchConfiguration('rviz_config')],
             parameters=[{'use_sim_time': sim_time}, *([arm_view_params] if arm_view_params else [])],
             remappings=[('joint_states', '/robot_joint_states')] if arm_view_params else [],
             env=rviz_env,
             condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(package='rviz2', executable='rviz2', namespace='field_map_view' if fixed_field else 'slam_map_view',
             arguments=['-d', str(share / 'rviz' / ('real_field.rviz' if fixed_field else 'slam_raw_map.rviz'))],
             parameters=[{'use_sim_time':sim_time}],env=rviz_env,
             condition=IfCondition(LaunchConfiguration('map_view'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('real', default_value='false'),
        DeclareLaunchArgument('sim_native_turn', default_value='false'),
        DeclareLaunchArgument('use_surveyed_field', default_value='false'),
        DeclareLaunchArgument('enable_motion', default_value='false'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('start_gazebo', default_value='true'),
        DeclareLaunchArgument('mobile_arm', default_value='false'),
        DeclareLaunchArgument('world',default_value=''),
        DeclareLaunchArgument('robot_x',default_value=''),
        DeclareLaunchArgument('robot_y',default_value=''),
        DeclareLaunchArgument('robot_yaw',default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('arm_view_params', default_value=''),
        DeclareLaunchArgument('traffic_test', default_value='false'),
        DeclareLaunchArgument('traffic_signals', default_value='true'),
        DeclareLaunchArgument('initial_stop', default_value='false'),
        DeclareLaunchArgument('stop_clear_seconds', default_value='0.5'),
        DeclareLaunchArgument('scene_scale_x', default_value='1.0'),
        DeclareLaunchArgument('scene_scale_y', default_value='1.0'),
        DeclareLaunchArgument('nav2_params', default_value=str(
            Path(get_package_share_directory('tony_slam'))/'config/nav2_slam.yaml')),
        DeclareLaunchArgument('map_view', default_value='false'),
        DeclareLaunchArgument('rviz_config', default_value=str(
            Path(get_package_share_directory('tony_slam'))/'rviz/slam_navigation.rviz')),
        DeclareLaunchArgument('gazebo_master_uri',
                              default_value='http://127.0.0.1:11349'),
        OpaqueFunction(function=setup),
    ])
