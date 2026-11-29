"""Gazebo sensors, wheel/IMU EKF, online mapping and interactive navigation."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, GroupAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from tony_slam_arm.real_course import CAMERA_REMAPS
from tony_slam_traffic.desktop import native_gui_environment


def setup(_context):
    share = Path(get_package_share_directory('tony_slam'))
    nav = Path(get_package_share_directory('nav2_bringup'))
    mapping = Path(get_package_share_directory('slam_toolbox'))
    real = IfCondition(LaunchConfiguration('real')).evaluate(_context)
    motion = IfCondition(LaunchConfiguration('enable_motion')).evaluate(_context)
    sim_time = not real
    arm_view_params = LaunchConfiguration('arm_view_params').perform(_context)
    rviz_env = native_gui_environment(_context.environment)
    if real:
        rviz_env.setdefault('LIBGL_ALWAYS_SOFTWARE', '1')

    def include(path, arguments, condition=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)),
            launch_arguments=arguments.items(), condition=condition)

    return [
        include(share / 'launch/gazebo_course.launch.py', {
            'dynamic': 'true', 'enable_imu': 'true',
            'mobile_arm': LaunchConfiguration('mobile_arm'),
            'world': LaunchConfiguration('world'),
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
        include(mapping / 'launch/online_async_launch.py', {
            'use_sim_time': str(sim_time).lower(),
            'slam_params_file': RewrittenYaml(
                source_file=str(share / 'config/slam_toolbox.yaml'), root_key=None,
                param_rewrites={'scan_queue_size': '20'}, convert_types=True
            ) if real else str(share / 'config/slam_toolbox.yaml'),
        }),
        GroupAction([SetRemap(src='/cmd_vel_smoothed', dst='/traffic/nav_cmd_vel'),
                     SetRemap(src='behavior_server:cmd_vel', dst='/cmd_vel_nav'),
                     # Humble action transports must be remapped individually.
                     *[SetRemap(src='/'+action+'/_action/'+part,
                                dst='/traffic/nav2_'+action+'/_action/'+part)
                       for action in ['navigate_to_pose','navigate_through_poses']
                       for part in ['send_goal','get_result','cancel_goal','feedback','status']],
        include(nav / 'launch/navigation_launch.py', {
            'params_file': LaunchConfiguration('nav2_params'),
            'use_sim_time': str(sim_time).lower(), 'autostart': 'true',
            'use_composition': 'False',
        })]),
        *[Node(package='tony_slam', executable=name+'.py',
               parameters=[str(share / 'config/traffic.yaml'),
                           {'use_sim_time': sim_time, 'course_control':ParameterValue(LaunchConfiguration('mobile_arm'),value_type=bool)},
                           *([{'stop_clear_seconds':ParameterValue(LaunchConfiguration('stop_clear_seconds'),value_type=float)}]
                             if name == 'traffic_supervisor' else []),
                           *([{'native_turn': True}] if real and motion and name == 'traffic_velocity_gate' else []),
                           *([{'signals_enabled': False}] if real and name == 'traffic_supervisor'
                              and _context.environment.get('TONY_IGNORE_TRAFFIC_SIGNALS') == '1' else [])],
               remappings=(CAMERA_REMAPS + ([('/cmd_vel', '/course/hardware/cmd_vel' if motion
                                             else '/course/debug/cmd_vel')]
                                            if name == 'traffic_velocity_gate' else [])) if real else [],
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
        Node(package='rviz2', executable='rviz2', namespace='slam_map_view',
             arguments=['-d', str(share/'rviz/slam_raw_map.rviz')],
             parameters=[{'use_sim_time':sim_time}],env=rviz_env,
             condition=IfCondition(LaunchConfiguration('map_view'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('real', default_value='false'),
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
