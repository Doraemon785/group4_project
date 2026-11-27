"""Gazebo sensors, wheel/IMU EKF, online mapping and interactive navigation."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, GroupAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from tony_slam_traffic.desktop import native_gui_environment


def setup(_context):
    share = Path(get_package_share_directory('tony_slam'))
    nav = Path(get_package_share_directory('nav2_bringup'))
    mapping = Path(get_package_share_directory('slam_toolbox'))
    rviz_env = native_gui_environment(_context.environment)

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
        Node(package='tony_slam', executable='reset_safe_ekf_node',
             name='ekf_filter_node',
             parameters=[str(share / 'config/ekf.yaml')], output='screen'),
        include(mapping / 'launch/online_async_launch.py', {
            'use_sim_time': 'true',
            'slam_params_file': str(share / 'config/slam_toolbox.yaml'),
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
            'use_sim_time': 'true', 'autostart': 'true',
            'use_composition': 'False',
        })]),
        *[Node(package='tony_slam', executable=name+'.py',
               parameters=[str(share / 'config/traffic.yaml'),
                           {'course_control':ParameterValue(LaunchConfiguration('mobile_arm'),value_type=bool)},
                           *([{'stop_clear_seconds':ParameterValue(LaunchConfiguration('stop_clear_seconds'),value_type=float)}]
                             if name == 'traffic_supervisor' else [])], output='screen')
          for name in ['front_marker_detector','slam_scan_filter','traffic_supervisor','traffic_velocity_gate']],
        Node(package='tony_slam', executable='traffic_test_scene.py',
             parameters=[str(share/'config/traffic.yaml'),
                         {'require_gui_confirmation':ParameterValue(LaunchConfiguration('gui'),value_type=bool),
                          'initial_stop':ParameterValue(LaunchConfiguration('initial_stop'),value_type=bool)}],
             # Initial test prop is embedded before the first sensor update.
             output='screen',condition=IfCondition(LaunchConfiguration('traffic_test'))),
        Node(package='tony_slam', executable='click_to_nav_goal.py',
             parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', LaunchConfiguration('rviz_config')],
             parameters=[{'use_sim_time': True}], env=rviz_env,
             condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(package='rviz2', executable='rviz2', namespace='slam_map_view',
             arguments=['-d', str(share/'rviz/slam_raw_map.rviz')],
             parameters=[{'use_sim_time':True}],env=rviz_env,
             condition=IfCondition(LaunchConfiguration('map_view'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('start_gazebo', default_value='true'),
        DeclareLaunchArgument('mobile_arm', default_value='false'),
        DeclareLaunchArgument('world',default_value=''),
        DeclareLaunchArgument('robot_x',default_value=''),
        DeclareLaunchArgument('robot_y',default_value=''),
        DeclareLaunchArgument('robot_yaw',default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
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
