"""Gazebo sensors, wheel/IMU EKF, online mapping and interactive navigation."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(_context):
    share = Path(get_package_share_directory('tony_slam'))
    nav = Path(get_package_share_directory('nav2_bringup'))
    mapping = Path(get_package_share_directory('slam_toolbox'))
    rviz_env = {key: value for key, value in os.environ.items()
                if not key.startswith('SNAP') and key not in
                {'LOCPATH', 'GTK_PATH', 'GTK_EXE_PREFIX', 'GTK_MODULES'}}

    def include(path, arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)),
            launch_arguments=arguments.items())

    return [
        include(share / 'launch/gazebo_course.launch.py', {
            'dynamic': 'true', 'enable_imu': 'true',
            'gui': LaunchConfiguration('gui'), 'show_collisions': 'false',
            'gazebo_master_uri': LaunchConfiguration('gazebo_master_uri'),
        }),
        Node(package='tony_slam', executable='reset_safe_ekf_node',
             name='ekf_filter_node',
             parameters=[str(share / 'config/ekf.yaml')], output='screen'),
        include(mapping / 'launch/online_async_launch.py', {
            'use_sim_time': 'true',
            'slam_params_file': str(share / 'config/slam_toolbox.yaml'),
        }),
        include(nav / 'launch/navigation_launch.py', {
            'params_file': str(share / 'config/nav2_slam.yaml'),
            'use_sim_time': 'true', 'autostart': 'true',
            'use_composition': 'False',
        }),
        Node(package='tony_slam', executable='click_to_nav_goal.py',
             parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(share / 'rviz/slam_navigation.rviz')],
             parameters=[{'use_sim_time': True}], env=rviz_env,
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gazebo_master_uri',
                              default_value='http://127.0.0.1:11349'),
        OpaqueFunction(function=setup),
    ])
