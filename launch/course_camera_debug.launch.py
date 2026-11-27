"""Standalone camera inspection with either Gazebo or the real robot."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.actions import SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from pathlib import Path

from tony_slam_traffic.desktop import native_gui_environment


def launch_camera(context):
    share = Path(get_package_share_directory('tony_slam'))
    env = native_gui_environment(context.environment)
    real = IfCondition(LaunchConfiguration('real')).evaluate(context)
    env.update(ROS_DOMAIN_ID='129' if real else '209', ROS_LOCALHOST_ONLY='0' if real else '1')
    viewer = Node(package='tony_slam', executable='course_camera_debug.py', env=env,
                  parameters=[{'use_sim_time': not real, 'real': real}], output='screen')
    if real:
        return [
            SetEnvironmentVariable('ROS_DOMAIN_ID', '129'),
            SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '0'),
            viewer,
        ]
    return [
        SetEnvironmentVariable('ROS_DOMAIN_ID', '209'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / 'launch/gazebo_course.launch.py')),
                                 launch_arguments={
                                     'gui': LaunchConfiguration('gazebo_gui'),
                                     'gazebo_master_uri': LaunchConfiguration('gazebo_master_uri'),
                                     'enable_imu': 'true', 'dynamic': 'true', 'mobile_arm': 'true',
                                     'robot_x': '-.91', 'robot_y': '1.57',
                                     'camera_debug_markers': 'true',
                                 }.items()),
        viewer,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gazebo_gui', default_value='false'),
        DeclareLaunchArgument('gazebo_master_uri', default_value='http://127.0.0.1:11398'),
        DeclareLaunchArgument('real', default_value='false'),
        OpaqueFunction(function=launch_camera),
    ])
