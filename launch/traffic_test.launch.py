"""Persistent owner for a fully resettable course traffic test."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {'gui': 'true', 'rviz': 'true', 'initial_stop': 'false',
                'gazebo_master_uri': 'http://127.0.0.1:11370'}
    parameters = {key: ParameterValue(LaunchConfiguration(key),
                  value_type=str if key == 'gazebo_master_uri' else bool) for key in defaults}
    return LaunchDescription([
        *[DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()],
        Node(package='tony_slam', executable='traffic_session_manager.py',
             parameters=[parameters], output='screen', sigterm_timeout='18', sigkill_timeout='20')])
