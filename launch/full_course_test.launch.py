"""Resettable complete course; restarting resets physics, perception and mission together."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults=dict(gui='true',rviz='true',gazebo_master_uri='http://127.0.0.1:11387',
                  scene_scale_x='1.0',scene_scale_y='1.0',scenario_enabled='true',autostart_mission='false',
                  legacy_scene='false',use_surveyed_field='true',arm_execution='sparse_jtc')
    params={key:ParameterValue(LaunchConfiguration(key),value_type=str if key in ('gazebo_master_uri','arm_execution')
            else float if key.startswith('scene_scale_') else bool) for key in defaults}
    params.update(topology=True,full_course=True)
    return LaunchDescription([SetEnvironmentVariable('ROS_DOMAIN_ID','205'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY','1'),
        *[DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()],
        Node(package='tony_slam',executable='traffic_session_manager.py',parameters=[params],
             output='screen',sigterm_timeout='18',sigkill_timeout='20')])
