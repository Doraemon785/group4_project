"""Resettable topology/SLAM experiment. Dimensions go only to simulator/test nodes."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults=dict(gui='true',rviz='true',initial_stop='false',gazebo_master_uri='http://127.0.0.1:11370',
                  scene_scale_x='1.0',scene_scale_y='1.0',scenario_enabled='true',autostart_mission='false',
                  legacy_scene='false')
    parameters={key:ParameterValue(LaunchConfiguration(key),value_type=str if key=='gazebo_master_uri'
                else float if key.startswith('scene_scale_') else bool) for key in defaults}
    parameters['topology']=True
    return LaunchDescription([*[DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()],
        Node(package='tony_slam',executable='traffic_session_manager.py',parameters=[parameters],
             output='screen',sigterm_timeout='18',sigkill_timeout='20')])
