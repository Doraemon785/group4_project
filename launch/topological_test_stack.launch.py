"""Owned inner stack for symbolic navigation plus independently staged traffic props."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share=Path(get_package_share_directory('tony_slam'))
    defaults=dict(gui='true',rviz='true',initial_stop='false',gazebo_master_uri='http://127.0.0.1:11370',
                  scene_scale_x='1.0',scene_scale_y='1.0',scenario_enabled='true',autostart_mission='false',
                  legacy_scene='false')
    arguments={key:LaunchConfiguration(key) for key in defaults}
    arguments.update(traffic_test='true',map_view=LaunchConfiguration('rviz'))
    return LaunchDescription([*[DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()],
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/topological_navigation.launch.py')),
                                 launch_arguments=arguments.items())])
