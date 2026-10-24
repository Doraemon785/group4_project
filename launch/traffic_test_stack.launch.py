"""Course scene with camera-driven STOP/red-green interactions and two viewers."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share=Path(get_package_share_directory('tony_slam'))
    return LaunchDescription([
        DeclareLaunchArgument('gui',default_value='true'),
        DeclareLaunchArgument('rviz',default_value='true'),
        DeclareLaunchArgument('initial_stop',default_value='false'),
        DeclareLaunchArgument('gazebo_master_uri',default_value='http://127.0.0.1:11370'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/slam_navigation.launch.py')),
            launch_arguments={'gui':LaunchConfiguration('gui'),'rviz':LaunchConfiguration('rviz'),
                'map_view':LaunchConfiguration('rviz'),'traffic_test':'true',
                'initial_stop':LaunchConfiguration('initial_stop'),
                'rviz_config':str(share/'rviz/traffic_test.rviz'),
                'gazebo_master_uri':LaunchConfiguration('gazebo_master_uri')}.items())])
