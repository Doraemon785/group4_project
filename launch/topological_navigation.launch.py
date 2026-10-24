"""Map/TF-only symbolic outer-cycle navigation; optional test-fixture scheduler."""
from pathlib import Path
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from tony_slam_traffic.footprint import projected_footprint


def setup(context):
    share=Path(get_package_share_directory('tony_slam'))
    parameters=yaml.safe_load((share/'config/nav2_slam.yaml').read_text())
    parameters['planner_server']['ros__parameters']['GridBased']['allow_unknown']=False
    # While mapping, local collision checks use current lidar in odom. A
    # still-adjusting SLAM wall must not be overlaid on that local observation.
    # The global costmap continues to consume the evolving SLAM /map.
    parameters['local_costmap']['local_costmap']['ros__parameters']['plugins']=['obstacle_layer','inflation_layer']
    footprint=projected_footprint(share).round(7).tolist()
    for scope in ['local_costmap','global_costmap']:
        costmap=parameters[scope][scope]['ros__parameters']
        costmap.pop('robot_radius',None)
        costmap['footprint']=str(footprint)
    parameters['bt_navigator']['ros__parameters']['plugin_lib_names'].append('tony_topology_bt')
    # The mission alone selects the continuous BT; ordinary clicked goals keep
    # the stock terminal behavior. RPP itself remains the installed controller.
    parameters['controller_server']['ros__parameters']['FollowPath']['approach_velocity_scaling_dist']=.25
    root=Path(tempfile.mkdtemp(prefix='tony_topology_'))
    nav=root/'nav2_observed_only.yaml';nav.write_text(yaml.safe_dump(parameters))
    arguments={key:LaunchConfiguration(key) for key in ['gui','rviz','map_view','traffic_test','initial_stop',
        'gazebo_master_uri','scene_scale_x','scene_scale_y']}
    arguments.update(nav2_params=str(nav),rviz_config=str(share/'rviz/traffic_test.rviz'))
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/slam_navigation.launch.py')),
                launch_arguments=arguments.items()),
        Node(package='tony_slam',executable='topological_mission.py',output='screen',
            parameters=[str(share/'config/topological_control.yaml'),
                {'route_file':LaunchConfiguration('route_file'),
                 'behavior_tree':str(share/'config/topological_navigation.xml'),
                 'autostart':ParameterValue(LaunchConfiguration('autostart_mission'),value_type=bool)}]),
        Node(package='tony_slam',executable='course_event_scheduler.py',output='screen',
            condition=IfCondition(LaunchConfiguration('traffic_test')),
            parameters=[{'use_sim_time':True,'events_file':str(share/'config/course_events.yaml'),
                         'world_file':str(share/'gazebo/course_world.sdf'),
                         'scene_scale_x':ParameterValue(LaunchConfiguration('scene_scale_x'),value_type=float),
                         'scene_scale_y':ParameterValue(LaunchConfiguration('scene_scale_y'),value_type=float),
                         'enabled':ParameterValue(LaunchConfiguration('scenario_enabled'),value_type=bool)}])]


def generate_launch_description():
    share=Path(get_package_share_directory('tony_slam'))
    defaults=dict(gui='true',rviz='true',map_view='true',traffic_test='false',initial_stop='false',
        gazebo_master_uri='http://127.0.0.1:11370',scene_scale_x='1.0',scene_scale_y='1.0',
        autostart_mission='false',scenario_enabled='true',route_file=str(share/'config/topological_route.yaml'))
    return LaunchDescription([*[DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()],
                              OpaqueFunction(function=setup)])
