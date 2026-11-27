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
    legacy = IfCondition(LaunchConfiguration('legacy_scene')).evaluate(context)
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
        if not legacy:
            costmap['plugins'].insert(costmap['plugins'].index('inflation_layer'), 'depth_layer')
            costmap['depth_layer'] = {
                'plugin': 'nav2_costmap_2d::VoxelLayer',
                'origin_z': 0., 'z_resolution': .05, 'z_voxels': 16,
                'mark_threshold': 0, 'max_obstacle_height': .35,
                'observation_sources': 'depth',
                'depth': {'topic': '/course/depth/obstacles', 'data_type': 'PointCloud2',
                          'marking': True, 'clearing': True, 'min_obstacle_height': .02,
                          'max_obstacle_height': .35, 'obstacle_min_range': .08,
                          'obstacle_max_range': 3., 'raytrace_max_range': 3.5}}
    parameters['controller_server']['ros__parameters']['FollowPath']['approach_velocity_scaling_dist']=.25
    root=Path(tempfile.mkdtemp(prefix='tony_topology_'))
    nav=root/'nav2_observed_only.yaml';nav.write_text(yaml.safe_dump(parameters))
    arguments={key:LaunchConfiguration(key) for key in ['gui','rviz','map_view','traffic_test','initial_stop',
        'gazebo_master_uri','scene_scale_x','scene_scale_y']}
    legacy_world = share/'gazebo/course_world.sdf'
    route = LaunchConfiguration('route_file').perform(context) or str(
        share/'config'/('topological_route.yaml' if legacy else 'field_topological_route.yaml'))
    arguments.update(nav2_params=str(nav),rviz_config=str(share/'rviz/traffic_test.rviz'),
                     world=str(legacy_world) if legacy else '',
                     stop_clear_seconds='0.5' if legacy else '0.0')
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/slam_navigation.launch.py')),
                launch_arguments=arguments.items()),
        Node(package='tony_slam', executable='course_rgbd.py',
            condition=IfCondition('false' if legacy else 'true'),
            parameters=[{'use_sim_time': True, 'frozen_arm': True}], output='screen'),
        Node(package='tony_slam',executable='topological_mission.py',output='screen',
            parameters=[str(share/'config/topological_control.yaml'),
                {'route_file':route,
                 'global_footprint_padding':parameters['global_costmap']['global_costmap']['ros__parameters']['footprint_padding'],
                 'autostart':ParameterValue(LaunchConfiguration('autostart_mission'),value_type=bool)}]),
        *([Node(package='tony_slam',executable='course_event_scheduler.py',output='screen',
            condition=IfCondition(LaunchConfiguration('traffic_test')),
            parameters=[{'use_sim_time':True,'events_file':str(share/'config/course_events.yaml'),
                         'world_file':str(legacy_world),
                         'scene_scale_x':ParameterValue(LaunchConfiguration('scene_scale_x'),value_type=float),
                         'scene_scale_y':ParameterValue(LaunchConfiguration('scene_scale_y'),value_type=float),
                         'enabled':ParameterValue(LaunchConfiguration('scenario_enabled'),value_type=bool)}])] if legacy else [])]


def generate_launch_description():
    share=Path(get_package_share_directory('tony_slam'))
    defaults=dict(gui='true',rviz='true',map_view='true',traffic_test='false',initial_stop='false',
        gazebo_master_uri='http://127.0.0.1:11370',scene_scale_x='1.0',scene_scale_y='1.0',
        autostart_mission='false',scenario_enabled='true',legacy_scene='false',route_file='')
    return LaunchDescription([*[DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()],
                              OpaqueFunction(function=setup)])
