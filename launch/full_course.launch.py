"""Online SLAM course with RGB-D workstations, physical pick/place and parking."""
from pathlib import Path
import tempfile,yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,OpaqueFunction,SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from tony_slam_arm.geometry import CollisionModel,circumscribed_footprint
from tony_slam_arm.dependencies import course_tf_environment


def setup(context):
    share=Path(get_package_share_directory('tony_slam'))
    domain=int(LaunchConfiguration('domain_id').perform(context))
    if domain not in (205,206):raise ValueError('Full course is isolated to local domains205/206')
    p=yaml.safe_load((share/'config/nav2_slam.yaml').read_text())
    cfg=yaml.safe_load((share/'config/full_course.yaml').read_text())
    positions=dict(zip(['waist','shoulder','elbow','wrist_angle'],cfg['manipulation']['carry_joints']))
    positions.update(left_finger=.037,right_finger=-.037)
    poly,_=CollisionModel(share).filter_and_footprint(positions)
    for name in ['global_costmap','local_costmap']:
        cost=p[name][name]['ros__parameters'];cost.pop('robot_radius',None)
        footprint=circumscribed_footprint(poly) if name=='global_costmap' else poly
        cost['footprint']=str(footprint.round(6).tolist())
        cost['plugins']=(['static_layer'] if name=='global_costmap' else [])+['obstacle_layer','depth_layer','inflation_layer']
        # Cover the temporarily extended manipulation envelope too. Navigation is
        # held during arm motion, but the global radius must remain valid.
        cost['inflation_layer']={'plugin':'nav2_costmap_2d::InflationLayer',
            'inflation_radius':.6 if name=='global_costmap' else .3,'cost_scaling_factor':5.}
        cost['depth_layer']={'plugin':'nav2_costmap_2d::VoxelLayer','enabled':True,'publish_voxel_map':True,
            'origin_z':0.,'z_resolution':.05,'z_voxels':16,'max_obstacle_height':.8,'mark_threshold':0,
            'observation_sources':'depth_mark depth_clear',
            'depth_mark':{'topic':'/course/depth/obstacles','data_type':'PointCloud2',
                'marking':True,'clearing':False,'min_obstacle_height':cfg['perception']['min_obstacle_height'],'max_obstacle_height':cfg['perception']['max_obstacle_height'],
                'obstacle_min_range':.08,'obstacle_max_range':3.},
            'depth_clear':{'topic':'/course/depth/obstacles','data_type':'PointCloud2',
                'marking':False,'clearing':True,'min_obstacle_height':-10.,'max_obstacle_height':10.,
                'raytrace_min_range':.05,'raytrace_max_range':3.5}}
    p['planner_server']['ros__parameters']['GridBased']['allow_unknown']=False
    p['bt_navigator']['ros__parameters']['plugin_lib_names'].append('tony_topology_bt')
    follow=p['controller_server']['ros__parameters']['FollowPath'];follow['desired_linear_vel']=.12;follow['approach_velocity_scaling_dist']=.25
    p['velocity_smoother']['ros__parameters']['max_velocity']=[.12,0.,.45]
    root=Path(tempfile.mkdtemp(prefix='tony_full_course_'));nav=root/'nav2.yaml';nav.write_text(yaml.safe_dump(p))
    rviz=yaml.safe_load((share/'rviz/traffic_test.rviz').read_text())
    # This entry has one task owner. Manual point navigation remains available
    # through slam_navigation.launch.py, rather than submitting competing goals.
    rviz['Visualization Manager']['Tools']=[tool for tool in rviz['Visualization Manager']['Tools']
        if tool['Class'] not in ('rviz_default_plugins/PublishPoint','nav2_rviz_plugins/GoalTool')]
    rviz['Panels']=[panel for panel in rviz['Panels']
        if panel['Class']!='nav2_rviz_plugins/Navigation 2']
    displays=rviz['Visualization Manager']['Displays']
    for display in displays:
        if display.get('Name')=='Front Camera':display['Topic']['Value']='/course/perception/image'
        if display.get('Name')=='Projected robot footprint':display['Topic']['Value']='/course/footprint_stamped'
    displays.append({'Class':'rviz_default_plugins/PointCloud2','Name':'RGB-D low obstacles',
        'Enabled':False,'Style':'Points','Size (Pixels)':2,'Color Transformer':'AxisColor',
        'Topic':{'Value':'/course/depth/obstacles','Reliability Policy':'Reliable','Durability Policy':'Volatile','Depth':2}})
    rviz_file=root/'full_course.rviz';rviz_file.write_text(yaml.safe_dump(rviz))
    args={k:LaunchConfiguration(k) for k in ['gui','rviz','map_view','scene_scale_x','scene_scale_y','gazebo_master_uri','robot_x','robot_y','robot_yaw']}
    args.update(mobile_arm='true',traffic_test='true',initial_stop='false',nav2_params=str(nav),rviz_config=str(rviz_file))
    return [*[SetEnvironmentVariable(k,v) for k,v in course_tf_environment().items()],
        SetEnvironmentVariable('ROS_DOMAIN_ID',str(domain)),SetEnvironmentVariable('ROS_LOCALHOST_ONLY','1'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/slam_navigation.launch.py')),launch_arguments=args.items()),
        *[Node(package='tony_slam',executable=name+'.py',parameters=[{'use_sim_time':True}],output='screen')
          for name in ['course_rgbd','course_manipulation']],
        Node(package='tony_slam',executable='full_course_mission.py',condition=IfCondition(LaunchConfiguration('mission')),parameters=[str(share/'config/topological_control.yaml'),
            {'route_file':str(share/'config/topological_route.yaml'),
             'behavior_tree':str(share/'config/topological_navigation.xml'),
             'autostart':ParameterValue(LaunchConfiguration('autostart'),value_type=bool),'use_sim_time':True}],output='screen'),
        Node(package='tony_slam',executable='course_event_scheduler.py',parameters=[{'use_sim_time':True,
            'events_file':str(share/'config/course_events.yaml'),'world_file':str(share/'gazebo/course_world.sdf'),
            'scene_scale_x':ParameterValue(LaunchConfiguration('scene_scale_x'),value_type=float),
            'scene_scale_y':ParameterValue(LaunchConfiguration('scene_scale_y'),value_type=float),
            'enabled':ParameterValue(LaunchConfiguration('events'),value_type=bool)}],output='screen')]

def generate_launch_description():
    defaults=dict(gui='true',rviz='true',map_view='true',autostart='false',events='true',domain_id='205',
        scene_scale_x='1.0',scene_scale_y='1.0',mission='true',robot_x='-1.901803',robot_y='3.055563',robot_yaw='3.141593',gazebo_master_uri='http://127.0.0.1:11387')
    return LaunchDescription([*[DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()],OpaqueFunction(function=setup)])
