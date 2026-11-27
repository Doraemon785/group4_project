"""Online SLAM course with RGB-D workstations, physical pick/place and parking."""
from pathlib import Path
import tempfile,yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription,OpaqueFunction,SetEnvironmentVariable
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from tony_slam_arm.description import ARM_JOINTS
from tony_slam_arm.geometry import CollisionModel,chassis_footprint
from tony_slam_arm.dependencies import course_tf_environment


def setup(context):
    share=Path(get_package_share_directory('tony_slam'))
    legacy = IfCondition(LaunchConfiguration('legacy_scene')).evaluate(context)
    keepout = not legacy and IfCondition(LaunchConfiguration('mission')).evaluate(context)
    domain=int(LaunchConfiguration('domain_id').perform(context))
    if domain not in (205,206):raise ValueError('Full course is isolated to local domains205/206')
    p=yaml.safe_load((share/'config/nav2_slam.yaml').read_text())
    cfg=yaml.safe_load((share/'config/full_course.yaml').read_text())
    carry = cfg['manipulation']['carry_joints']
    if not legacy:
        field_arm = yaml.safe_load((share/'config/field_task.yaml').read_text())['arm']
        carry = field_arm['travel']
    positions = dict(zip(ARM_JOINTS, carry))
    positions.update(left_finger=.037,right_finger=-.037)
    poly,_=CollisionModel(share).filter_and_footprint(positions)
    for name in ['global_costmap','local_costmap']:
        cost=p[name][name]['ros__parameters'];cost.pop('robot_radius',None)
        cost['footprint']=str((poly if legacy or name == 'global_costmap' else chassis_footprint()).round(6).tolist())
        cost['plugins']=(['static_layer'] if name=='global_costmap' else [])+['obstacle_layer']
        if legacy:
            cost['plugins'].append('depth_layer')
        cost['plugins'].append('inflation_layer')
        if keepout:
            cost['filters'] = ['bowl_keepout']
            cost['bowl_keepout'] = {
                'plugin': 'nav2_costmap_2d::KeepoutFilter',
                'filter_info_topic': f'/course/keepout/{name.split("_", 1)[0]}/info'}
        cost['inflation_layer']={'plugin':'nav2_costmap_2d::InflationLayer',
            'inflation_radius':0.15 if name=='global_costmap' else 0.075,'cost_scaling_factor':5.}
        if name == 'global_costmap' and not legacy:
            # The bowl mask already includes the full measured robot radius. Apply
            # it after expanding the SLAM/scan/inflation costs to avoid counting it twice.
            cost.setdefault('filters', []).insert(0, 'envelope_clearance')
            cost['envelope_clearance'] = {
                'plugin': 'tony_slam::EnvelopeClearanceLayer'}
        cost['depth_layer']={'plugin':'nav2_costmap_2d::VoxelLayer','enabled':True,'publish_voxel_map':True,
            'origin_z':0.,'z_resolution':.05,'z_voxels':16,'max_obstacle_height':.8,'mark_threshold':0,
            'observation_sources':'depth_mark depth_clear',
            'depth_mark':{'topic':'/course/depth/obstacles','data_type':'PointCloud2',
                'marking':True,'clearing':False,'min_obstacle_height':cfg['perception']['min_obstacle_height'] if legacy else .02,'max_obstacle_height':cfg['perception']['max_obstacle_height'],
                'obstacle_min_range':.08,'obstacle_max_range':3.},
            'depth_clear':{'topic':'/course/depth/obstacles','data_type':'PointCloud2',
                'marking':False,'clearing':True,'min_obstacle_height':-10.,'max_obstacle_height':10.,
                'raytrace_min_range':.05,'raytrace_max_range':3.5}}
    p['planner_server']['ros__parameters']['GridBased']['allow_unknown']=False
    if not legacy:
        p['planner_server']['ros__parameters']['GridBased'].update(
            plugin='tony_slam/StrictSmac2D', tolerance=0.0)
        p['bt_navigator']['ros__parameters']['plugin_lib_names'].append('tony_course_requests_bt')
        # All navigation goals use the same Nav2 planning and recovery tree.
        p['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(
            share/'config/field/station_navigation.xml')
        controller = p['controller_server']['ros__parameters']
        controller['progress_checker'] = {'plugin':'tony_slam::CourseProgressChecker'}
        controller['general_goal_checker'] = {'plugin':'nav2_controller::PositionGoalChecker',
                                              'xy_goal_tolerance':controller['general_goal_checker']['xy_goal_tolerance']}
        controller['failure_tolerance'] = 0.0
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
    if not legacy:
        displays.append({'Class': 'rviz_default_plugins/Image', 'Name': 'Pickup Camera',
                         'Enabled': True, 'Topic': {'Value': '/course/grasp/image',
                                                     'Reliability Policy': 'Best Effort'}})
        displays.append({'Class':'rviz_default_plugins/MarkerArray','Name':'Field targets',
                         'Enabled':True,'Topic':{'Value':'/course/field_targets',
                                                 'Durability Policy':'Transient Local'}})
    if keepout:
        displays.append({'Class': 'rviz_default_plugins/Map', 'Name': 'Global Bowl Keepout',
                         'Enabled': True, 'Alpha': .45, 'Color Scheme': 'costmap',
                         'Topic': {'Value': '/course/keepout/global/mask',
                                   'Durability Policy': 'Transient Local'}})
    rviz_file=root/'full_course.rviz';rviz_file.write_text(yaml.safe_dump(rviz))
    args={k:LaunchConfiguration(k) for k in ['gui','rviz','map_view','scene_scale_x','scene_scale_y','gazebo_master_uri','robot_x','robot_y','robot_yaw']}
    args.update(mobile_arm='true',traffic_test='true',initial_stop='false',nav2_params=str(nav),
                rviz_config=str(rviz_file),world=str(share/'gazebo/course_world.sdf') if legacy else '',
                stop_clear_seconds='0.5' if legacy else '0.0')
    gazebo_args = {k:args[k] for k in ('gui','world','mobile_arm','traffic_test','initial_stop',
                   'gazebo_master_uri','scene_scale_x','scene_scale_y','robot_x','robot_y','robot_yaw')}
    gazebo_args.update(dynamic='true', enable_imu='true', show_collisions='false', staged_arm_startup='true',
                       arm_execution=LaunchConfiguration('arm_execution'))
    gazebo = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/gazebo_course.launch.py')),
                                      launch_arguments=gazebo_args.items())
    initial_tolerances = yaml.safe_load((share/'config/moveit/gazebo_pick_controllers.yaml').read_text())[
        '/px100/arm_controller']['ros__parameters']['constraints']
    startup = Node(package='tony_slam', executable='course_controller_startup.py',
                   arguments=['--arm', *map(str, carry),
                              '--tolerances', *[str(initial_tolerances[joint]['goal']) for joint in ARM_JOINTS],
                              *([] if legacy else ['--gimbal'])],
                   additional_env={'GAZEBO_MASTER_URI':LaunchConfiguration('gazebo_master_uri'),
                                   'GAZEBO_IP':'127.0.0.1', 'ROS_LOCALHOST_ONLY':'0',
                                   'FASTRTPS_DEFAULT_PROFILES_FILE':str(share/'config/field/startup_udp.xml')},
                   output='screen')
    args['start_gazebo'] = 'false'
    course_nodes = [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/slam_navigation.launch.py')),launch_arguments=args.items()),
        Node(package='tony_slam',executable='course_rgbd.py',
             parameters=[{'use_sim_time':True,'field_task':not legacy}],output='screen'),
        Node(package='tony_slam',executable='course_manipulation.py',
             parameters=[{'use_sim_time':True,'field_task':not legacy,'visual_grasp':keepout}],output='screen'),
        *([Node(package='tony_slam',executable='course_gimbal.py',
                parameters=[{'use_sim_time':True}],output='screen')] if not legacy else []),
        Node(package='tony_slam',executable='full_course_mission.py',condition=IfCondition(LaunchConfiguration('mission')),parameters=[str(share/'config/topological_control.yaml'),
            {'route_file':str(share/'config'/('topological_route.yaml' if legacy else 'field_topological_route.yaml')),
             'global_footprint_padding':p['global_costmap']['global_costmap']['ros__parameters']['footprint_padding'],
             'autostart':ParameterValue(LaunchConfiguration('autostart'),value_type=bool),'use_sim_time':True}],output='screen'),
        *([Node(package='tony_slam',executable='course_event_scheduler.py',parameters=[{'use_sim_time':True,
            'events_file':str(share/'config/course_events.yaml'),'world_file':str(share/'gazebo/course_world.sdf'),
            'scene_scale_x':ParameterValue(LaunchConfiguration('scene_scale_x'),value_type=float),
            'scene_scale_y':ParameterValue(LaunchConfiguration('scene_scale_y'),value_type=float),
            'enabled':ParameterValue(LaunchConfiguration('events'),value_type=bool)}],output='screen')] if legacy else [])]

    def controllers_started(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            raise RuntimeError(f'Course startup failed (controller setup exit {event.returncode}); see startup log')
        return course_nodes

    return [*[SetEnvironmentVariable(k,v) for k,v in course_tf_environment().items()],
            SetEnvironmentVariable('ROS_DOMAIN_ID',str(domain)),SetEnvironmentVariable('ROS_LOCALHOST_ONLY','1'),
            RegisterEventHandler(OnProcessExit(target_action=startup, on_exit=controllers_started)),
            gazebo, startup]


def generate_launch_description():
    defaults=dict(gui='true',rviz='true',map_view='true',autostart='false',events='true',domain_id='205',
        scene_scale_x='1.0',scene_scale_y='1.0',mission='true',robot_x='',robot_y='',robot_yaw='',
        legacy_scene='false',arm_execution='sparse_jtc',gazebo_master_uri='http://127.0.0.1:11387')
    return LaunchDescription([*[DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()],OpaqueFunction(function=setup)])
