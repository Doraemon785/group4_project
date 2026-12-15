"""Full course with the surveyed field and AMCL, or the original online-mapping simulation."""
from ctypes import c_float
from pathlib import Path
import math,os
import xml.etree.ElementTree as ET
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
from tony_slam_arm.real_course import CAMERA_REMAPS, SIM_GIMBAL_CAMERA_REMAPS, stack, system_time


def setup(context):
    share=Path(get_package_share_directory('tony_slam'))
    real = IfCondition(LaunchConfiguration('real')).evaluate(context)
    motion = IfCondition(LaunchConfiguration('enable_motion')).evaluate(context)
    sim_time = not real
    legacy = IfCondition(LaunchConfiguration('legacy_scene')).evaluate(context)
    fixed_field = real or (not legacy and IfCondition(LaunchConfiguration('use_surveyed_field')).evaluate(context))
    keepout = not legacy and IfCondition(LaunchConfiguration('mission')).evaluate(context)
    domain=int(LaunchConfiguration('domain_id').perform(context))
    if real:
        if legacy or domain != 129:
            raise ValueError('Real course uses three-obstacle topology and domain 129')
        if not IfCondition(LaunchConfiguration('managed_child')).evaluate(context) and keepout:
            return [SetEnvironmentVariable('ROS_DOMAIN_ID', str(domain)),
                    SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '0'),
                    Node(package='tony_slam', executable='traffic_session_manager.py',
                         parameters=[dict(real=True, topology=True, full_course=True, enable_motion=motion,
                                          gui=IfCondition(LaunchConfiguration('gui')).evaluate(context),
                                          rviz=IfCondition(LaunchConfiguration('rviz')).evaluate(context),
                                          map_view=IfCondition(LaunchConfiguration('map_view')).evaluate(context))],
                         output='screen', sigterm_timeout='18', sigkill_timeout='20')]
    elif domain not in (205,206):
        raise ValueError('Full course is isolated to local domains 205/206')
    p=yaml.safe_load((share/'config/nav2_slam.yaml').read_text())
    cfg=yaml.safe_load((share/'config/full_course.yaml').read_text())
    p['planner_server']['ros__parameters']['GridBased']['allow_unknown'] = False
    carry = cfg['manipulation']['carry_joints']
    if not legacy:
        field_task = yaml.safe_load((share/'config/field_task.yaml').read_text())
        navigation = field_task['navigation']
        filtered_scan = '/scan_nav2'
        carry = field_task['arm']['travel']
    positions = dict(zip(ARM_JOINTS, carry))
    positions.update(left_finger=.037,right_finger=-.037)
    poly,_=CollisionModel(share).filter_and_footprint(positions)
    for name in ['global_costmap','local_costmap']:
        cost=p[name][name]['ros__parameters'];cost.pop('robot_radius',None)
        cost['footprint']=str((poly if legacy or name == 'global_costmap' else chassis_footprint()).round(6).tolist())
        cost['plugins']=(['static_layer'] if name=='global_costmap' else [])+['obstacle_layer']
        if not legacy:
            cost['obstacle_layer']['scan']['topic'] = filtered_scan
            if name == 'local_costmap':
                cost['obstacle_layer']['scan']['obstacle_max_range'] = float(navigation['local_laser_mark_range'])
                if navigation['local_denoise']:
                    cost['plugins'].append('denoise_layer')
                    cost['denoise_layer'] = {
                        'plugin': 'nav2_costmap_2d::DenoiseLayer',
                        'minimal_group_size': 2, 'group_connectivity_type': 8}
        if fixed_field and name == 'global_costmap':
            cost['static_layer'].update(map_topic='/map', subscribe_to_updates=False,
                                        footprint_clearing_enabled=False)
            # Laser clearing applies to the obstacle layer. Max composition
            # preserves occupied cells from the surveyed map.
            cost['obstacle_layer']['combination_method'] = 1
            cost['obstacle_layer']['scan']['inf_is_valid'] = True
            if real:
                preferences = (Path(os.environ.get('XDG_CONFIG_HOME', Path.home() / '.config'))
                               / 'tony_slam' / 'lidar_mark_range')
                try:
                    marking_range = float(preferences.read_text())
                except (OSError, ValueError):
                    marking_range = None
                if marking_range is not None and 0.5 <= marking_range <= 10.0:
                    scan = cost['obstacle_layer']['scan']
                    scan['obstacle_max_range'] = marking_range
                    scan['raytrace_max_range'] = max(scan['raytrace_max_range'], marking_range + .5)
        if legacy:
            cost['plugins'].append('depth_layer')
        cost['plugins'].append('inflation_layer')
        if keepout:
            cost['filters'] = ['bowl_keepout']
            cost['bowl_keepout'] = {
                'plugin': 'nav2_costmap_2d::KeepoutFilter',
                'filter_info_topic': f'/course/keepout/{name.split("_", 1)[0]}/info'}
        if legacy:
            inflation_radius = 0.15 if name == 'global_costmap' else 0.075
        elif name == 'local_costmap':
            inflation_radius = float(navigation['local_inflation_radius'])
        else:
            # StaticLayer reads float32 map resolution.
            # Nav2 rounds radius/resolution up, so use the smaller representation.
            resolution = cost['resolution']
            inflation_radius = min(resolution, c_float(resolution).value)
        cost['inflation_layer']={'plugin':'nav2_costmap_2d::InflationLayer',
            'inflation_radius':inflation_radius,'cost_scaling_factor':5.}
        if name == 'global_costmap' and not legacy:
            # The bowl mask already includes the full measured robot radius. Apply
            # it after expanding the SLAM/scan/inflation costs to avoid counting it twice.
            cost.setdefault('filters', []).insert(0, 'envelope_clearance')
            cost['envelope_clearance'] = {
                'plugin': 'tony_slam::EnvelopeClearanceLayer',
                'expand_into_unknown': False}
        if name == 'global_costmap' and fixed_field and not legacy:
            # Static costs receive the normal inflation and full envelope first.
            # The laser plugin raytraces separately, adds the same hard clearance
            # only within the moving scope, and leaves the bowl filter unchanged.
            cost['filters'].remove('envelope_clearance')
            cost['plugins'] = ['static_layer', 'inflation_layer', 'envelope_clearance', 'obstacle_layer']
            cost['obstacle_layer'].update(
                plugin='tony_slam::ScopedObstacleLayer',
                active_radius=float(navigation['global_live_laser_radius']),
                upstream_inflation_radius=inflation_radius)
        cost['depth_layer']={'plugin':'nav2_costmap_2d::VoxelLayer','enabled':True,'publish_voxel_map':True,
            'origin_z':0.,'z_resolution':.05,'z_voxels':16,'max_obstacle_height':.8,'mark_threshold':0,
            'observation_sources':'depth_mark depth_clear',
            'depth_mark':{'topic':'/course/depth/obstacles','data_type':'PointCloud2',
                'marking':True,'clearing':False,'min_obstacle_height':cfg['perception']['min_obstacle_height'] if legacy else .02,'max_obstacle_height':cfg['perception']['max_obstacle_height'],
                'obstacle_min_range':.08,'obstacle_max_range':3.},
            'depth_clear':{'topic':'/course/depth/obstacles','data_type':'PointCloud2',
                'marking':False,'clearing':True,'min_obstacle_height':-10.,'max_obstacle_height':10.,
                'raytrace_min_range':.05,'raytrace_max_range':3.5}}
    if not legacy:
        p['planner_server']['ros__parameters']['GridBased'].update(
            plugin='tony_slam/StrictSmac2D', tolerance=0.0)
        p['bt_navigator']['ros__parameters']['plugin_lib_names'].append('tony_course_requests_bt')
        # All navigation goals use the same Nav2 planning and recovery tree.
        p['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(
            share/'config/field/station_navigation.xml')
        controller = p['controller_server']['ros__parameters']
        controller['general_goal_checker']['xy_goal_tolerance'] = field_task['docking']['pick_handoff_position_tolerance']
        controller['progress_checker'] = {'plugin':'tony_slam::CourseProgressChecker'}
        docking = field_task['docking']
        controller['goal_checker_plugins'].extend(['return_goal_checker', 'pickup_view_goal_checker'])
        controller['return_goal_checker'] = dict(controller['general_goal_checker'],
            plugin='nav2_controller::SimpleGoalChecker', stateful=False,
            xy_goal_tolerance=docking['return_xy_tolerance'],
            yaw_goal_tolerance=math.radians(docking['return_yaw_tolerance_deg']))
        controller['pickup_view_goal_checker'] = dict(controller['return_goal_checker'],
            xy_goal_tolerance=docking['pickup_view_xy_tolerance'],
            yaw_goal_tolerance=math.radians(docking['pickup_view_yaw_tolerance_deg']))
        # Both pickup and placement use pickup_handoff.xml and this checker.
        controller['goal_checker_plugins'].append('pickup_handoff_goal_checker')
        controller['pickup_handoff_goal_checker'] = dict(controller['return_goal_checker'],
            stateful=True, xy_goal_tolerance=field_task['docking']['pick_handoff_position_tolerance'],
            yaw_goal_tolerance=field_task['docking'][
                'pick_handoff_nav_yaw_tolerance' if real else 'pick_handoff_yaw_tolerance'])
        controller['general_goal_checker'] = {'plugin':'nav2_controller::PositionGoalChecker',
                                              'xy_goal_tolerance':controller['general_goal_checker']['xy_goal_tolerance']}
        controller['failure_tolerance'] = 0.0
    follow=p['controller_server']['ros__parameters']['FollowPath'];follow['desired_linear_vel']=.12;follow['approach_velocity_scaling_dist']=.25
    p.pop('velocity_smoother', None)
    root=Path(tempfile.mkdtemp(prefix='tony_full_course_'));nav=root/'nav2.yaml'
    if real:
        system_time(p)
    if fixed_field:
        amcl = yaml.safe_load((share/'config/field/real_localization.yaml').read_text())['amcl']['ros__parameters']
        follow.update(plugin='tony_slam::TimeCheckedRPP', localization_tf_stamp_lead=amcl['transform_tolerance'])
        bt = ET.parse(share/'config/field/station_navigation.xml')
        bt.find('.//CoursePathStillFree').set('allow_unknown', str(
            p['planner_server']['ros__parameters']['GridBased']['allow_unknown']).lower())
        bt.find('.//CourseFollowPath').set('latest_goal_tf', 'true')
        real_bt = root/'station_navigation.xml'
        bt.write(real_bt, encoding='unicode')
        p['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(real_bt)
    if not legacy:
        inflation = p['local_costmap']['local_costmap']['ros__parameters']['inflation_layer']
        # Humble's default regulation floor (0.25 m/s) exceeds both course speeds.
        follow.update(cost_scaling_dist=inflation['inflation_radius'],
                      inflation_cost_scaling_factor=inflation['cost_scaling_factor'],
                      regulated_linear_scaling_min_speed=follow['min_approach_linear_velocity'])
        controller['controller_plugins'].append('PickupFollowPath')
        controller['PickupFollowPath'] = dict(follow, desired_linear_vel=.065,
            min_approach_linear_velocity=.018, regulated_linear_scaling_min_speed=.018,
            rotate_to_heading_angular_vel=.20)
    return_bt = root/'return_to_start.xml'
    pickup_view_bt = root/'pickup_view.xml'
    pickup_handoff_bt = root/'pickup_handoff.xml'
    if not legacy:
        tree = ET.parse(p['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'])
        tree.find('.//CourseFollowPath').set('goal_checker_id', 'return_goal_checker')
        tree.write(return_bt, encoding='unicode')
        pickup_follow = tree.find('.//CourseFollowPath')
        pickup_follow.set('goal_checker_id', 'pickup_view_goal_checker')
        tree.write(pickup_view_bt, encoding='unicode')
        pickup_follow.set('goal_checker_id', 'pickup_handoff_goal_checker')
        pickup_follow.set('controller_id', 'PickupFollowPath')
        for request in tree.findall('.//CourseComputePathToPose'):
            request.set('exact_goal', 'true')
        tree.write(pickup_handoff_bt, encoding='unicode')
    nav.write_text(yaml.safe_dump(p))
    rviz=yaml.safe_load((share/'rviz/traffic_test.rviz').read_text())
    # This entry has one task owner. Manual point navigation remains available
    # through slam_navigation.launch.py, rather than submitting competing goals.
    rviz['Visualization Manager']['Tools']=[tool for tool in rviz['Visualization Manager']['Tools']
        if tool['Class'] not in ('rviz_default_plugins/PublishPoint','nav2_rviz_plugins/GoalTool')]
    rviz['Panels']=[panel for panel in rviz['Panels']
        if panel['Class']!='nav2_rviz_plugins/Navigation 2']
    displays=rviz['Visualization Manager']['Displays']
    for display in displays:
        if display.get('Name')=='Front Camera':display['Topic']['Value']='/perception/markers/image' if real else '/course/perception/image'
        if display.get('Name')=='Projected robot footprint':display['Topic']['Value']='/course/footprint_stamped'
    displays.append({'Class':'rviz_default_plugins/PointCloud2','Name':'RGB-D low obstacles',
        'Enabled':False,'Style':'Points','Size (Pixels)':2,'Color Transformer':'AxisColor',
        'Topic':{'Value':'/course/depth/obstacles','Reliability Policy':'Reliable','Durability Policy':'Volatile','Depth':2}})
    if not legacy:
        arm_view = yaml.safe_load((share/'rviz/arm_moveit.rviz').read_text())
        planning_display = next(d for d in arm_view['Visualization Manager']['Displays']
                                if d['Class'] == 'moveit_rviz_plugin/MotionPlanning')
        if real:
            planning_display['Class'] = 'tony_slam/CourseMotionPlanning'
        scaling = cfg['manipulation']['velocity_scaling']
        planning_display.update(Velocity_Scaling_Factor=scaling, Acceleration_Scaling_Factor=scaling)
        displays.append(planning_display)
        rviz['Visualization Manager']['Tools'].append({'Class': 'rviz_default_plugins/Interact'})
        if real and motion:
            rviz['Panels'].append({'Class': 'tony_slam/ArmDirectSlider', 'Name': '机械臂调试'})
        displays.append({'Class': 'rviz_default_plugins/Image', 'Name': 'Station square',
                         'Enabled': False, 'Topic': {'Value': '/course/perception/image',
                                                      'Reliability Policy': 'Best Effort'}})
        displays.append({'Class': 'rviz_default_plugins/Image', 'Name': 'Pickup Camera',
                         'Enabled': True, 'Topic': {'Value': '/course/grasp/image',
                                                     'Reliability Policy': 'Best Effort'}})
        if real:
            displays.append({'Class': 'rviz_default_plugins/Image', 'Name': 'Bowl Detection',
                             'Enabled': True, 'Topic': {'Value': '/course/bowl/image',
                                                        'Reliability Policy': 'Best Effort'}})
        displays.append({'Class':'rviz_default_plugins/MarkerArray','Name':'Field targets',
                         'Enabled':True,'Topic':{'Value':'/course/field_targets',
                                                 'Durability Policy':'Transient Local'}})
    if real:
        rviz['Visualization Manager']['Tools'] = [t for t in rviz['Visualization Manager']['Tools']
                                                   if not t['Class'].startswith('tony_slam/')]
    if fixed_field:
        rviz['Visualization Manager']['Tools'].append({'Class': 'rviz_default_plugins/SetInitialPose',
                                                       'Topic': {'Value': '/initialpose'}})
        fixed_view = yaml.safe_load((share/'rviz/real_field.rviz').read_text())
        displays[1:1] = fixed_view['Visualization Manager']['Displays']
    if keepout:
        displays.append({'Class': 'rviz_default_plugins/Map', 'Name': 'Global Bowl Keepout',
                         'Enabled': True, 'Alpha': .45, 'Color Scheme': 'costmap',
                         'Topic': {'Value': '/course/keepout/global/mask',
                                   'Durability Policy': 'Transient Local'}})
    rviz_file=root/'full_course.rviz';rviz_file.write_text(yaml.safe_dump(rviz))
    args={k:LaunchConfiguration(k) for k in ['gui','rviz','map_view','scene_scale_x','scene_scale_y','gazebo_master_uri','robot_x','robot_y','robot_yaw']}
    args.update(mobile_arm='true',traffic_test='true',initial_stop='false',nav2_params=str(nav),
                rviz_config=str(rviz_file),use_surveyed_field=str(fixed_field).lower(),world=str(share/'gazebo/course_world.sdf') if legacy else '',
                stop_clear_seconds='0.5' if legacy else '0.0')
    gazebo_args = {k:args[k] for k in ('gui','world','use_surveyed_field','mobile_arm','traffic_test','initial_stop',
                   'gazebo_master_uri','scene_scale_x','scene_scale_y','robot_x','robot_y','robot_yaw')}
    gazebo_args.update(dynamic='true', enable_imu='true', show_collisions='false', staged_arm_startup='true',
                       arm_execution=LaunchConfiguration('arm_execution'))
    arm_view_params = str(root/'arm_view.yaml') if not legacy and IfCondition(
        LaunchConfiguration('rviz')).evaluate(context) else ''
    args['arm_view_params'] = gazebo_args['arm_view_params'] = arm_view_params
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
    args.update(start_gazebo='false', real=str(real).lower(), enable_motion=str(motion).lower(),
                sim_native_turn=str(not real and keepout).lower(), traffic_signals='false')
    if real:
        args['traffic_test'] = 'false'
    station_camera_remaps = (CAMERA_REMAPS if real else
                             SIM_GIMBAL_CAMERA_REMAPS if fixed_field else [])
    course_nodes = [
        *([Node(package='laser_filters', executable='scan_to_scan_filter_chain',
                name='course_scan_filter', output='screen', respawn=True, respawn_delay=1.0,
                parameters=[str(share/'config/field/nav2_scan.yaml'),
                            {'use_sim_time': sim_time,
                             'filter1.params.max_range': float(navigation['local_laser_mark_range'])}],
                remappings=[('scan', '/scan'), ('scan_filtered', filtered_scan)])] if not legacy else []),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/slam_navigation.launch.py')),launch_arguments=args.items()),
        Node(package='tony_slam',executable='course_rgbd.py',
             parameters=[{'use_sim_time':sim_time,'field_task':not legacy,'real':real,'surveyed_field':fixed_field}],
             remappings=station_camera_remaps,output='screen'),
        Node(package='tony_slam',executable='course_manipulation.py',
             parameters=[{'use_sim_time':sim_time,'field_task':not legacy,'visual_grasp':keepout,
                          'real':real,'surveyed_field':fixed_field,'enable_motion':motion if real else True}],output='screen'),
        *([Node(package='tony_slam',executable='course_gimbal.py',
                parameters=[{'use_sim_time':sim_time,'real':real,'surveyed_field':fixed_field,'enable_motion':motion if real else True}],
                remappings=CAMERA_REMAPS if real else [],output='screen')] if not legacy else []),
        Node(package='tony_slam',executable='full_course_mission.py',condition=IfCondition(LaunchConfiguration('mission')),parameters=[str(share/'config/topological_control.yaml'),
            {'route_file':str(share/'config'/('topological_route.yaml' if legacy else 'field_topological_route.yaml')),
             'tracking_tf_tolerance':p['local_costmap']['local_costmap']['ros__parameters']['transform_tolerance'],
             'tracking_stamp_lead':amcl['transform_tolerance'] if fixed_field else 0.,
             'use_fixed_start':real,
             'landmarks_file':str(share/'maps/real_field_landmarks.yaml') if fixed_field else '',
             'return_behavior_tree':str(return_bt) if not legacy else '',
             'pickup_view_tree':str(pickup_view_bt) if not legacy else '',
             'pickup_handoff_tree':str(pickup_handoff_bt) if not legacy else '',
             'arrival_xy_tolerance':p['controller_server']['ros__parameters']['general_goal_checker']['xy_goal_tolerance'],
             'global_footprint_padding':p['global_costmap']['global_costmap']['ros__parameters']['footprint_padding'],
             'autostart':False if real else ParameterValue(LaunchConfiguration('autostart'),value_type=bool),
             'use_sim_time':sim_time,'real':real,'surveyed_field':fixed_field,'enable_motion':motion if real else True}],output='screen'),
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

    tf_environment = [SetEnvironmentVariable(k, v) for k, v in course_tf_environment().items()]
    if real:
        return [*tf_environment, SetEnvironmentVariable('ROS_DOMAIN_ID','129'), SetEnvironmentVariable('ROS_LOCALHOST_ONLY','0'),
                *stack(share, motion, arm_view_params), *course_nodes]
    return [*tf_environment,
            SetEnvironmentVariable('ROS_DOMAIN_ID',str(domain)),SetEnvironmentVariable('ROS_LOCALHOST_ONLY','1'),
            RegisterEventHandler(OnProcessExit(target_action=startup, on_exit=controllers_started)),
            gazebo, startup]


def generate_launch_description():
    defaults=dict(real='false',enable_motion='false',gui='true',rviz='true',map_view='true',autostart='false',events='true',domain_id='205',
        scene_scale_x='1.0',scene_scale_y='1.0',mission='true',robot_x='',robot_y='',robot_yaw='',
        legacy_scene='false',use_surveyed_field='true',arm_execution='sparse_jtc',gazebo_master_uri='http://127.0.0.1:11387',
        managed_child='false')
    return LaunchDescription([*[DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()],OpaqueFunction(function=setup)])
