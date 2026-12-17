"""Shared RViz layout for simulation and the remote course console."""
import yaml


def write_course_view(share, root, cfg, *, real, motion, legacy, fixed_field, keepout):
    rviz=yaml.safe_load((share/'rviz/traffic_test.rviz').read_text())
    # This entry has one task owner. Manual point navigation remains available
    # through slam_navigation.launch.py, rather than submitting competing goals.
    rviz['Visualization Manager']['Tools']=[tool for tool in rviz['Visualization Manager']['Tools']
        if tool['Class'] not in ('rviz_default_plugins/PublishPoint','nav2_rviz_plugins/GoalTool')]
    rviz['Panels']=[panel for panel in rviz['Panels']
        if panel['Class']!='nav2_rviz_plugins/Navigation 2']
    displays=rviz['Visualization Manager']['Displays']
    for display in displays:
        if display.get('Name')=='Front Camera':display['Topic']['Value']='/camera_debug/rgb' if real else '/course/perception/image'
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
            # The relay encodes overlays only when someone subscribes.
            for name, topic in [('Bowl Detection', '/course/bowl/image'),
                                ('Marker Detection', '/perception/markers/image')]:
                displays.append({'Class': 'rviz_default_plugins/Image', 'Name': name,
                                 'Enabled': False, 'Topic': {'Value': topic}})
        displays.append({'Class':'rviz_default_plugins/MarkerArray','Name':'Field targets',
                         'Enabled':True,'Topic':{'Value':'/course/field_targets',
                                                 'Durability Policy':'Transient Local'}})
    if real:
        for display in displays:
            if display.get('Name') in ('Front Camera', 'Pickup Camera', 'Bowl Detection', 'Marker Detection'):
                topic = display['Topic']
                topic['Value'] += '/compressed'
                topic.update({'Reliability Policy': 'Best Effort', 'Depth': 1,
                              'History Policy': 'Keep Last', 'Durability Policy': 'Volatile'})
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
    return rviz_file
