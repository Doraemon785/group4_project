"""Load the course, robot colliders and optional simulation sensors."""
import hashlib
import yaml
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from tony_slam_traffic.desktop import native_gui_environment


def _prepare_scene(context):
    share = Path(get_package_share_directory('tony_slam'))
    robot = ET.parse(share / 'urdf' / 'robot.urdf').getroot()
    world_override = LaunchConfiguration('world').perform(context)
    surveyed = IfCondition(LaunchConfiguration('use_surveyed_field')).evaluate(context)
    if surveyed and world_override:
        raise ValueError('A surveyed field must use its map-registered geometry')
    scene_file = 'config/field/real_scene.yaml' if surveyed else 'config/field_scene.yaml'
    field = None if world_override else yaml.safe_load((share / scene_file).read_text())

    dynamic = IfCondition(LaunchConfiguration('dynamic')).evaluate(context)
    mobile_arm = IfCondition(LaunchConfiguration('mobile_arm')).evaluate(context)
    staged = IfCondition(LaunchConfiguration('staged_arm_startup')).evaluate(context)
    arm_execution = LaunchConfiguration('arm_execution').perform(context)
    if arm_execution not in ('sparse_jtc', 'direct_jtc'):
        raise ValueError('arm_execution must be sparse_jtc or direct_jtc')
    arm_nodes = []
    # Static initial-pose presentation: fixed-joint reduction retains massless
    # sensor visuals. Repository joint types remain movable for later control.
    for joint in robot.findall('joint'):
        if dynamic and joint.get('name') in ('left_wheel_joint', 'right_wheel_joint'):
            continue
        joint.set('type', 'fixed')
        for tag in ('axis', 'limit', 'dynamics', 'mimic', 'safety_controller'):
            for element in list(joint.findall(tag)):
                joint.remove(element)
    gazebo = ET.SubElement(robot, 'gazebo')
    ET.SubElement(gazebo, 'static').text = 'false' if dynamic else 'true'
    # RViz resolves package:// mesh URIs; Gazebo's SDF converter needs real paths.
    if mobile_arm:
        if not dynamic: raise ValueError('mobile_arm requires a dynamic base')
        from tony_slam_arm.description import ARM_JOINTS, add_field_arm_states, write_arm_view_params
        from tony_slam_arm.gazebo_pick import GIMBAL_JOINTS, pick_descriptions
        config=yaml.safe_load((share/'config/pick_demo.yaml').read_text())
        if field:
            task = yaml.safe_load((share/'config/field_task.yaml').read_text())
            config['gimbal'] = task['gimbal']
            arm = task['arm']
            config['finger_min'] = arm['squeeze']
            carry = arm['travel']
        else:
            carry = yaml.safe_load((share/'config/full_course.yaml').read_text())['manipulation']['carry_joints']
        config['initial'].update(zip(ARM_JOINTS, carry))
        controls=yaml.safe_load((share/'config/moveit/gazebo_pick_controllers.yaml').read_text())
        controls['/px100/controller_manager']['ros__parameters']['update_rate']=1000
        controls['/px100/joint_state_broadcaster']['ros__parameters']['update_rate']=100
        if field:
            controls['/px100/controller_manager']['ros__parameters']['gimbal_controller'] = {
                'type': 'joint_trajectory_controller/JointTrajectoryController'}
            controls['/px100/gimbal_controller'] = {'ros__parameters': {
                'joints': list(GIMBAL_JOINTS), 'command_interfaces':['position'],
                'state_interfaces':['position','velocity'], 'constraints': {'stopped_velocity_tolerance': 0.0}}}
            # The field task verifies grasp/contact and collision geometry itself.
            # Let JTC return its trajectory result without per-axis error deadlines.
            controls['/px100/arm_controller']['ros__parameters']['constraints'] = {'stopped_velocity_tolerance': 0.0}
            controls['/px100/joint_state_broadcaster']['ros__parameters']['joints'].extend(GIMBAL_JOINTS)
        control_file=Path(tempfile.mkdtemp(prefix='tony_course_control_'))/'controllers.yaml'
        control_file.write_text(yaml.safe_dump(controls))
        descriptions=pick_descriptions((share/'urdf/robot.urdf').read_text(),
            (share/'urdf/robot.srdf').read_text(),config,
            control_file,mobile=True)
        robot=ET.fromstring(descriptions['robot_description'])
        from launch_ros.parameter_descriptions import ParameterValue
        load=lambda f:yaml.safe_load((share/'config/moveit'/f).read_text())
        kinematics = load('kinematics.yaml')
        ompl = load('ompl_planning.yaml')
        planning_description = descriptions['robot_description']
        limits = load('joint_limits.yaml')
        if field:
            # Self-collision checks use the robot geometry itself. Give MoveIt
            # its own base envelope while Gazebo and TF keep the physical URDF.
            planning_robot = ET.fromstring(planning_description)
            cylinder = planning_robot.find("link[@name='base_link']/collision[@name='base_envelope']/geometry/cylinder")
            if cylinder is None:
                raise ValueError('Missing base_envelope cylinder in the field robot description')
            margin = arm['chassis_planning_margin']
            if not 0 <= margin < float('inf'):
                raise ValueError('chassis_planning_margin must be finite and nonnegative')
            cylinder.set('radius', str(float(cylinder.attrib['radius']) + margin))
            cylinder.set('length', str(float(cylinder.attrib['length']) + 2 * margin))
            planning_description = ET.tostring(planning_robot, encoding='unicode')
            # The straight insertion uses both the position and pitch of the TCP.
            kinematics['arm']['position_only_ik'] = False
            # The level pregrasp passes close to the chassis and the workpiece.
            ompl['arm']['longest_valid_segment_fraction'] = .001
            ompl['pick_waist'] = dict(ompl['arm'])
            ompl['pick_wrist'] = dict(ompl['arm'])
            ompl['path_tolerance'] = .002
            semantic = ET.fromstring(descriptions['robot_description_semantic'])
            add_field_arm_states(semantic, arm)
            descriptions['robot_description_semantic'] = ET.tostring(semantic, encoding='unicode')
            write_arm_view_params(LaunchConfiguration('arm_view_params').perform(context),
                                  planning_description, descriptions['robot_description_semantic'],
                                  kinematics, limits)
        sparse = arm_execution == 'sparse_jtc'
        controllers = load('sparse_jtc_moveit_controllers.yaml' if sparse else 'moveit_controllers.yaml')
        if sparse:
            arm_nodes.append(Node(package='tony_slam', executable='arm_sparse_jtc.py',
                                  parameters=[{'use_sim_time': True}], output='screen'))
        else:
            controllers['moveit_simple_controller_manager']['controller_names'] = ['px100/arm_controller']
        arm_nodes += [Node(package='controller_manager',executable='spawner', condition=UnlessCondition(LaunchConfiguration('staged_arm_startup')),
            arguments=['joint_state_broadcaster','arm_controller','left_gripper','right_gripper',
                       *(['gimbal_controller'] if field else []),
                       '-c','/px100/controller_manager','--controller-manager-timeout','90']),
            Node(package='moveit_ros_move_group',executable='move_group',parameters=[
                {'robot_description':ParameterValue(planning_description,value_type=str),
                 'robot_description_semantic':ParameterValue(descriptions['robot_description_semantic'],value_type=str),
                 'robot_description_kinematics':kinematics,
                 'robot_description_planning':limits,
                 'planning_pipelines':['ompl'],'default_planning_pipeline':'ompl',
                 'ompl':ompl, **({'capabilities':'tony_slam/PickPathPreview'} if field else {})},controllers,load('trajectory_execution.yaml'),
                {'use_sim_time':True,'trajectory_execution.allowed_start_tolerance':0. if field else .03,
                 **({'trajectory_execution.execution_duration_monitoring':False} if field else {})}],
                remappings=[('joint_states','/robot_joint_states')],output='screen')]
    if field and mobile_arm and not surveyed:
        fixed_frame = ET.SubElement(robot, 'link', name='front_fixed_optical_frame')
        fixed_joint = ET.SubElement(robot, 'joint', name='front_fixed_camera_tf', type='fixed')
        ET.SubElement(fixed_joint, 'parent', link='base_link')
        ET.SubElement(fixed_joint, 'child', link=fixed_frame.get('name'))
        ET.SubElement(fixed_joint, 'origin', xyz='0.02615 0.0325 0.4149',
                      rpy='-1.5707963267948966 0 -1.5707963267948966')
    # Preserve the ROS description before rewriting meshes for Gazebo.
    robot_ros_description = ET.tostring(robot, encoding='unicode')
    if field and mobile_arm:
        # sdformat drops the moving subtree below two massless fixed links.
        # Compose those fixed translations for SDF while retaining the ROS TF chain.
        yaw_joint = robot.find("joint[@name='pan_tilt_yaw_joint']")
        mount = yaw_joint
        offset = [0., 0., 0.]
        while True:
            origin = mount.find('origin')
            if any(float(value) for value in origin.get('rpy', '0 0 0').split()):
                raise ValueError('Expected unrotated gimbal mount in the canonical URDF')
            offset = [a + float(b) for a, b in zip(offset, origin.get('xyz').split())]
            parent = mount.find('parent').get('link')
            if parent == 'base_link':
                break
            mount = next(joint for joint in robot.findall('joint')
                         if joint.find('child').get('link') == parent)
        yaw_joint.find('parent').set('link', 'base_link')
        yaw_joint.find('origin').set('xyz', ' '.join(map(str, offset)))
    for mesh in robot.iter('mesh'):
        uri = mesh.get('filename', '')
        if uri.startswith('package://tony_slam/'):
            mesh.set('filename', str(share / uri[len('package://tony_slam/'):]))
    for material in robot.iter('material'):
        texture = material.find('texture')
        if texture is not None:
            uri = texture.get('filename', '')
            if uri.startswith('file://') and not Path(uri[7:]).exists():
                material.remove(texture)
                if material.find('color') is None:
                    ET.SubElement(material, 'color', {'rgba': '0.16 0.16 0.16 1'})

    runtime = Path(tempfile.mkdtemp(prefix='tony_slam_gazebo_'))
    robot_path = runtime / 'robot_with_collisions.urdf'
    robot_path.write_text(ET.tostring(robot, encoding='unicode'))
    # Embed the converted robot so it exists on the first simulated frame.
    converted = subprocess.run(['gz', 'sdf', '-p', str(robot_path)],
                               check=True, capture_output=True, text=True, timeout=30)
    model = ET.fromstring(converted.stdout).find('model')
    if model is None:
        raise RuntimeError('Gazebo did not convert the robot model')
    for tag in ('visual', 'collision'):
        before = len(robot.findall(f'link/{tag}'))
        after = len(model.findall(f'link/{tag}'))
        if before != after:
            raise RuntimeError(f'Gazebo dropped {tag} geometry: {before} -> {after}')
    if mobile_arm:
        from tony_slam_arm.gazebo_pick import finish_sdf
        finish_sdf(model,config,fixed_base=False)
    model.set('name', 'tony_slam_robot')
    imu_enabled = IfCondition(LaunchConfiguration('enable_imu')).evaluate(context)
    imu_tf = []
    if imu_enabled:
        # Fixed-joint reduction leaves base_link. Attach at the original IMU
        # mounting transform and publish that same transform for the EKF.
        joint = robot.find("joint[@name='imu_joint']")
        if (joint is None or joint.find('parent').get('link') != 'base_link'
                or joint.find('child').get('link') != 'imu_link'):
            raise ValueError('Expected imu_joint directly between base_link and imu_link')
        origin = joint.find('origin')
        xyz = origin.get('xyz', '0 0 0').split()
        rpy = origin.get('rpy', '0 0 0').split()
        sensor = ET.parse(share / 'gazebo' / 'imu_sensor.sdf').getroot().find('sensor')
        ET.SubElement(sensor, 'pose').text = ' '.join(xyz + rpy)
        model.find("link[@name='base_link']").append(sensor)
        imu_tf = [Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='base_imu_mount_tf', output='screen',
            parameters=[{'use_sim_time': True}],
            arguments=['--x', xyz[0], '--y', xyz[1], '--z', xyz[2],
                       '--roll', rpy[0], '--pitch', rpy[1], '--yaw', rpy[2],
                       '--frame-id', 'base_link', '--child-frame-id', 'imu_link'])]
    if dynamic:
        for plugin in ET.parse(share / 'gazebo' / 'drive_plugins.sdf').getroot().findall('plugin'):
            if plugin.get('filename') == 'libtony_reset_safe_diff_drive.so':
                plugin.set('filename', str(Path(get_package_prefix('tony_slam')) / 'lib' / plugin.get('filename')))
            model.append(plugin)
        laser = ET.parse(share / 'gazebo' / 'laser_sensor.sdf').getroot().find('sensor')
        if mobile_arm or field:
            # Exclude simulated near returns inside the body envelope. The RGB-D
            # source remains responsible for frontal obstacles below scan height.
            laser.find('ray/range/min').text=str(yaml.safe_load(
                (share/'config/full_course.yaml').read_text())['perception']['laser_min_range'])
        model.find("link[@name='base_link']").append(laser)
        camera = ET.parse(share / 'gazebo/front_camera.sdf').getroot().find('sensor')
        if mobile_arm and not field:
            camera.find('camera/image/width').text='320'
            camera.find('camera/image/height').text='240'
        if field and mobile_arm:
            dock_camera = ET.parse(share/'gazebo/front_camera.sdf').getroot().find('sensor')
            dock_camera.set('name', 'dock_rgbd')
            dock_camera.find('pose').text = '.04515 .0325 .0495 0 0 0'
            dock_camera.find('update_rate').text = '12'
            for tag in dock_camera.findall('plugin/ros/remapping'):
                tag.text = tag.text.replace(':=/camera/', ':=/dock_camera/')
            dock_camera.find('plugin/ros/namespace').text = '/dock_camera'
            dock_camera.find('plugin').set('name', 'dock_camera_ros')
            if not surveyed:
                camera.find('plugin/frame_name').text = 'front_fixed_optical_frame'
                model.find("link[@name='base_link']").append(camera)
            model.find("link[@name='pan_tilt_pitch_link']").append(dock_camera)
        else:
            model.find("link[@name='base_link']").append(camera)
        # Low caster sliding friction approximates a passive rolling ball.
        for collision in model.findall('link/collision'):
            if 'front_caster' in collision.get('name', ''):
                surface = ET.SubElement(collision, 'surface')
                ode = ET.SubElement(ET.SubElement(surface, 'friction'), 'ode')
                ET.SubElement(ode, 'mu').text = '0.01'
                ET.SubElement(ode, 'mu2').text = '0.01'
        imu_tf = [Node(package='robot_state_publisher', executable='robot_state_publisher',
                       parameters=[{'use_sim_time': True, 'robot_description': robot_ros_description}],
                       remappings=[('joint_states','/robot_joint_states')] if mobile_arm else [],
                       output='screen'),
                  Node(package='tony_slam',executable='signed_wheel_odometry.py',
                       parameters=[{'use_sim_time':True}],output='screen')]
    pose = model.find('pose')
    if pose is None:
        pose = ET.SubElement(model, 'pose')
    defaults = field['start_pose'] if field else (-1.901803, 3.055563, 0.0178, 3.141593)
    coords = [LaunchConfiguration(f'robot_{axis}').perform(context) or str(value)
              for axis, value in zip(('x', 'y', 'z'), defaults[:3])]
    scale = [float(LaunchConfiguration('scene_scale_'+axis).perform(context)) for axis in ('x','y')]
    if surveyed and scale != [1., 1.]:
        raise ValueError('The surveyed world and fixed map must both have unit scale')
    if not all(0.4 <= value <= 3.0 for value in scale):
        raise ValueError('Scene scales must lie between 0.4 and 3.0')
    coords[:2] = [str(float(value)*factor) for value,factor in zip(coords[:2],scale)]
    yaw = LaunchConfiguration('robot_yaw').perform(context) or str(defaults[3])
    pose.text = ' '.join([*coords, '0', '0', yaw])
    (runtime / 'robot_with_collisions.sdf').write_text(
        ET.tostring(model, encoding='unicode'))

    if field:
        from tony_slam_arm.field_scene import field_world
        tree = field_world(share / 'gazebo/course_world.sdf', field, scale,
                           share / 'meshes/course/workpiece.stl')
    else:
        tree = ET.parse(world_override)
    world = tree.getroot().find('world')
    # Simulator-only variation: robot geometry and sensor calibration stay unchanged.
    for item in world.findall('model') if not field else ():
        item_pose = item.find('pose')
        if item_pose is not None:
            values = item_pose.text.split()
            values[:2] = [str(float(value)*factor) for value,factor in zip(values[:2],scale)]
            item_pose.text = ' '.join(values)
        for size in item.findall('.//geometry/box/size'):
            values = size.text.split()
            values[:2] = [str(float(value)*factor) for value,factor in zip(values[:2],scale)]
            size.text = ' '.join(values)
    if world.find("model[@name='tony_slam_robot']") is not None:
        raise ValueError('The source world already contains tony_slam_robot')
    world.append(model)
    if IfCondition(LaunchConfiguration('camera_debug_markers')).evaluate(context):
        from tony_slam_traffic.props import marker_sdf
        for name, kind, color, xy in (
            ('camera_debug_stop', 'stop', 'red', (-1.69, 1.84)),
            ('camera_debug_red', 'light', 'red', (-1.71, 1.47)),
            ('camera_debug_green', 'light', 'green', (-1.72, 1.18)),
        ):
            marker = ET.fromstring(marker_sdf(name, kind, color, share)).find('model')
            ET.SubElement(marker, 'pose').text = f'{xy[0]} {xy[1]} 0.42 0 0 0'
            world.append(marker)
    if mobile_arm:
        if not field:
            from tony_slam_arm.course_scene import add_workstations
            add_workstations(world,scale)
        # Keep sensor acquisition ahead of physics on software-rendered laptops.
        rate=world.find('physics/real_time_update_rate')
        if rate is None:rate=ET.SubElement(world.find('physics'),'real_time_update_rate')
        rate.text='500'
        solver=world.find('physics/ode/solver')
        if solver is None:
            ode=world.find('physics/ode')
            if ode is None: ode=ET.SubElement(world.find('physics'),'ode')
            solver=ET.SubElement(ode,'solver')
        ET.SubElement(solver,'iters').text='100'
        arm_nodes.append(Node(package='tony_slam',executable='course_robot_state.py',
            parameters=[{'use_sim_time':True, 'payload_half_size':.025 if field else .017,'gimbal':bool(field),
                         'global_full_footprint':bool(field)}],output='screen'))
    traffic_test = IfCondition(LaunchConfiguration('traffic_test')).evaluate(context)
    if traffic_test:
        plugin = ET.SubElement(world, 'plugin', {
            'name': 'traffic_test_state', 'filename': 'libgazebo_ros_state.so'})
        ET.SubElement(ET.SubElement(plugin, 'ros'), 'namespace').text = '/traffic/test/gazebo'
        ET.SubElement(plugin, 'update_rate').text = '10'
        if IfCondition(LaunchConfiguration('initial_stop')).evaluate(context):
            from tony_slam_traffic.props import marker_sdf
            sign = ET.fromstring(marker_sdf('traffic_test_stop_initial','stop','red',share)).find('model')
            x, y = field['traffic_locations']['stop'] if field else (-3.501803, 3.055563)
            ET.SubElement(sign,'pose').text = f'{x*scale[0]} {y*scale[1]} 0.496 0 0 0'
            world.append(sign)
    if world.find('gui') is None:
        gui = ET.SubElement(world, 'gui')
        camera = ET.SubElement(gui, 'camera', {'name': 'course_camera'})
        camera_y = -12.5 if surveyed else -5.5
        ET.SubElement(camera, 'pose').text = (f'0 {camera_y} 7 0 0.91 1.57079632679' if field
                                              else '0 -8.5 10 0 0.85 1.57079632679')
        ET.SubElement(camera, 'view_controller').text = 'orbit'
    if traffic_test:
        ET.SubElement(world.find('gui'), 'plugin', {'name': 'traffic_test_gui_sync',
            'filename': str(Path(get_package_prefix('tony_slam')) / 'lib/libtony_traffic_gui_sync.so')})
    world_path = runtime / 'course_with_robot.world'
    tree.write(world_path, encoding='utf-8', xml_declaration=True)
    # Keep Gazebo transport local instead of advertising the Wi-Fi interface.
    env = {'GAZEBO_IP': '127.0.0.1',
           'GAZEBO_MASTER_URI': LaunchConfiguration('gazebo_master_uri').perform(context),
           'GAZEBO_MODEL_DATABASE_URI': '',
           'GTK_PATH': '', 'GTK_MODULES': '', 'GTK_EXE_PREFIX': ''}
    # Gazebo 11 fetches initial rendering geometry through Ignition /scene_info,
    # independently of the legacy master URI. Shared partitions mix dimensions
    # from one world with poses from another, including server-side cameras.
    env['IGN_PARTITION'] = 'tony_slam_'+hashlib.sha256(
        env['GAZEBO_MASTER_URI'].encode()).hexdigest()[:12]
    process_env = native_gui_environment(context.environment)
    process_env.update(env)
    # gazebo_ros_init supplies the ROS context and /clock for sensor and EKF.
    # The native presentation branch remains available with enable_imu=false.
    server_env = process_env.copy()
    master_library = Path(get_package_prefix('tony_slam')) / 'lib/tony_slam/gazebo_classic'
    if (master_library / 'libgazebo.so.11').is_file():
        previous = server_env.get('LD_LIBRARY_PATH')
        server_env['LD_LIBRARY_PATH'] = str(master_library) + (':' + previous if previous else '')
    server = ['gzserver', *(['--pause'] if staged else []), str(world_path)]
    if imu_enabled:
        server += ['-s', 'libgazebo_ros_init.so']
    if traffic_test:
        server += ['-s', 'libgazebo_ros_factory.so']
    def server_exited(event, context):
        if context.is_shutdown:
            return []
        # Keep the supervised RViz reset button usable even when /clock stops.
        from launch.actions import EmitEvent
        from launch.events import Shutdown
        reason = f'Gazebo server exited with status {event.returncode}. Simulation stopped.'
        status_file = context.environment.get('TONY_GAZEBO_EXIT_FILE')
        if status_file:
            path = Path(status_file)
            pending = path.with_suffix('.tmp')
            pending.write_text(reason)
            pending.replace(path)
            return [LogInfo(msg=reason)]
        return [LogInfo(msg=reason), EmitEvent(event=Shutdown(reason=reason))]

    return imu_tf + arm_nodes + [
        LogInfo(msg=f'Robot at START: {pose.text}; reviewed colliders retained. Runtime scene: {world_path}'),
        LogInfo(msg=f"Gazebo transport: {env['GAZEBO_MASTER_URI']}; Ignition partition: {env['IGN_PARTITION']}"),
        ExecuteProcess(cmd=server, env=server_env, output='screen', on_exit=server_exited),
        ExecuteProcess(cmd=['gzclient'], env=process_env, output='screen',
                       condition=IfCondition(LaunchConfiguration('gui'))),
        TimerAction(period=8.0, actions=[ExecuteProcess(
            cmd=['gz', 'topic', '-p', f"/gazebo/{world.get('name')}/request", '-m',
                 'id: 1 request: "show_collision" data: "tony_slam_robot"'],
            condition=IfCondition(LaunchConfiguration('show_collisions')),
            env=process_env, output='screen')]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_surveyed_field', default_value='false'),
        DeclareLaunchArgument('world', default_value='', description='Optional SDF override for the default field'),
        DeclareLaunchArgument('robot_x', default_value=''),
        DeclareLaunchArgument('robot_y', default_value=''),
        DeclareLaunchArgument('robot_z', default_value=''),
        DeclareLaunchArgument('robot_yaw', default_value=''),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('enable_imu', default_value='false'),
        DeclareLaunchArgument('dynamic', default_value='false'),
        DeclareLaunchArgument('camera_debug_markers', default_value='false'),
        DeclareLaunchArgument('arm_execution', default_value='direct_jtc'),
        DeclareLaunchArgument('arm_view_params', default_value=''),
        DeclareLaunchArgument('staged_arm_startup', default_value='false'),
        DeclareLaunchArgument('mobile_arm', default_value='false'),
        DeclareLaunchArgument('traffic_test', default_value='false'),
        DeclareLaunchArgument('initial_stop', default_value='false'),
        DeclareLaunchArgument('scene_scale_x', default_value='1.0'),
        DeclareLaunchArgument('scene_scale_y', default_value='1.0'),
        DeclareLaunchArgument('gazebo_master_uri', default_value='http://127.0.0.1:11345'),
        DeclareLaunchArgument('show_collisions', default_value='true'),
        OpaqueFunction(function=_prepare_scene),
    ])
