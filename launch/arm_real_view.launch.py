"""Local MoveIt/RViz viewer for an already started real-arm SDK and controller."""
from pathlib import Path
import copy,tempfile,yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from tony_slam_arm.real import real_descriptions
from tony_slam_traffic.desktop import native_gui_environment

def setup(context):
    share=Path(get_package_share_directory('tony_slam'));config=share/'config/moveit'
    load=lambda name:yaml.safe_load((config/name).read_text())
    domain=int(LaunchConfiguration('domain_id').perform(context))
    if domain!=129:raise ValueError('This real-arm entry uses dedicated ROS domain129')
    env=native_gui_environment(context.environment);env.update(ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='0')
    desc=real_descriptions((share/'urdf/robot.urdf').read_text(),(share/'urdf/robot.srdf').read_text(),load('initial_positions.yaml'))
    robot={'robot_description':ParameterValue(desc['robot_description'],value_type=str)}
    semantic={'robot_description_semantic':ParameterValue(desc['robot_description_semantic'],value_type=str)}
    limits=load('joint_limits.yaml');limits['default_velocity_scaling_factor']=.15;limits['default_acceleration_scaling_factor']=.15
    for name in ['waist','shoulder','elbow','wrist_angle']:
        limits['joint_limits'][name]['max_velocity']=.5;limits['joint_limits'][name]['max_acceleration']=.3
    # The robot-side proxy owns authorization/cancellation. The actual JTC is
    # still the only interpolator and producer of arm position commands.
    controllers=load('real_moveit_controllers.yaml')
    ompl=load('ompl_planning.yaml');ompl['wrist_test']=copy.deepcopy(ompl['arm'])
    execution=load('trajectory_execution.yaml');execution['trajectory_execution']['allowed_start_tolerance']=0.052359878
    execution['trajectory_execution']['allowed_goal_duration_margin']=4.0
    planning=[robot,semantic,{'robot_description_kinematics':load('kinematics.yaml')},
        {'robot_description_planning':limits},{'planning_pipelines':['ompl'],'default_planning_pipeline':'ompl','ompl':ompl},controllers,execution,{'use_sim_time':False}]
    rviz=yaml.safe_load((share/'rviz/arm_moveit.rviz').read_text())
    rviz['Panels']=[p for p in rviz['Panels'] if p['Class']!='tony_slam/ArmServo']
    rviz['Panels'].insert(0,{'Class':'tony_slam/RealArm','Name':'Real Arm'})
    for display in rviz['Visualization Manager']['Displays']:
        if display['Class']=='moveit_rviz_plugin/MotionPlanning':
            display['Velocity_Scaling_Factor']=.15;display['Acceleration_Scaling_Factor']=.15
    runtime=Path(tempfile.mkdtemp(prefix='tony_arm_real_'));view=runtime/'arm_real.rviz';view.write_text(yaml.safe_dump(rviz))
    return [Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[robot],remappings=[('joint_states','/px100/joint_states')],env=env),
        Node(package='tf2_ros',executable='static_transform_publisher',arguments=['--frame-id','world','--child-frame-id','base_link'],env=env),
        Node(package='moveit_ros_move_group',executable='move_group',parameters=planning,remappings=[('joint_states','/px100/joint_states')],env=env,output='screen'),
        Node(package='rviz2',executable='rviz2',arguments=['-d',str(view)],parameters=planning,remappings=[('joint_states','/px100/joint_states')],env=env,output='screen')]

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('domain_id',default_value='129'),OpaqueFunction(function=setup)])
