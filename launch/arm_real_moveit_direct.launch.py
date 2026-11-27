"""MoveIt joint goal planning, directly connected to the real JTC action."""
from pathlib import Path
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from tony_slam_arm.real import real_descriptions
from tony_slam_traffic.desktop import native_gui_environment


def setup(context):
    if LaunchConfiguration('domain_id').perform(context) != '129':
        raise ValueError('Real robot uses domain 129')
    share = Path(get_package_share_directory('tony_slam'))
    config = share/'config/moveit'
    load = lambda n: yaml.safe_load((config/n).read_text())
    desc = real_descriptions((share/'urdf/robot.urdf').read_text(), (share/'urdf/robot.srdf').read_text(), load('initial_positions.yaml'))
    robot = {'robot_description': ParameterValue(desc['robot_description'],value_type=str)}
    semantic = {'robot_description_semantic': ParameterValue(desc['robot_description_semantic'],value_type=str)}
    limits = load('joint_limits.yaml')
    execution = load('trajectory_execution.yaml')
    execution['trajectory_execution']['allowed_start_tolerance'] = 0.0
    execution['trajectory_execution']['execution_duration_monitoring'] = False
    execution_mode = LaunchConfiguration('arm_execution').perform(context)
    if execution_mode not in ('legacy', 'sparse_jtc'):
        raise ValueError('arm_execution must be legacy or sparse_jtc')
    timed = execution_mode == 'sparse_jtc'
    if timed and LaunchConfiguration('sequential').perform(context).lower() != 'true':
        raise ValueError('sparse_jtc requires sequential:=true')
    controller_file = ('sparse_jtc_moveit_controllers.yaml' if timed else
                       'sequential_moveit_controllers.yaml' if LaunchConfiguration('sequential').perform(context).lower() == 'true'
                       else 'direct_moveit_controllers.yaml')
    planning = [robot, semantic, {'robot_description_kinematics':load('kinematics.yaml')},
                {'robot_description_planning':limits}, {'planning_pipelines':['ompl'], 'default_planning_pipeline':'ompl', 'ompl':load('ompl_planning.yaml')},
                load(controller_file), execution, {'use_sim_time':False}]
    env=native_gui_environment(context.environment);env.update(ROS_DOMAIN_ID='129',ROS_LOCALHOST_ONLY='0')
    view=yaml.safe_load((share/'rviz/arm_moveit.rviz').read_text())
    view['Panels']=[p for p in view['Panels'] if p['Class']!='tony_slam/ArmServo']
    view['Panels'].insert(0, {'Class':'tony_slam/ArmDirectSlider', 'Name':'机械臂调试'})
    runtime=Path(tempfile.mkdtemp(prefix='tony_arm_moveit_direct_')); path=runtime/'view.rviz';path.write_text(yaml.safe_dump(view))
    # Share the busy signal with the existing real-arm control-mode manager.
    timed_nodes = [Node(package='tony_slam', executable='arm_sparse_jtc.py', env=env,
                        remappings=[('/arm_sparse_jtc/active', '/arm_debug/sequential_active')],
                        output='screen')] if timed else []
    return [*timed_nodes, Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[robot],remappings=[('joint_states','/px100/joint_states')],env=env),
            Node(package='tf2_ros',executable='static_transform_publisher',arguments=['--frame-id','world','--child-frame-id','base_link'],env=env),
            Node(package='moveit_ros_move_group',executable='move_group',parameters=planning,remappings=[('joint_states','/px100/joint_states')],env=env,output='screen'),
            Node(package='rviz2',executable='rviz2',arguments=['-d',str(path)],parameters=planning,remappings=[('joint_states','/px100/joint_states')],env=env,output='screen')]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('domain_id',default_value='129'),DeclareLaunchArgument('sequential',default_value='true'),
                              DeclareLaunchArgument('arm_execution', default_value='legacy'),OpaqueFunction(function=setup)])
