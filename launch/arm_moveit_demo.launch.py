"""Whole-robot MoveIt planning, fixed base and ros2_control Mock hardware only."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

from tony_slam_arm.description import mock_descriptions
from tony_slam_traffic.desktop import native_gui_environment


def _setup(context):
    share = Path(get_package_share_directory('tony_slam'))
    config = share / 'config' / 'moveit'
    domain = int(LaunchConfiguration('domain_id').perform(context))
    if not 1 <= domain <= 232 or domain == 29:
        raise ValueError('Mock demo requires an isolated domain, 1..232 excluding robot domain29')
    env = native_gui_environment()
    env.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1')
    def load(name):
        return yaml.safe_load((config / name).read_text())
    descriptions = mock_descriptions((share/'urdf/robot.urdf').read_text(),
                                    (share/'urdf/robot.srdf').read_text(),
                                    load('initial_positions.yaml'))
    # XML must be passed as a string, never interpreted as a YAML scalar.
    robot = {'robot_description': ParameterValue(descriptions['robot_description'], value_type=str)}
    semantic = {'robot_description_semantic': ParameterValue(
        descriptions['robot_description_semantic'], value_type=str)}
    planning = [robot, semantic,
                {'robot_description_kinematics': load('kinematics.yaml')},
                {'robot_description_planning': load('joint_limits.yaml')},
                {'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl',
                 'ompl': load('ompl_planning.yaml')},
                load('moveit_controllers.yaml'), load('trajectory_execution.yaml'),
                {'use_sim_time': False}]
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[robot, {'use_sim_time': False}],
             remappings=[('joint_states', '/px100/joint_states')], env=env, output='screen'),
        Node(package='tf2_ros', executable='static_transform_publisher', name='arm_mock_world',
             arguments=['--frame-id', 'world', '--child-frame-id', 'base_link'],
             env=env, output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             namespace='px100', parameters=[robot, str(config/'ros2_controllers.yaml')],
             env=env, output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', 'arm_controller', 'gripper_controller',
                        '--controller-manager', '/px100/controller_manager',
                        '--controller-manager-timeout', '30'], env=env, output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=['servo_controller', '--inactive', '--controller-manager',
                        '/px100/controller_manager', '--controller-manager-timeout', '30'],
             env=env, output='screen'),
        Node(package='moveit_ros_move_group', executable='move_group',
             parameters=planning, remappings=[('joint_states', '/px100/joint_states')],
             env=env, output='screen'),
        Node(package='tony_slam', executable='arm_servo_bridge', name='arm_servo',
             parameters=[robot, semantic,
                         {'robot_description_kinematics': load('kinematics.yaml')},
                         {'robot_description_planning': load('joint_limits.yaml')},
                         {'moveit_servo': load('servo.yaml')},
                         {'saved_poses_file': LaunchConfiguration('saved_poses_file')}],
             env=env, output='screen'),
    ]
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', name='arm_mock_rviz',
                          arguments=['-d', str(share/'rviz/arm_moveit.rviz')],
                          parameters=planning, remappings=[('joint_states', '/px100/joint_states')],
                          env=env, output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('saved_poses_file', default_value=str(
            Path.home()/'.local/share/tony_slam/mock_arm_poses.yaml')),
        DeclareLaunchArgument('domain_id', default_value='201',
                              description='Local-only Mock ROS domain; never robot129 domain29'),
        OpaqueFunction(function=_setup),
    ])
