"""Real-arm joint trajectory controller; SDK remains a separate process."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    model = Path(LaunchConfiguration('description_file').perform(context)).read_text()
    controller = LaunchConfiguration('controllers_file').perform(context)
    return [Node(package='tony_arm_control', executable='arm_sequential_executor.py', parameters=[{'robot_description': model}],
                 condition=IfCondition(LaunchConfiguration('legacy_sparse_adapter')), output='screen'),
            Node(package='controller_manager', executable='ros2_control_node', namespace='px100',
                 parameters=[{'robot_description': ParameterValue(model, value_type=str), 'use_sim_time': False}, controller], output='screen'),
            Node(package='controller_manager', executable='spawner', output='screen',
                 arguments=['arm_controller', '-c', '/px100/controller_manager', '--controller-manager-timeout', '30'])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('description_file'), DeclareLaunchArgument('controllers_file'),
                              DeclareLaunchArgument('legacy_sparse_adapter', default_value='true'), OpaqueFunction(function=setup)])
