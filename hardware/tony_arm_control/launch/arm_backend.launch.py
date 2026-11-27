"""SDK read-only startup plus the four-joint ros2_control execution interface."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction,SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

def setup(context):
    share=Path(get_package_share_directory('tony_arm_control'))
    model=ParameterValue(Path(LaunchConfiguration('description_file').perform(context)).read_text(),value_type=str)
    controllers=LaunchConfiguration('controllers_file').perform(context)
    motors=Path(get_package_share_directory('interbotix_xsarm_control'))/'config/px100.yaml'
    return [Node(package='interbotix_xs_sdk',executable='xs_sdk',name='xs_sdk',namespace='px100',
        condition=IfCondition(LaunchConfiguration('start_sdk')),
        parameters=[{'motor_configs':str(motors),'mode_configs':str(share/'config/read_only_modes.yaml'),
        'load_configs':False,'robot_description':model,'use_sim_time':False}],output='screen'),
        Node(package='controller_manager',executable='ros2_control_node',namespace='px100',
            parameters=[{'robot_description':model,'use_sim_time':False},controllers],output='screen'),
        # Loading must not command a pose or enable motor torque. Activation is
        # an explicit step in prepare_position_mode.py after physical support.
        Node(package='controller_manager',executable='spawner',arguments=['arm_controller','--inactive','-c','/px100/controller_manager','--controller-manager-timeout','30'],output='screen'),
        Node(package='controller_manager',executable='spawner',arguments=['wrist_controller','--inactive','-c','/px100/controller_manager','--controller-manager-timeout','30'],output='screen'),
        Node(package='tony_arm_control',executable='arm_execution_supervisor.py',
            parameters=[str(share/'config/execution_supervisor.yaml'),{'robot_description':model}],output='screen')]

def generate_launch_description():
    return LaunchDescription([SetEnvironmentVariable('ROS_DOMAIN_ID','129'),SetEnvironmentVariable('ROS_LOCALHOST_ONLY','0'),
        DeclareLaunchArgument('description_file'),DeclareLaunchArgument('controllers_file'),
        DeclareLaunchArgument('start_sdk',default_value='true'),OpaqueFunction(function=setup)])
