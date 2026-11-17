"""Keep the vendor SDK in its own process; stopping it disables motor torque."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    share = Path(get_package_share_directory('tony_arm_control'))
    motors = Path(get_package_share_directory('interbotix_xsarm_control'))/'config/px100.yaml'
    model = Path(LaunchConfiguration('description_file').perform(context)).read_text()
    return [Node(package='interbotix_xs_sdk', executable='xs_sdk', name='xs_sdk', namespace='px100',
                 parameters=[{'motor_configs': str(motors), 'mode_configs': str(share/'config/read_only_modes.yaml'),
                              'load_configs': False, 'robot_description': ParameterValue(model, value_type=str),
                              'use_sim_time': False}], output='screen')]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('description_file'), OpaqueFunction(function=setup)])
