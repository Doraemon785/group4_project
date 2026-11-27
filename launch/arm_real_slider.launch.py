"""RViz joint sliders for the vendor SDK; no MoveIt processes."""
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
        raise ValueError('Real-arm viewer requires ROS domain 129')
    share = Path(get_package_share_directory('tony_slam'))
    initial = yaml.safe_load((share / 'config/moveit/initial_positions.yaml').read_text())
    desc = real_descriptions((share/'urdf/robot.urdf').read_text(), (share/'urdf/robot.srdf').read_text(), initial)
    robot = {'robot_description': ParameterValue(desc['robot_description'], value_type=str)}
    env = native_gui_environment(context.environment)
    env.update(ROS_DOMAIN_ID='129', ROS_LOCALHOST_ONLY='0')
    view = yaml.safe_load((share/'rviz/arm_moveit.rviz').read_text())
    view['Panels'] = [{'Class': 'tony_slam/ArmDirectSlider', 'Name': 'Real Arm Sliders'},
                      {'Class': 'rviz_common/Displays', 'Name': 'Displays'},
                      {'Class': 'rviz_common/Views', 'Name': 'Views'}]
    view['Visualization Manager']['Displays'] = [
        {'Class': 'rviz_default_plugins/Grid', 'Name': 'Grid', 'Enabled': True, 'Cell Size': 0.1},
        {'Class': 'rviz_default_plugins/RobotModel', 'Name': 'Robot', 'Enabled': True,
         'Description Source': 'Topic', 'Description Topic': {'Value': '/robot_description',
            'Durability Policy': 'Transient Local', 'Reliability Policy': 'Reliable',
            'History Policy': 'Keep Last', 'Depth': 5}, 'Visual Enabled': True}]
    path = Path(tempfile.mkdtemp(prefix='tony_arm_slider_'))/'view.rviz'
    path.write_text(yaml.safe_dump(view))
    return [Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[robot], remappings=[('joint_states','/px100/joint_states')], env=env),
            Node(package='tf2_ros', executable='static_transform_publisher',
                 arguments=['--frame-id','world','--child-frame-id','base_link'], env=env),
            Node(package='rviz2', executable='rviz2', arguments=['-d',str(path)], env=env, output='screen')]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('domain_id', default_value='129'), OpaqueFunction(function=setup)])
