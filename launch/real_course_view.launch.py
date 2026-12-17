"""Workstation display only. The course and its reset lifecycle live on the robot."""
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch_ros.actions import Node

from tony_slam_arm.course_view import write_course_view
from tony_slam_arm.real_course import arm_model
from tony_slam_traffic.desktop import native_gui_environment


def setup(context):
    share = Path(get_package_share_directory('tony_slam'))
    folder = TemporaryDirectory(prefix='tony_remote_view_')
    root = Path(folder.name)
    cfg = yaml.safe_load((share/'config/full_course.yaml').read_text())
    layout = write_course_view(share, root, cfg, real=True, motion=True, legacy=False,
                               fixed_field=True, keepout=True)
    params = root / 'arm_view.yaml'
    arm_model(share, params)
    env = native_gui_environment(context.environment)
    env.setdefault('LIBGL_ALWAYS_SOFTWARE', '1')
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _: folder.cleanup())])),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(layout)],
             parameters=[{'use_sim_time': False}, str(params)],
             remappings=[('joint_states', '/robot_joint_states')], env=env, output='screen'),
        Node(package='rviz2', executable='rviz2', namespace='field_map_view',
             arguments=['-d', str(share/'rviz/real_field.rviz')],
             parameters=[{'use_sim_time': False}], env=env, output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=setup)])
