"""Minimal, physically actuated fixed-base pick-and-hold fixture."""
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from tony_slam_arm.gazebo_pick import pick_descriptions, finish_sdf, world_tree
from tony_slam_traffic.desktop import native_gui_environment


def setup(context):
    share=Path(get_package_share_directory('tony_slam'))
    domain=int(LaunchConfiguration('domain_id').perform(context))
    if domain not in (203,204):raise ValueError('Pick fixture uses local domains203/204 only')
    env=native_gui_environment();env.update(ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1',
        GAZEBO_MASTER_URI=LaunchConfiguration('master_uri').perform(context),GAZEBO_MODEL_DATABASE_URI='')
    load=lambda f:yaml.safe_load((share/f).read_text())
    config=load('config/pick_demo.yaml');control=share/'config/moveit/gazebo_pick_controllers.yaml'
    desc=pick_descriptions((share/'urdf/robot.urdf').read_text(),(share/'urdf/robot.srdf').read_text(),config,control)
    runtime=Path(tempfile.mkdtemp(prefix='tony_pick_'))
    robot=ET.fromstring(desc['robot_description'])
    for mesh in robot.iter('mesh'):
        uri=mesh.get('filename','')
        if uri.startswith('package://tony_slam/'):
            mesh.set('filename',str(share/uri[len('package://tony_slam/'):]))
    urdf=runtime/'robot.urdf';urdf.write_text(ET.tostring(robot,encoding='unicode'))
    converted=subprocess.run(['gz','sdf','-p',str(urdf)],check=True,capture_output=True,text=True,timeout=30)
    (runtime/'conversion.log').write_text(converted.stderr)
    model=ET.fromstring(converted.stdout).find('model');finish_sdf(model,config)
    world=world_tree(config);world.find('world').append(model)
    world_file=runtime/'pick.world';world_file.write_text(ET.tostring(world,encoding='unicode'))
    (runtime/'ros.urdf').write_text(desc['robot_description'])
    robot_param={'robot_description':ParameterValue(desc['robot_description'],value_type=str)}
    planning=[robot_param,{'robot_description_semantic':ParameterValue(desc['robot_description_semantic'],value_type=str)},
        {'robot_description_kinematics':load('config/moveit/kinematics.yaml')},
        {'robot_description_planning':load('config/moveit/joint_limits.yaml')},
        {'planning_pipelines':['ompl'],'default_planning_pipeline':'ompl','ompl':load('config/moveit/ompl_planning.yaml')},
        load('config/moveit/moveit_controllers.yaml'),load('config/moveit/trajectory_execution.yaml'),
        {'use_sim_time':True,'trajectory_execution.allowed_start_tolerance':0.03}]
    nodes=[
        Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[robot_param,{'use_sim_time':True}],
             remappings=[('joint_states','/px100/joint_states')],env=env,output='screen'),
        Node(package='tf2_ros',executable='static_transform_publisher',name='pick_world_tf',
             arguments=['--z',str(config['robot_base_z']),'--frame-id','world','--child-frame-id','base_link'],env=env),
        ExecuteProcess(cmd=['gzserver','--verbose',str(world_file),'-s','libgazebo_ros_init.so','-s','libgazebo_ros_factory.so'],env=env,output='screen'),
        Node(package='controller_manager',executable='spawner',arguments=['joint_state_broadcaster','arm_controller','left_gripper','right_gripper',
             '--controller-manager','/px100/controller_manager','--controller-manager-timeout','60'],env=env,output='screen'),
        Node(package='moveit_ros_move_group',executable='move_group',parameters=planning,
             remappings=[('joint_states','/px100/joint_states')],env=env,output='screen'),
        Node(package='tony_slam',executable='gazebo_pick_task.py',parameters=[{'use_sim_time':True,
             'config_file':str(share/'config/pick_demo.yaml'),'autostart':LaunchConfiguration('auto_pick'),
             'report_file':LaunchConfiguration('report_file')}],env=env,output='screen'),
    ]
    if LaunchConfiguration('gui').perform(context)=='true':
        nodes.append(ExecuteProcess(cmd=['gzclient'],env=env,output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('auto_pick',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('domain_id',default_value='203'),
        DeclareLaunchArgument('master_uri',default_value='http://127.0.0.1:11385'),
        DeclareLaunchArgument('report_file',default_value='/tmp/tony_pick_result.json'),
        OpaqueFunction(function=setup)])
