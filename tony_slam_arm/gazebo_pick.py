"""Derive Gazebo's force-actuated model from the canonical collision geometry."""
import xml.etree.ElementTree as ET
from .description import ARM_JOINTS, mock_descriptions
from .geometry import GIMBAL_AXES, moving_gimbal_joints


GIMBAL_JOINTS = tuple(GIMBAL_AXES)


def add_gimbal(robot, config):
    for joint, mass in zip(moving_gimbal_joints(robot), (.06, .10)):
        ET.SubElement(joint, 'limit', lower=str(-config['angle_limit']), upper=str(config['angle_limit']),
                      effort='1', velocity=str(config['rate_limit']))
        ET.SubElement(joint, 'dynamics', damping='.05')
        child = robot.find(f"link[@name='{joint.find('child').get('link')}']")
        inertial = ET.SubElement(child, 'inertial')
        ET.SubElement(inertial, 'mass', value=str(mass))
        ET.SubElement(inertial, 'inertia', ixx='.0001', iyy='.0001', izz='.0001',
                      ixy='0', ixz='0', iyz='0')


def pick_descriptions(urdf_text, srdf_text, config, controllers_file, mobile=False):
    descriptions=mock_descriptions(urdf_text,srdf_text,config['initial'])
    robot=ET.fromstring(descriptions['robot_description'])
    robot.remove(robot.find('ros2_control'))
    if mobile:
        canonical=ET.fromstring(urdf_text)
        for name in ('left_wheel_joint', 'right_wheel_joint'):
            robot.remove(robot.find(f"joint[@name='{name}']"))
            robot.append(canonical.find(f"joint[@name='{name}']"))
        semantic=ET.fromstring(descriptions['robot_description_semantic'])
        for item in list(semantic.findall('virtual_joint')): semantic.remove(item)
        # Plan arm motion in the measured base frame while the mobile base is stopped.
        descriptions['robot_description_semantic']=ET.tostring(semantic,encoding='unicode')
    # Two real effort-controlled fingers; no kinematic SetPosition mimic shortcut.
    right=robot.find("joint[@name='right_finger']")
    right.remove(right.find('mimic'))
    if 'finger_min' in config:
        # The narrow field shaft needs a slightly smaller simulated opening.
        # Only the field Gazebo model supplies this override.
        robot.find("joint[@name='left_finger']/limit").set('lower', str(config['finger_min']))
        right.find('limit').set('upper', str(-config['finger_min']))
    gimbal = GIMBAL_JOINTS if 'gimbal' in config else ()
    if gimbal:
        add_gimbal(robot, config['gimbal'])
    control=ET.SubElement(robot,'ros2_control',name='GazeboPickSystem',type='system')
    hardware=ET.SubElement(control,'hardware')
    ET.SubElement(hardware,'plugin').text='gazebo_ros2_control/GazeboSystem'
    initial={**config['initial'],'right_finger':-config['initial']['left_finger']}
    for name in (*ARM_JOINTS,'left_finger','right_finger',*gimbal):
        joint=ET.SubElement(control,'joint',name=name)
        is_arm=name in ARM_JOINTS
        ET.SubElement(joint,'command_interface',name='position_pid' if is_arm or name in gimbal else 'effort')
        if is_arm:
            kp,kd={'waist':(100.,1.),'shoulder':(200.,2.),'elbow':(100.,1.),'wrist_angle':(50.,.5)}[name]
            # The mobile chassis cannot absorb the fixed-demo derivative chatter.
            # Keep gravity stiffness but use a lower derivative gain at 1 kHz.
            if mobile:kd*=.1
            for key,value in {'pos_kp':kp,'pos_ki':0.,'pos_kd':kd,
                              'pos_max_integral_error':0.,'pos_min_integral_error':0.}.items():
                ET.SubElement(joint,'param',name=key).text=str(value)
        if name in gimbal:
            ET.SubElement(joint, 'param', name='pos_kp').text='4.0'
            ET.SubElement(joint, 'param', name='pos_kd').text='.02'
        pos=ET.SubElement(joint,'state_interface',name='position')
        ET.SubElement(pos,'param',name='initial_value').text=str(initial.get(name,0.))
        ET.SubElement(joint,'state_interface',name='velocity')
        ET.SubElement(joint,'state_interface',name='effort')
    gazebo=ET.SubElement(robot,'gazebo')
    ET.SubElement(gazebo,'static').text='false'
    plugin=ET.SubElement(gazebo,'plugin',name='gazebo_ros2_control',filename='libgazebo_ros2_control.so')
    ros=ET.SubElement(plugin,'ros');ET.SubElement(ros,'namespace').text='/px100'
    ET.SubElement(plugin,'robot_param_node').text='/robot_state_publisher'
    ET.SubElement(plugin,'parameters').text=str(controllers_file)
    descriptions['robot_description']=ET.tostring(robot,encoding='unicode')
    return descriptions


def finish_sdf(model, config, fixed_base=True):
    """Fix only the chassis to the world; add ordinary contact sensors/surfaces."""
    model.set('name','pick_robot')
    ET.SubElement(model,'pose').text=f"0 0 {config['robot_base_z']} 0 0 0"
    if fixed_base:
        fixed=ET.SubElement(model,'joint',name='chassis_world_lock',type='fixed')
        ET.SubElement(fixed,'parent').text='world';ET.SubElement(fixed,'child').text='base_link'
    for side in ['left','right']:
        link=model.find(f"link[@name='px100/{side}_finger_link']")
        if link is None:raise ValueError('Gazebo conversion removed a finger link')
        for collision in link.findall('collision'):
            surface=ET.SubElement(collision,'surface')
            ode=ET.SubElement(ET.SubElement(surface,'friction'),'ode')
            ET.SubElement(ode,'mu').text=str(config['cube']['friction'])
            ET.SubElement(ode,'mu2').text=str(config['cube']['friction'])
            contact=ET.SubElement(ET.SubElement(surface,'contact'),'ode')
            for key,value in {'kp':10000.,'kd':20.,'max_vel':0.01,'min_depth':0.0001}.items():
                ET.SubElement(contact,key).text=str(value)
        sensor=ET.SubElement(link,'sensor',name=f'{side}_finger_contacts',type='contact')
        ET.SubElement(sensor,'always_on').text='true'
        ET.SubElement(sensor,'update_rate').text='100'
        contact=ET.SubElement(sensor,'contact')
        for collision in link.findall('collision'):
            ET.SubElement(contact,'collision').text=collision.get('name')
        plugin=ET.SubElement(sensor,'plugin',name=f'{side}_contact_ros',filename='libgazebo_ros_bumper.so')
        ros=ET.SubElement(plugin,'ros');ET.SubElement(ros,'namespace').text='/pick_demo'
        ET.SubElement(ros,'remapping').text=f'bumper_states:={side}_contacts'
        ET.SubElement(plugin,'frame_name').text=f'px100/{side}_finger_link'


def world_tree(config):
    sdf=ET.Element('sdf',version='1.7');world=ET.SubElement(sdf,'world',name='minimal_pick')
    ET.SubElement(world,'gravity').text='0 0 -9.81'
    physics=ET.SubElement(world,'physics',name='ode',type='ode')
    ET.SubElement(physics,'max_step_size').text='0.001'
    ET.SubElement(physics,'real_time_update_rate').text='1000'
    ode=ET.SubElement(physics,'ode');solver=ET.SubElement(ode,'solver')
    ET.SubElement(solver,'type').text='quick';ET.SubElement(solver,'iters').text='100'
    scene=ET.SubElement(world,'scene');ET.SubElement(scene,'ambient').text='0.55 0.55 0.55 1'
    light=ET.SubElement(world,'light',name='sun',type='directional')
    ET.SubElement(light,'diffuse').text='0.9 0.9 0.9 1';ET.SubElement(light,'direction').text='-0.5 0.3 -1'
    gui=ET.SubElement(world,'gui');camera=ET.SubElement(gui,'camera',name='pick_camera')
    ET.SubElement(camera,'pose').text='0.95 -0.95 0.72 0 0.38 2.2'
    plugin=ET.SubElement(world,'plugin',name='gazebo_state',filename='libgazebo_ros_state.so')
    ros=ET.SubElement(plugin,'ros');ET.SubElement(ros,'namespace').text='/pick_demo'
    ET.SubElement(plugin,'update_rate').text='50'

    def box(name,center,size,static,color,mass=None):
        model=ET.SubElement(world,'model',name=name)
        ET.SubElement(model,'static').text=str(static).lower()
        ET.SubElement(model,'pose').text=' '.join(map(str,[*center,0,0,0]))
        link=ET.SubElement(model,'link',name='body')
        if mass is not None:
            inertial=ET.SubElement(link,'inertial');ET.SubElement(inertial,'mass').text=str(mass)
            inertia=ET.SubElement(inertial,'inertia')
            for axis,value in zip(['ixx','iyy','izz'],[mass*(size[1]**2+size[2]**2)/12,mass*(size[0]**2+size[2]**2)/12,mass*(size[0]**2+size[1]**2)/12]):
                ET.SubElement(inertia,axis).text=str(value)
            for axis in ['ixy','ixz','iyz']:ET.SubElement(inertia,axis).text='0'
        for kind in ['collision','visual']:
            item=ET.SubElement(link,kind,name=name+'_'+kind)
            geometry=ET.SubElement(item,'geometry');shape=ET.SubElement(geometry,'box')
            ET.SubElement(shape,'size').text=' '.join(map(str,size))
            if kind=='visual':
                material=ET.SubElement(item,'material');ET.SubElement(material,'ambient').text=color
                ET.SubElement(material,'diffuse').text=color
            else:
                ode=ET.SubElement(ET.SubElement(ET.SubElement(item,'surface'),'friction'),'ode')
                ET.SubElement(ode,'mu').text=str(config['cube']['friction'])
                ET.SubElement(ode,'mu2').text=str(config['cube']['friction'])
        return model
    box('ground',[0,0,-.01],[2,2,.02],True,'0.65 0.68 0.7 1')
    box('support_box',config['box']['center'],config['box']['size'],True,'0.45 0.3 0.15 1')
    cube=config['cube'];box('pick_cube',cube['center'],[cube['side']]*3,False,cube.get('color','1 0.85 0 1'),cube['mass'])
    return sdf
