"""Canonical geometry with only the four real arm joints commandable."""
import xml.etree.ElementTree as ET
from .description import mock_descriptions,ARM_JOINTS

def real_descriptions(urdf,srdf,initial):
    result=mock_descriptions(urdf,srdf,initial)
    robot=ET.fromstring(result['robot_description']);robot.remove(robot.find('ros2_control'))
    control=ET.SubElement(robot,'ros2_control',name='InterbotixArm',type='system')
    hardware=ET.SubElement(control,'hardware')
    ET.SubElement(hardware,'plugin').text='tony_arm_control/InterbotixArmSystem'
    ET.SubElement(hardware,'param',name='feedback_timeout').text='0.5'
    for name in ARM_JOINTS:
        item=ET.SubElement(control,'joint',name=name)
        bounds=robot.find(f"joint[@name='{name}']/limit")
        for key in ['lower','upper']:ET.SubElement(item,'param',name=key).text=bounds.get(key)
        ET.SubElement(item,'command_interface',name='position')
        ET.SubElement(item,'state_interface',name='position')
    result['robot_description']=ET.tostring(robot,encoding='unicode')
    semantic=ET.fromstring(result['robot_description_semantic'])
    group=ET.SubElement(semantic,'group',name='wrist_test')
    ET.SubElement(group,'joint',name='wrist_angle')
    result['robot_description_semantic']=ET.tostring(semantic,encoding='unicode')
    return result
