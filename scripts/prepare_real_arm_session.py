#!/usr/bin/env python3
"""Generate deployment inputs; this command never connects to or moves a robot."""
import argparse,ipaddress,shutil
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from tony_slam_arm.real import real_descriptions

parser=argparse.ArgumentParser();parser.add_argument('--local-ip',required=True);parser.add_argument('--robot-ip',default='192.168.1.129');parser.add_argument('--output',type=Path,required=True);parser.add_argument('--controller-mode',choices=['supervised','sparse'],default='supervised');args=parser.parse_args()
peers=[str(ipaddress.IPv4Address(p)) for p in [args.local_ip,args.robot_ip]]
share=Path(get_package_share_directory('tony_slam'));config=share/'config/moveit'
d=real_descriptions((share/'urdf/robot.urdf').read_text(),(share/'urdf/robot.srdf').read_text(),yaml.safe_load((config/'initial_positions.yaml').read_text()))
args.output.mkdir(parents=True,exist_ok=True);(args.output/'real_robot.urdf').write_text(d['robot_description'])
shutil.copy2(config/('direct_real_controllers.yaml' if args.controller_mode=='sparse' else 'real_controllers.yaml'),args.output/'controllers.yaml')
locators=''.join('<locator><udpv4><address>'+p+'</address></udpv4></locator>' for p in peers)
(args.output/'dds.xml').write_text('<?xml version="1.0"?><profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"><transport_descriptors><transport_descriptor><transport_id>arm_udp</transport_id><type>UDPv4</type><maxInitialPeersRange>32</maxInitialPeersRange></transport_descriptor></transport_descriptors><participant profile_name="arm_network" is_default_profile="true"><rtps><userTransports><transport_id>arm_udp</transport_id></userTransports><useBuiltinTransports>false</useBuiltinTransports><builtin><initialPeersList>'+locators+'</initialPeersList></builtin></rtps></participant></profiles>')
print(args.output.resolve())
