#!/usr/bin/env python3
"""Spawn the agreed vehicle as a static visual, without control plugins or nodes."""
import json
import subprocess
from pathlib import Path
import xml.etree.ElementTree as ET
import rospy
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Pose
import math

rospy.init_node('spawn_visual_shuttle')
def package(name):
    return Path(subprocess.check_output(['rospack','find',name],text=True).strip())
vehicle=package('vehicle_description')
xml=subprocess.check_output(['xacro',str(vehicle/'urdf/shuttle.urdf.xacro'),'robot_namespace:=shuttle','parameters:='+str(vehicle/'config/shuttle.yaml'),'drive:=false'],text=True)
robot=ET.fromstring(xml)
for mesh in robot.findall('.//visual/geometry/mesh'):
    filename=mesh.get('filename','');name=filename.rsplit('/',1)[-1]
    if name in ['shuttle_glass.dae','shuttle_wheel_tire.dae','shuttle_wheel_rim.dae']:
        preview=package('listvennichnaya_preview')/'models/listvennichnaya_static_shuttle/meshes'/name
        if preview.is_file():mesh.set('filename',str(preview))
glass=ET.SubElement(robot,'gazebo',reference='body_Glass_link')
ET.SubElement(glass,'material').text='campus/ShuttleGlass'
for parent in robot.iter():
    for child in list(parent):
        if child.tag in ('plugin','transmission'):parent.remove(child)
gazebo=ET.SubElement(robot,'gazebo');ET.SubElement(gazebo,'static').text='true'
spawn=json.loads((package('listvennichnaya_preview')/'data/spawn.json').read_text())
pose=Pose();pose.position.x=spawn['x'];pose.position.y=spawn['y'];pose.position.z=spawn['z'];pose.orientation.z=math.sin(spawn['yaw']/2);pose.orientation.w=math.cos(spawn['yaw']/2)
rospy.wait_for_service('/gazebo/spawn_urdf_model',timeout=90)
result=rospy.ServiceProxy('/gazebo/spawn_urdf_model',SpawnModel)('shuttle',ET.tostring(robot,encoding='unicode'),'shuttle',pose,'world')
if not result.success:raise RuntimeError(result.status_message)
rospy.loginfo('Static visual shuttle spawned; no vehicle controls started')
