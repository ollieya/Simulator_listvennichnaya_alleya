"""Static visual-only vehicle references at proposed turnpads, never motion commands."""
from pathlib import Path
import json,math,subprocess,xml.etree.ElementTree as ET
from gazebo_msgs.srv import SpawnModel,DeleteModel
from geometry_msgs.msg import Pose
import rospy

def toggle(on,names):
    ids=['project_scale_P0','project_scale_P1']
    if not on:
        for name in ids:
            if name in names:assert rospy.ServiceProxy('/gazebo/delete_model',DeleteModel)(name).success
        return
    vehicle=Path(subprocess.check_output(['rospack','find','vehicle_description'],text=True).strip());pkg=Path(subprocess.check_output(['rospack','find','listvennichnaya_preview'],text=True).strip())
    xml=subprocess.check_output(['xacro',str(vehicle/'urdf/shuttle.urdf.xacro'),'drive:=false','parameters:='+str(vehicle/'config/shuttle.yaml')],text=True);robot=ET.fromstring(xml)
    for parent in robot.iter():
        for child in list(parent):
            if child.tag in ['plugin','transmission','collision']:parent.remove(child)
    ET.SubElement(ET.SubElement(robot,'gazebo'),'static').text='true'
    route=json.loads((pkg/'data/project_route.enu.json').read_text());a=route['rotation_rad'];c,s=math.cos(a),math.sin(a);ox,oy=route['origin_enu'];R=6.139332556052046;L=route['end_axis_distance_m']
    for name,x,y,h in [(ids[0],-R,-1.6,-math.pi/2),(ids[1],L+R,1.6,math.pi/2)]:
        if name in names:continue
        pose=Pose();pose.position.x=ox+c*x-s*y;pose.position.y=oy+s*x+c*y;pose.position.z=.345;pose.orientation.z=math.sin((h+a)/2);pose.orientation.w=math.cos((h+a)/2)
        result=rospy.ServiceProxy('/gazebo/spawn_urdf_model',SpawnModel)(name,ET.tostring(robot,encoding='unicode'),name,pose,'world');assert result.success,result.status_message
