#!/usr/bin/env python3
"""Switch proposal/evidence layers live using Gazebo ROS services."""
import argparse, subprocess
from pathlib import Path
import rospy
from gazebo_msgs.srv import DeleteModel, SpawnModel, GetWorldProperties
from geometry_msgs.msg import Pose

def main():
    ap=argparse.ArgumentParser();ap.add_argument('layer',choices=['markers','evidence']);ap.add_argument('state',choices=['on','off']);args=ap.parse_args(rospy.myargv()[1:])
    rospy.init_node('listvennichnaya_layers',anonymous=True,disable_signals=True)
    rospy.wait_for_service('/gazebo/get_world_properties',timeout=15)
    name='listvennichnaya_'+args.layer
    props=rospy.ServiceProxy('/gazebo/get_world_properties',GetWorldProperties)()
    assert 'listvennichnaya_base' in props.model_names,'This tool only operates on the new scene.'
    if args.state=='off':
        if name in props.model_names:
            response=rospy.ServiceProxy('/gazebo/delete_model',DeleteModel)(name)
            assert response.success,response.status_message
    elif name not in props.model_names:
        root=Path(subprocess.check_output(['rospack','find','listvennichnaya_scene'],text=True).strip())
        pose=Pose();pose.orientation.w=1
        response=rospy.ServiceProxy('/gazebo/spawn_sdf_model',SpawnModel)(name,(root/'models'/name/'model.sdf').read_text(),'',pose,'world')
        assert response.success,response.status_message
    print(args.layer,args.state)

if __name__=='__main__':main()
