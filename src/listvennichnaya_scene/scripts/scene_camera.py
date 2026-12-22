#!/usr/bin/env python3
"""Switch the live Gazebo GUI to a reproducible scene view, without restarting."""
import argparse, json, math, subprocess, tempfile, time
from pathlib import Path
import rospy

def main():
    ap=argparse.ArgumentParser();ap.add_argument('view',choices=['overview','teaching','returns','dormitories']);ap.add_argument('--wait',action='store_true');args=ap.parse_args(rospy.myargv()[1:])
    if args.wait:
        rospy.init_node('listvennichnaya_camera',anonymous=True,disable_signals=True)
        rospy.wait_for_service('/gazebo/get_world_properties',timeout=60)
        time.sleep(3)  # Wall time: GUI loads independently, scene is paused.
    root=Path(subprocess.check_output(['rospack','find','listvennichnaya_scene'],text=True).strip())
    cam=json.loads((root/'data/views.json').read_text())[args.view]
    x,y,z,_,pitch,yaw=cam['pose'];cp,sp=math.cos(pitch/2),math.sin(pitch/2);cy,sy=math.cos(yaw/2),math.sin(yaw/2)
    qx,qy,qz,qw=-sp*sy,sp*cy,cp*sy,cp*cy
    msg=f'camera {{ name: "user_camera" pose {{ position {{ x: {x} y: {y} z: {z} }} orientation {{ x: {qx} y: {qy} z: {qz} w: {qw} }} }} }}'
    with tempfile.TemporaryDirectory(prefix='listvennichnaya_camera_') as tmp:
        p=Path(tmp)/'camera.msg';p.write_text(msg)
        for i in range(3 if args.wait else 1):
            subprocess.run(['gz','topic','-p','/gazebo/listvennichnaya/gui','-f',str(p)],check=True,timeout=15)
            if args.wait:time.sleep(1)
    print('Camera:',args.view)

if __name__=='__main__':main()
