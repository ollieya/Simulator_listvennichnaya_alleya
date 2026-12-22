#!/usr/bin/env python3
import argparse,json,math,subprocess,tempfile,time
from pathlib import Path
import rospy
from gazebo_msgs.srv import GetModelState

def main():
    root=Path(subprocess.check_output(['rospack','find','listvennichnaya_preview'],text=True).strip())
    cameras=json.loads((root/'data/views.json').read_text())
    ap=argparse.ArgumentParser();ap.add_argument('view',choices=sorted(cameras));ap.add_argument('--wait',action='store_true');a=ap.parse_args(rospy.myargv()[1:])
    rospy.init_node('preview_camera',anonymous=True,disable_signals=True)
    if a.wait:rospy.wait_for_service('/gazebo/get_world_properties',timeout=90);time.sleep(5)
    root=Path(subprocess.check_output(['rospack','find','listvennichnaya_preview'],text=True).strip());cam=json.loads((root/'data/views.json').read_text())[a.view]
    eye,target=cam['eye'],cam['target']
    if a.view=='road':
        rospy.wait_for_service('/gazebo/get_model_state',timeout=30);m=rospy.ServiceProxy('/gazebo/get_model_state',GetModelState)('shuttle','world')
        if m.success:
            q=m.pose.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));x,y,z=m.pose.position.x,m.pose.position.y,m.pose.position.z
            eye=[x+8*math.cos(yaw)+12*math.sin(yaw),y+8*math.sin(yaw)-12*math.cos(yaw),z+6.6];target=[x,y,z+1]
    x,y,z=eye;dx,dy,dz=[target[i]-eye[i] for i in range(3)];yaw=math.atan2(dy,dx);pitch=-math.atan2(dz,math.hypot(dx,dy));cp,sp=math.cos(pitch/2),math.sin(pitch/2);cy,sy=math.cos(yaw/2),math.sin(yaw/2)
    msg=f'camera {{ name: "user_camera" pose {{ position {{ x: {x} y: {y} z: {z} }} orientation {{ x: {-sp*sy} y: {sp*cy} z: {cp*sy} w: {cp*cy} }} }} }}'
    with tempfile.TemporaryDirectory(prefix='preview_camera_') as tmp:
        p=Path(tmp)/'camera.msg';p.write_text(msg)
        projection=Path(tmp)/'hfov.msg';projection.write_text('data: "'+str(cam.get('hfov_rad',1.0472))+'"')
        subprocess.run(['gz','topic','-p','/gazebo/listvennichnaya_preview/camera_hfov','-f',str(projection)],check=True,timeout=15)
        for _ in range(3 if a.wait else 1):
            subprocess.run(['gz','topic','-p','/gazebo/listvennichnaya_preview/gui','-f',str(p)],check=True,timeout=15)
            if a.wait:time.sleep(1)
    print('PREVIEW_CAMERA',a.view,flush=True)
if __name__=='__main__':main()
