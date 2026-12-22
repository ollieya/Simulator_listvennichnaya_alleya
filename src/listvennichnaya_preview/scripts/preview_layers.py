#!/usr/bin/env python3
import argparse,subprocess,json,xml.etree.ElementTree as ET
from pathlib import Path
import rospy
from gazebo_msgs.srv import GetWorldProperties,SpawnModel,DeleteModel,GetPhysicsProperties,GetModelState
from geometry_msgs.msg import Pose
from std_srvs.srv import Empty
import time
import os,fcntl


def project_layer(state):
    root=Path(subprocess.check_output(['rospack','find','listvennichnaya_preview'],text=True).strip())
    world=rospy.ServiceProxy('/gazebo/get_world_properties',GetWorldProperties)
    spawn=rospy.ServiceProxy('/gazebo/spawn_sdf_model',SpawnModel)
    delete=rospy.ServiceProxy('/gazebo/delete_model',DeleteModel)
    environment='listvennichnaya_preview_environment';route='listvennichnaya_project_route'
    deadline=time.monotonic()+60
    while environment not in world().model_names:
        if time.monotonic()>deadline:raise RuntimeError('Campus environment not loaded')
        time.sleep(.2)
    names=world().model_names;current=route in names or bool(rospy.get_param('/campus_preview/project_environment',False));requested=state=='on'
    if current==requested and (route in names)==requested:
        print('project',state);return
    original=(root/'models'/environment/'model.sdf').read_text()
    project=(root/'models/listvennichnaya_training_environment/model.sdf').read_text()
    route_doc=ET.parse(str(root/'models/listvennichnaya_training_loop/model.sdf'))
    route_doc.find('model').set('name',route)
    route_xml=ET.tostring(route_doc.getroot(),encoding='unicode')
    assert ET.fromstring(original).find(".//visual[@name='training_west_lawn']") is None,'Original scene must stay intact'
    pose=rospy.ServiceProxy('/gazebo/get_model_state',GetModelState)(environment,'world').pose
    route_pose=Pose();route_pose.orientation.w=1
    paused=rospy.ServiceProxy('/gazebo/get_physics_properties',GetPhysicsProperties)().pause
    rospy.ServiceProxy('/gazebo/pause_physics',Empty)()
    def replace_environment(xml):
        if environment in world().model_names:
            result=delete(environment)
            if not result.success:raise RuntimeError(result.status_message)
            # Let the renderer process the old model deletion before reusing its
            # scoped names. The vehicle and world are never deleted or reset.
            time.sleep(.8)
        result=spawn(environment,xml,'',pose,'world')
        if not result.success:raise RuntimeError(result.status_message)
        rospy.set_param('/campus_preview/project_environment',xml==project)
    def add_route():
        if route not in world().model_names:
            result=spawn(route,route_xml,'',route_pose,'world')
            if not result.success:raise RuntimeError(result.status_message)
    try:
        if requested:
            replace_environment(project);add_route()
        else:
            if route in world().model_names:
                result=delete(route)
                if not result.success:raise RuntimeError(result.status_message)
            replace_environment(original)
        rospy.set_param('/campus_preview/project_environment',requested)
    except Exception:
        # A failed toggle restores the complete prior mode, not a half-loaded map.
        replace_environment(project if current else original)
        if current:add_route()
        elif route in world().model_names:delete(route)
        rospy.set_param('/campus_preview/project_environment',current)
        raise
    finally:
        if not paused:rospy.ServiceProxy('/gazebo/unpause_physics',Empty)()
    print('project',state)

def main():
    ap=argparse.ArgumentParser();ap.add_argument('state',choices=['on','off']);ap.add_argument('--layer',choices=['markers','axes','labels','evidence','project'],default='markers');a=ap.parse_args(rospy.myargv()[1:]);rospy.init_node('preview_markers',anonymous=True)
    rospy.wait_for_service('/gazebo/get_world_properties',timeout=30)
    if a.layer=='project':
        port=os.environ.get('ROS_MASTER_URI','11311').rsplit(':',1)[-1].strip('/')
        with open('/tmp/campus_project_'+port+'.lock','a') as lock:
            fcntl.flock(lock,fcntl.LOCK_EX);project_layer(a.state)
        return
    names=rospy.ServiceProxy('/gazebo/get_world_properties',GetWorldProperties)().model_names
    assert 'listvennichnaya_preview_environment' in names,'Wrong world'
    name='listvennichnaya_project_route' if a.layer=='project' else 'listvennichnaya_markers' if a.layer=='markers' else 'campus_preview_'+a.layer
    if a.state=='off' and name in names:r=rospy.ServiceProxy('/gazebo/delete_model',DeleteModel)(name);assert r.success
    if a.state=='on' and name not in names:
        root=Path(subprocess.check_output(['rospack','find','listvennichnaya_preview' if a.layer=='project' else 'listvennichnaya_scene'],text=True).strip());pose=Pose();pose.orientation.w=1
        original={'markers':'listvennichnaya_markers','axes':'listvennichnaya_base','labels':'listvennichnaya_base','evidence':'listvennichnaya_evidence','project':'listvennichnaya_training_loop'}[a.layer]
        sdf=ET.parse(root/'models'/original/'model.sdf');model=sdf.getroot().find('model');model.set('name',name)
        if a.layer in ['axes','labels']:
            for link in model.findall('link'):
                for visual in list(link.findall('visual')):
                    vn=visual.get('name');keep=vn in ['axis','passenger'] if a.layer=='axes' else vn.startswith('CampusLabel')
                    if not keep:link.remove(visual)
        # Diagnostic cards/labels stay above provisional volumes, never as facades.
        if a.layer in ['labels','evidence']:
            preview=Path(subprocess.check_output(['rospack','find','listvennichnaya_preview'],text=True).strip());heights=json.loads((preview/'config/assumptions.json').read_text())['building_heights'];features=json.loads((preview/'data/existing.enu.json').read_text())['features']
            def inside(p,ring):
                yes=False
                for u,v in zip(ring,ring[1:]):
                    if (u[1]>p[1])!=(v[1]>p[1]) and p[0]<(v[0]-u[0])*(p[1]-u[1])/(v[1]-u[1])+u[0]:yes=not yes
                return yes
            for v in model.findall('.//visual'):
                pose_el=v.find('pose')
                if pose_el is None:continue
                pp=list(map(float,pose_el.text.split()));h=max([heights[f['id']]['value'] for f in features if f['id'] in heights and inside(pp,f['geometry']['coordinates'][0])]+[.1]);pp[2]=h+.6;pose_el.text=' '.join(map(str,pp))
        if a.layer!='project':assert not model.findall('.//collision')
        r=rospy.ServiceProxy('/gazebo/spawn_sdf_model',SpawnModel)(name,ET.tostring(sdf.getroot(),encoding='unicode'),'',pose,'world');assert r.success,r.status_message
    # Project layer: original long alignment + signs/markings and two physical
    # terminal connections. The existing avenue material/meshes stay unchanged.
    if a.layer=='project' and a.state=='off':
        # Gazebo GUI can still be assembling a newly spawned model after the
        # server deletes it. Repeat the visual deletion after the queue settles.
        import time
        for n in range(3):
            time.sleep(.5)
            message='id: '+str(94000+n)+' request: "entity_delete" data: "listvennichnaya_project_route"'
            subprocess.run(['gz','topic','-p','/gazebo/listvennichnaya_preview/request','-m',message],check=True,timeout=10)
    print(a.layer,a.state)
if __name__=='__main__':main()
