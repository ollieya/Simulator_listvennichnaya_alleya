#!/usr/bin/env python3
"""Structural checks and read-only Gazebo parking measurement. No motion commands."""
import argparse,json,math,time
from pathlib import Path
import xml.etree.ElementTree as E

def structure(urdf):
    root=E.parse(urdf).getroot();links={l.attrib['name']:l for l in root.findall('link')};joints=root.findall('joint')
    moving=[j for j in joints if j.attrib['type']!='fixed']
    assert len(moving)==6
    children=[j.find('child').attrib['link'] for j in joints]
    assert set(links)-set(children)=={'base_link'} and len(set(children))==len(joints)
    for j in joints:
        assert j.find('parent').attrib['link'] in links
        if j.attrib['type']!='fixed':assert j.find('axis').attrib['xyz']==('0 0 1' if 'steering' in j.attrib['name'] else '0 1 0')
    inertias={}
    for name,l in links.items():
        if l.find('inertial') is None:
            assert any(j.attrib['type']=='fixed' and j.find('child').attrib['link']==name for j in joints)
            assert not l.findall('collision')
            continue
        m=float(l.find('inertial/mass').attrib['value']);i=l.find('inertial/inertia').attrib
        v=[float(i[k]) for k in ('ixx','iyy','izz')]
        assert m>0 and all(x>0 for x in v) and all(v[k]<=sum(v)-v[k]+1e-8 for k in range(3))
        assert all(float(i[k])==0 for k in ('ixy','ixz','iyz'))
        inertias[name]={'mass':m,'diagonal':v}
    import rospkg,yaml
    pkg=Path(rospkg.RosPack().get_path('vehicle_description'))
    p=yaml.safe_load((pkg/'config/shuttle.yaml').read_text())
    assert abs(p['wheelbase']+p['front_overhang']+p['rear_overhang']-p['length'])<1e-9
    assert max(p['front_track'],p['rear_track'])+p['wheel_width']<=p['width']+1e-9
    assert p['body_width']/2+.067< p['width']/2
    # Body floor is above wheel top; battery fits between the tires and inside track.
    assert p['wheelbase']-2*p['wheel_radius']-.12>0
    assert p['ground_clearance']>0
    for mesh in root.findall('.//mesh'):
        uri=mesh.attrib['filename'];assert uri.startswith('package://')
        package,rel=uri[len('package://'):].split('/',1)
        path=Path(rospkg.RosPack().get_path(package))/rel;assert path.is_file();E.parse(path)
    assert len(inertias)==7
    return {'links':len(links),'joints':len(joints),'dynamic_links':len(inertias),'moving_joints':len(moving),'inertias':inertias,'total_mass':sum(v['mass'] for v in inertias.values()),'resources':'resolved','parameter_consistency':'pass'}

def measure(model,ns,duration):
    import rospy,tf2_ros
    from gazebo_msgs.msg import LinkStates,ModelStates
    from gazebo_msgs.srv import GetModelProperties,GetPhysicsProperties
    from controller_manager_msgs.srv import ListControllers
    from sensor_msgs.msg import JointState
    from tf.transformations import euler_from_quaternion
    rospy.init_node('verify_shuttle_parking',anonymous=True)
    rospy.wait_for_service('/gazebo/get_model_properties',timeout=60)
    properties=rospy.ServiceProxy('/gazebo/get_model_properties',GetModelProperties)(model)
    assert properties.success and not properties.is_static
    physics=rospy.ServiceProxy('/gazebo/get_physics_properties',GetPhysicsProperties)()
    assert physics.gravity.z < -9 and not physics.pause
    rospy.wait_for_service('/'+ns+'/controller_manager/list_controllers',timeout=60)
    controllers=rospy.ServiceProxy('/'+ns+'/controller_manager/list_controllers',ListControllers)().controller
    assert len(controllers)==7 and all(c.state=='running' for c in controllers)
    js=rospy.wait_for_message('/'+ns+'/joint_states',JointState,timeout=30)
    assert len(js.name)==6
    assert rospy.has_param('/'+ns+'/robot_description')
    buf=tf2_ros.Buffer();listener=tf2_ros.TransformListener(buf)
    time.sleep(1)
    for link in properties.body_names:
        if link!='base_link':buf.lookup_transform('base_link',link,rospy.Time(0),rospy.Duration(10))
    samples=[];latest={};wheel_data=[]
    def link_cb(msg):
        for n,p in zip(msg.name,msg.pose):
            if n.startswith(model+'::'):latest[n.split('::')[1]]=p
    def cb(msg):
        if model not in msg.name:return
        idx=msg.name.index(model);p=msg.pose[idx];v=msg.twist[idx]
        roll,pitch,yaw=euler_from_quaternion([p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])
        samples.append([rospy.get_time(),p.position.x,p.position.y,p.position.z,roll,pitch,yaw,v.linear.x,v.linear.y,v.linear.z])
        if len(latest)==7:
            wheel_data.append([rospy.get_time(),*[latest[n+'_wheel_link'].position.z for n in ('front_left','front_right','rear_left','rear_right')],latest['base_link'].position.z])
    sub1=rospy.Subscriber('/gazebo/link_states',LinkStates,link_cb,queue_size=5)
    sub2=rospy.Subscriber('/gazebo/model_states',ModelStates,cb,queue_size=10)
    deadline=time.monotonic()+300
    while not samples:
        assert time.monotonic()<deadline;time.sleep(.1)
    start=samples[0][0]
    while samples[-1][0]-start<duration+5:
        assert time.monotonic()<deadline,'Simulation did not advance within wall time limit';time.sleep(.2)
    settled=[s for s in samples if s[0]>=start+5];a=settled[0];b=settled[-1]
    delta=[b[i]-a[i] for i in range(1,7)]
    metrics={'simulation_seconds':b[0]-a[0],'settling_seconds':5,'samples':len(settled),'delta_xyz_m':delta[:3],
             'delta_roll_pitch_yaw_rad':delta[3:],'max_xy_displacement_m':max(math.hypot(s[1]-a[1],s[2]-a[2]) for s in settled),
             'height_range_m':max(s[3] for s in settled)-min(s[3] for s in settled),
             'roll_range_rad':max(s[4] for s in settled)-min(s[4] for s in settled),
             'pitch_range_rad':max(s[5] for s in settled)-min(s[5] for s in settled),
             'max_linear_speed_m_s':max(math.sqrt(sum(x*x for x in s[7:10])) for s in settled),
             'final_pose':b[1:7], 'controllers':{c.name:c.state for c in controllers},'dynamic':not properties.is_static,
             'tf_links':list(properties.body_names),'joint_names':js.name,'gravity_z':physics.gravity.z}
    wheel_settled=[s for s in wheel_data if s[0]>=start+5]
    assert wheel_settled
    metrics['wheel_bottom_z_range_m']=[min(s[i]-.34 for s in wheel_settled for i in range(1,5)),max(s[i]-.34 for s in wheel_settled for i in range(1,5))]
    metrics['minimum_body_clearance_m']=min(s[5]-.12-.05 for s in wheel_settled)
    metrics['pass']=b[0]-a[0]>=duration-.02 and metrics['max_xy_displacement_m']<.02 and metrics['height_range_m']<.005 and metrics['roll_range_rad']<.005 and metrics['pitch_range_rad']<.005 and metrics['max_linear_speed_m_s']<.02 and metrics['wheel_bottom_z_range_m'][0]>.045 and metrics['wheel_bottom_z_range_m'][1]<.055 and metrics['minimum_body_clearance_m']>.20
    return metrics,samples

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--urdf');p.add_argument('--model',default='shuttle');p.add_argument('--namespace',default='shuttle');p.add_argument('--duration',type=float,default=30);p.add_argument('--out',required=True);a=p.parse_args()
    if a.urdf:result=structure(a.urdf)
    else:
        result,samples=measure(a.model,a.namespace,a.duration)
        Path(a.out+'.samples.json').write_text(json.dumps(samples))
    Path(a.out).write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
    if result.get('pass') is False:raise SystemExit(1)
