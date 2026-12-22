#!/usr/bin/env python3
"""Test-only Gazebo truth measurements. Never used by the vehicle controller."""
import time,math,json,sys,os,signal,subprocess,pty,termios,fcntl
from pathlib import Path
import numpy as np
import rospy
from ackermann_msgs.msg import AckermannDriveStamped
from sensor_msgs.msg import JointState
from gazebo_msgs.msg import ModelStates,LinkStates
from std_msgs.msg import String
from std_srvs.srv import Empty,Trigger
from controller_manager_msgs.srv import ListControllers,SwitchController,SwitchControllerRequest
from tf.transformations import euler_from_quaternion
out=Path(os.environ.get('VDNKH_DRIVE_TEST_OUTPUT', str(Path.cwd()/'drive_test_results')))
out.mkdir(parents=True,exist_ok=True)

class Probe:
 def __init__(self):
    rospy.init_node('drive_runtime_probe',anonymous=True)
    self.p=rospy.get_param('/shuttle/model_parameters');self.joints={};self.limited=(0,0);self.status='';self.rows=[];self.last_t=-1;self.last_publish_wall=None;self.links={}
    self.pub=rospy.Publisher('/cmd_drive',AckermannDriveStamped,queue_size=1)
    self.subs=[rospy.Subscriber('/shuttle/joint_states',JointState,self.js),rospy.Subscriber('/gazebo/model_states',ModelStates,self.model),rospy.Subscriber('/shuttle/limited_command',AckermannDriveStamped,self.limit),rospy.Subscriber('/shuttle/control_status',String,lambda m:setattr(self,'status',m.data)),rospy.Subscriber('/gazebo/link_states',LinkStates,self.link)]
    for name in ('/gazebo/reset_simulation','/shuttle/emergency_stop','/shuttle/reset_emergency_stop'):rospy.wait_for_service(name,timeout=90)
    deadline=time.monotonic()+90
    while not self.rows or not self.joints or not self.status:
      assert time.monotonic()<deadline,'Missing model/states/control status';time.sleep(.1)
    self.send(0,0,2)
 def js(self,m):self.joints={n:(m.position[i],m.velocity[i],m.effort[i] if i<len(m.effort) else 0) for i,n in enumerate(m.name) if i<len(m.position) and i<len(m.velocity)}
 def limit(self,m):self.limited=(m.drive.speed,m.drive.steering_angle)
 def link(self,m):self.links={n.split('::')[-1]:p.position.z for n,p in zip(m.name,m.pose) if n.startswith('shuttle::')}
 def model(self,m):
    if 'shuttle' not in m.name:return
    t=rospy.get_time()
    if t>=self.last_t and t-self.last_t<.02:return
    self.last_t=t;i=m.name.index('shuttle');p=m.pose[i];v=m.twist[i]
    roll,pitch,yaw=euler_from_quaternion([p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]);c,s=math.cos(yaw),math.sin(yaw);half=self.p['wheelbase']/2
    vx,vy=v.linear.x+v.angular.z*half*s,v.linear.y-v.angular.z*half*c
    row={'t':t,'wall':time.monotonic(),'x':p.position.x,'y':p.position.y,'z':p.position.z,'roll':roll,'pitch':pitch,'yaw':yaw,'rx':p.position.x-half*c,'ry':p.position.y-half*s,'v':vx*c+vy*s,'lateral_v':-vx*s+vy*c,'yaw_rate':v.angular.z,'limited_v':self.limited[0],'limited_a':self.limited[1],'joints':self.joints.copy(),'links':self.links.copy(),'status':self.status}
    self.rows.append(row)
 def publish(self,v,a,stamp=None):
    m=AckermannDriveStamped();m.header.stamp=rospy.Time.now() if stamp is None else stamp;m.drive.speed=v;m.drive.steering_angle=a;self.pub.publish(m);self.last_publish_wall=time.monotonic()
 def phase(self,duration,v=None,a=0,hook=None,wall=False):
    start=time.monotonic() if wall else rospy.get_time();deadline=time.monotonic()+max(60,duration*6);idx=len(self.rows);next_cmd=0
    while (time.monotonic() if wall else rospy.get_time())-start<duration:
      assert time.monotonic()<deadline,'Simulation stalled: '+self.status
      if v is not None and time.monotonic()>=next_cmd:self.publish(v,a);next_cmd=time.monotonic()+.05
      if hook:hook()
      time.sleep(.01)
    return self.rows[idx:]
 def send(self,v,a,duration):return self.phase(duration,v,a)
 def reset(self):
    self.send(0,0,3);rospy.ServiceProxy('/gazebo/reset_simulation',Empty)();time.sleep(.1);self.last_t=-1
    self.send(0,0,2)
    response=rospy.ServiceProxy('/shuttle/reset_emergency_stop',Trigger)()
    assert response.success,response.message
    self.send(0,0,1)
 def mean(self,rows,key='v',last=1):
    assert rows,'No measurement samples';return float(np.mean([r[key] for r in rows if r['t']>=rows[-1]['t']-last]))
 def stopping(self,rows,trigger_t,trigger_wall,initial):
    stable=None;stop=None
    for r in rows:
      if abs(r['v'])<.03:
        if stable is None:stable=r
        if r['t']-stable['t']>=.25:stop=stable;break
      else:stable=None
    assert stop is not None,'Did not stop: '+str(rows[-1]['v'])
    before=[initial]+[r for r in rows if r['t']<=stop['t']]
    path=sum(math.hypot(b['rx']-a['rx'],b['ry']-a['ry']) for a,b in zip(before,before[1:]))
    onset=next((r for r in rows if r['limited_v']<initial['limited_v']-.015),None)
    return {'initial_actual_speed_m_s':initial['v'],'stop_time_sim_s':stop['t']-trigger_t,'stop_time_wall_s':stop['wall']-trigger_wall,'path_m':path,'target_brake_onset_wall_s':None if onset is None else onset['wall']-trigger_wall,'final_actual_speed_m_s':rows[-1]['v']}
 def save(self,name,result,start):
    (out/(name+'.json')).write_text(json.dumps(result,indent=2));(out/(name+'_samples.json')).write_text(json.dumps(self.rows[start:]));print(name+': '+json.dumps(result),flush=True)

if __name__=='__main__':
 p=Probe();begin=len(p.rows)
 try:
  if sys.argv[1]=='smoke':
    p.reset();still=p.phase(5);moving=p.send(1,0,5);initial=p.rows[-1];t=rospy.get_time();wall=time.monotonic();braking=p.send(0,0,3)
    result={'standing_speed':max(abs(r['v']) for r in still),'steady_speed':p.mean(moving),'side_drift_m':moving[-1]['ry']-moving[0]['ry'],'status':p.status,'braking':p.stopping(braking,t,wall,initial),'joint_velocities':{k:v[1] for k,v in moving[-1]['joints'].items()},'efforts':{k:v[2] for k,v in moving[-1]['joints'].items()}}
    p.save('smoke',result,begin)
 finally:
  p.send(0,0,2)
