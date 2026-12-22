#!/usr/bin/env python3
"""Simulation-localized autopilot and sole drive-command arbiter."""
import json,math,time,threading,subprocess
from pathlib import Path
import rospy
from gazebo_msgs.msg import ModelStates
from sensor_msgs.msg import PointCloud,Range
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import String
from std_srvs.srv import SetBool,SetBoolResponse
from autopilot_core import Pilot,obstacle_distance

class Autopilot:
    def __init__(self):
        root=Path(subprocess.check_output(['rospack','find','listvennichnaya_preview'],text=True).strip())
        self.route=json.loads((root/'data/training_route.json').read_text());self.lock=threading.RLock()
        self.pilot=None;self.active=False;self.pose=None;self.pose_time=0;self.cloud=[];self.cloud_time=0
        self.front=None;self.front_time=0;self.manual=None;self.manual_time=0;self.reason='Ручное управление'
        self.models=[];self.drive_state='';self.speed=0.;self.steer=0.
        self.output=rospy.Publisher('/shuttle/drive_input',AckermannDriveStamped,queue_size=1)
        self.status=rospy.Publisher('/shuttle/autopilot/status',String,queue_size=1,latch=True)
        rospy.Subscriber('/gazebo/model_states',ModelStates,self.models_cb,queue_size=1)
        rospy.Subscriber('/shuttle/lidar/points',PointCloud,self.cloud_cb,queue_size=1)
        rospy.Subscriber('/shuttle/range/front',Range,self.front_cb,queue_size=1)
        rospy.Subscriber('/shuttle/control_status',String,self.drive_cb,queue_size=1)
        rospy.Subscriber('/cmd_drive',AckermannDriveStamped,self.manual_cb,queue_size=1)
        rospy.Service('/shuttle/autopilot/enable',SetBool,self.enable)
        threading.Thread(target=self.loop,daemon=True).start()
    def loop(self):
        while not rospy.is_shutdown():
            self.tick(None);time.sleep(.05)
    def models_cb(self,m):
        with self.lock:
            self.models=m.name
            if 'shuttle' in m.name:
                i=m.name.index('shuttle');self.pose=m.pose[i];self.speed=m.twist[i].linear.x*math.cos(self.yaw())+m.twist[i].linear.y*math.sin(self.yaw());self.pose_time=time.monotonic()
    def yaw(self):
        q=self.pose.orientation;return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    def cloud_cb(self,m):
        with self.lock:self.cloud=[(p.x,p.y,p.z) for p in m.points];self.cloud_time=time.monotonic()
    def front_cb(self,m):
        with self.lock:self.front=m.range;self.front_time=time.monotonic()
    def drive_cb(self,m):self.drive_state=m.data
    def manual_cb(self,m):
        with self.lock:
            self.manual=m;self.manual_time=time.monotonic()
            if self.active and abs(m.drive.speed)>1e-5:self.active=False;self.reason='Ручное управление'
    def enable(self,req):
        with self.lock:
            if not req.data:
                self.active=False;self.manual=None;self.reason='Остановлен';return SetBoolResponse(True,self.reason)
            if 'listvennichnaya_project_route' not in self.models:return SetBoolResponse(False,'Включите предлагаемый маршрут')
            if not self.pose or time.monotonic()-self.pose_time>1:return SetBoolResponse(False,'Нет положения шаттла')
            p=self.pose.position;s=self.route['spawn']
            if math.hypot(p.x-s['x'],p.y-s['y'])>1 or abs(math.atan2(math.sin(self.yaw()-s['yaw']),math.cos(self.yaw()-s['yaw'])))>.25:return SetBoolResponse(False,'Нажмите «На старт» перед запуском')
            if abs(self.speed)>.1:return SetBoolResponse(False,'Дождитесь остановки')
            if 'estop=1' in self.drive_state:return SetBoolResponse(False,'Снимите аварийный стоп')
            self.pilot=Pilot(self.route);self.active=True;self.manual=None;self.reason='Движение';return SetBoolResponse(True,'Автопилот включён')
    def tick(self,_):
        with self.lock:
            now=time.monotonic();speed=steer=0.;distance=40.
            if self.active:
                if 'listvennichnaya_project_route' not in self.models or now-self.pose_time>1 or 'estop=1' in self.drive_state:
                    self.active=False;self.reason='Остановлен: сцена, положение или аварийный стоп'
                elif now-self.cloud_time>2 or now-self.front_time>2:self.reason='Ожидание датчиков'
                else:
                    p=self.pose.position;speed,steer=self.pilot.step(p.x,p.y,self.yaw(),self.speed,rospy.Time.now().to_sec())
                    distance=min(obstacle_distance(self.cloud,steer),self.front if self.front is not None and math.isfinite(self.front) else 40.)
                    speed=min(speed,math.sqrt(max(0,2*.5*(distance-1.5))))
                    self.reason='Препятствие' if distance<1.6 else {'driving':'Движение','stop':'Остановка','finished':'Круг завершён','fault':'Отклонение от маршрута'}.get(self.pilot.state,'')
                    if self.pilot.state in ['finished','fault']:self.active=False;speed=0
            elif self.manual is not None and now-self.manual_time<.3:
                speed=self.manual.drive.speed;steer=self.manual.drive.steering_angle
            if 'mode=await_zero_rearm' in self.drive_state:speed=0.
            msg=AckermannDriveStamped();msg.header.stamp=rospy.Time.now();msg.drive.speed=speed;msg.drive.steering_angle=steer;self.output.publish(msg);self.steer=steer
            self.status.publish(json.dumps(dict(active=self.active,state=self.reason,progress_m=self.pilot.progress if self.pilot else 0,length_m=self.pilot.s[-1] if self.pilot else self.route['length_m'],speed=self.speed,steering=steer,obstacle_m=distance,cross_track_m=self.pilot.error if self.pilot else 0,localization='gazebo_ground_truth'),ensure_ascii=False))

if __name__=='__main__':
    rospy.init_node('shuttle_autopilot');Autopilot();rospy.spin()
