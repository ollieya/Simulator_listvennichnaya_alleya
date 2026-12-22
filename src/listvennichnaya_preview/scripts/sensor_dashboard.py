#!/usr/bin/env python3
"""Small ROS/Tk live dashboard, no web server or additional Python packages."""
import json
import math
from pathlib import Path
import subprocess
import threading
import time
import tkinter as tk
from tkinter import ttk
import numpy as np
import rospy
from ackermann_msgs.msg import AckermannDriveStamped
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import GetWorldProperties, SetModelState
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, PointCloud, Range, Imu
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger, SetBool


def lidar_objects(points):
    """Group nearby returns at vehicle height; no semantic object labels implied."""
    cells={};step=.65
    for p in points:
        x,y,z=p.x,p.y,p.z
        if not all(math.isfinite(v) for v in [x,y,z]) or x*x+y*y+z*z>=39.95**2:continue
        if abs(x)<2.9 and abs(y)<1.15:continue
        if not -2.35<z<-.18:continue
        cells.setdefault((math.floor(x/step),math.floor(y/step)),[]).append((x,y,z))
    remaining=set(cells);groups=[]
    while remaining:
        seed=remaining.pop();pending=[seed];cluster=[]
        while pending:
            cell=pending.pop();cluster.extend(cells[cell])
            for dx in [-1,0,1]:
                for dy in [-1,0,1]:
                    neighbor=(cell[0]+dx,cell[1]+dy)
                    if neighbor in remaining:remaining.remove(neighbor);pending.append(neighbor)
        if len(cluster)<3:continue
        distance=min(math.hypot(max(abs(p[0])-2.75,0),max(abs(p[1])-1.05,0)) for p in cluster)
        groups.append(dict(points=len(cluster),distance=distance,
                           bbox=[min(p[0] for p in cluster),min(p[1] for p in cluster),
                                 max(p[0] for p in cluster),max(p[1] for p in cluster)]))
    return sorted(groups,key=lambda g:g['distance'])


class Dashboard:
    def __init__(self):
        self.window=tk.Tk();self.window.title('Датчики');self.window.geometry('1060x800')
        style=ttk.Style();style.theme_use('default')
        style.configure('TLabel',font=('DejaVu Sans',10))
        self.lock=threading.Lock();self.data={};self.received={};self.photos={};self.keys=set();self.steering=0.;self.busy=False
        self.cmd=rospy.Publisher('/cmd_drive',AckermannDriveStamped,queue_size=1)
        self.subscribers=[];self.last_tick=time.monotonic();self.last_poll=0;self.closing=False
        root=Path(subprocess.check_output(['rospack','find','listvennichnaya_preview'],text=True).strip())
        self.route=json.loads((root/'data/training_route.json').read_text())
        top=ttk.Frame(self.window);top.pack(fill='x',padx=12,pady=8)
        self.project=tk.BooleanVar(value=False)
        self.checkbox=ttk.Checkbutton(top,text='Маршрут',variable=self.project,command=self.toggle_route)
        self.checkbox.pack(side='left')
        self.auto=tk.BooleanVar(value=False)
        ttk.Checkbutton(top,text='Автопилот',variable=self.auto,command=self.toggle_auto).pack(side='left',padx=5)
        self.auto_info=tk.StringVar(value='')
        ttk.Label(self.window,textvariable=self.auto_info).pack(fill='x',padx=12)
        self.subscribe('autopilot','/shuttle/autopilot/status',String)
        ttk.Button(top,text='На старт',command=self.reset_pose).pack(side='left',padx=7)
        ttk.Button(top,text='Пауза',command=lambda:self.service('/gazebo/pause_physics',Empty)).pack(side='left',padx=3)
        ttk.Button(top,text='Продолжить',command=lambda:self.service('/gazebo/unpause_physics',Empty)).pack(side='left',padx=3)
        ttk.Button(top,text='Сброс одометрии',command=lambda:self.service('/shuttle/reset_odometry',Trigger)).pack(side='left',padx=3)
        self.status=tk.StringVar(value='');ttk.Label(self.window,textvariable=self.status,wraplength=1000).pack(fill='x',padx=12)
        cameras=ttk.Frame(self.window);cameras.pack(fill='x',padx=10)
        self.camera_labels={}
        for camera,title in [('front','Передняя камера'),('rear','Задняя камера')]:
            frame=ttk.Frame(cameras);frame.pack(side='left',expand=True)
            ttk.Label(frame,text=title).pack()
            self.photos[camera]=tk.PhotoImage(width=480,height=300)
            label=tk.Label(frame,bg='black',image=self.photos[camera],width=480,height=300);label.pack();self.camera_labels[camera]=label
            self.subscribe(camera, '/shuttle/'+camera+'_camera/detections_image',Image)
            self.subscribe(camera+'_detect','/shuttle/'+camera+'_camera/detections',String)
        self.info=tk.StringVar();ttk.Label(self.window,textvariable=self.info).pack(anchor='w',padx=12,pady=6)
        lower=ttk.Frame(self.window);lower.pack(fill='both',expand=True,padx=12)
        self.scan=tk.Canvas(lower,width=600,height=300,bg='#101d2b',highlightthickness=0);self.scan.pack(side='left',fill='both',expand=True)
        side=ttk.Frame(lower);side.pack(side='left',fill='both',padx=12)
        self.ranges=tk.StringVar();ttk.Label(side,textvariable=self.ranges,justify='left').pack(anchor='w')
        ttk.Label(side,text='Лидар: 16 лучей').pack(anchor='w',pady=(12,3))
        zoom=ttk.Frame(side);zoom.pack(anchor='w')
        ttk.Label(zoom,text='Масштаб, м').pack(side='left',padx=(0,8))
        self.view_range=tk.StringVar(value='20')
        ttk.Combobox(zoom,textvariable=self.view_range,values=['10','20','40'],state='readonly',width=4).pack(side='left')
        self.show_ground=tk.BooleanVar(value=False)
        ttk.Checkbutton(side,text='Земля',variable=self.show_ground).pack(anchor='w',pady=4)
        self.objects_info=tk.StringVar(value='Объекты: —')
        ttk.Label(side,textvariable=self.objects_info,justify='left').pack(anchor='w',pady=6)
        self.cloud_key=None;self.groups=[]
        controls=ttk.Frame(self.window);controls.pack(fill='x',padx=12,pady=8)
        for title,key in [('Вперёд (W)','w'),('Назад (S)','s'),('Влево (A)','a'),('Вправо (D)','d')]:
            button=ttk.Button(controls,text=title);button.pack(side='left',padx=3,pady=6)
            button.bind('<ButtonPress-1>',lambda event,k=key:self.keys.add(k))
            button.bind('<ButtonRelease-1>',lambda event,k=key:self.keys.discard(k))
        ttk.Button(controls,text='Прямо (C)',command=lambda:setattr(self,'steering',0.)).pack(side='left',padx=3)
        ttk.Button(controls,text='Стоп (Пробел)',command=self.stop).pack(side='left',padx=8)
        ttk.Button(controls,text='Аварийный стоп',command=lambda:self.service('/shuttle/emergency_stop',Trigger)).pack(side='left',padx=5)
        ttk.Button(controls,text='Разблокировать',command=lambda:self.service('/shuttle/reset_emergency_stop',Trigger)).pack(side='left')
        self.window.bind('<KeyPress>',self.key_down);self.window.bind('<KeyRelease>',self.key_up)
        self.window.bind('<FocusOut>',lambda event:self.window.after_idle(self.stop_if_unfocused))
        self.window.protocol('WM_DELETE_WINDOW',self.close)
        for name,topic,kind in [('cloud','/shuttle/lidar/points',PointCloud),('odom','/shuttle/odom',Odometry),('imu','/shuttle/imu',Imu)]:self.subscribe(name,topic,kind)
        for name in ['front','rear','left','right']:self.subscribe('range_'+name,'/shuttle/range/'+name,Range)
        self.window.after(100,self.tick)

    def subscribe(self,key,topic,kind):
        def receive(msg):
            with self.lock:self.data[key]=msg;self.received[key]=time.monotonic()
        self.subscribers.append(rospy.Subscriber(topic,kind,receive,queue_size=1,buff_size=2**22))

    def worker(self,action):
        if self.busy:return
        self.busy=True
        def run():
            try:
                result=action();message=str(result) if isinstance(result,str) else ''
                self.window.after(0,lambda:self.status.set(message[-350:]))
            except Exception as error:
                message=str(error);self.window.after(0,lambda:self.status.set('Ошибка: '+message[-350:]))
            finally:self.busy=False
        threading.Thread(target=run,daemon=True).start()

    def service(self,name,kind):
        self.stop()
        self.worker(lambda:rospy.ServiceProxy(name,kind)())

    def toggle_auto(self):
        requested=self.auto.get();self.keys.clear();self.publish(0.)
        def action():
            response=rospy.ServiceProxy('/shuttle/autopilot/enable',SetBool)(requested)
            if not response.success:raise RuntimeError(response.message)
            return response.message
        self.worker(action)

    def cancel_auto(self):
        if self.auto.get():
            self.auto.set(False)
            try:rospy.ServiceProxy('/shuttle/autopilot/enable',SetBool)(False)
            except rospy.ServiceException:pass

    def toggle_route(self):
        visible=self.project.get();self.stop()
        def toggle():
            completed=subprocess.run(['rosrun','listvennichnaya_preview','preview_layers.py','on' if visible else 'off','--layer','project'],
                                     stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=95)
            if completed.returncode:raise RuntimeError(completed.stdout)
            return 'Маршрут включён' if visible else 'Маршрут выключен'
        self.worker(toggle)

    def reset_pose(self):
        self.stop()
        def reset():
            names=rospy.ServiceProxy('/gazebo/get_world_properties',GetWorldProperties)().model_names
            if 'listvennichnaya_project_route' not in names:raise RuntimeError('Сначала включите галочку маршрута')
            state=ModelState();state.model_name='shuttle';state.reference_frame='world'
            spawn=self.route['spawn'];state.pose.position.x=spawn['x'];state.pose.position.y=spawn['y'];state.pose.position.z=spawn['z']
            state.pose.orientation.z=math.sin(spawn['yaw']/2);state.pose.orientation.w=math.cos(spawn['yaw']/2)
            result=rospy.ServiceProxy('/gazebo/set_model_state',SetModelState)(state)
            if not result.success:raise RuntimeError(result.status_message)
            rospy.ServiceProxy('/shuttle/reset_odometry',Trigger)()
            return 'На старте'
        self.worker(reset)

    def key_down(self,event):
        key=event.keysym.lower()
        if key=='space':self.stop()
        elif key=='c':self.steering=0.
        elif key in ['w','s','a','d']:self.keys.add(key)

    def key_up(self,event):self.keys.discard(event.keysym.lower())

    def publish(self,speed):
        if rospy.is_shutdown():return
        msg=AckermannDriveStamped();msg.header.stamp=rospy.Time.now();msg.drive.speed=speed;msg.drive.steering_angle=self.steering
        try:self.cmd.publish(msg)
        except rospy.ROSException:pass

    def stop(self):self.cancel_auto();self.keys.clear();self.publish(0.)

    def stop_if_unfocused(self):
        if self.closing:return
        focused=self.window.focus_displayof()
        if not self.auto.get() and (focused is None or focused.winfo_toplevel()!=self.window):self.stop()

    def poll_presence(self):
        try:
            response=rospy.ServiceProxy('/gazebo/get_world_properties',GetWorldProperties)()
            self.window.after(0,lambda:self.project.set('listvennichnaya_project_route' in response.model_names))
        except rospy.ServiceException:pass

    def tick(self):
        if self.closing:return
        if rospy.is_shutdown():self.close();return
        now=time.monotonic();dt=min(.2,now-self.last_tick);self.last_tick=now
        self.steering=max(-.42,min(.42,self.steering+(.3*dt if 'a' in self.keys else 0)-(.3*dt if 'd' in self.keys else 0)))
        self.publish(1. if 'w' in self.keys else -.3 if 's' in self.keys else 0.)
        with self.lock:data=dict(self.data);received=dict(self.received)
        if data.get('autopilot'):
            auto=json.loads(data['autopilot'].data);self.auto.set(auto['active'])
            self.auto_info.set('%s  ·  %.0f / %.0f м'%(auto['state'],auto['progress_m'],auto['length_m']))
        for camera,label in self.camera_labels.items():
            msg=data.get(camera)
            if msg is not None:
                pixels=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3)
                photo=tk.PhotoImage(data=('P6\n%d %d\n255\n'%(msg.width,msg.height)).encode()+pixels.tobytes(),format='PPM');label.configure(image=photo,width=480,height=300)
                self.photos[camera]=photo
        odom=data.get('odom');imu=data.get('imu')
        if odom:
            p=odom.pose.pose.position;q=odom.pose.pose.orientation
            yaw=math.degrees(math.atan2(2*q.w*q.z,1-2*q.z*q.z))
            self.info.set('Одометрия: x=%+.2f м  y=%+.2f м  курс=%+.1f°    v=%+.2f м/с    руль=%+.2f рад' % (p.x,p.y,yaw,odom.twist.twist.linear.x,self.steering))
        lines=['Дальномеры, м']
        for name,title in [('front','Спереди'),('rear','Сзади'),('left','Слева'),('right','Справа')]:
            key='range_'+name;msg=data.get(key)
            value='—' if not msg else ('> %.0f'%msg.max_range if not math.isfinite(msg.range) or msg.range>=msg.max_range else '%.2f'%msg.range)
            if now-received.get(key,0)>2:value='—'
            lines.append(title+': '+value)
        if imu:lines.append('IMU: %+.3f рад/с'%imu.angular_velocity.z)
        self.ranges.set('\n'.join(lines))
        self.render_lidar(data,received,now)
        if now-self.last_poll>3 and not self.busy:
            self.last_poll=now;threading.Thread(target=self.poll_presence,daemon=True).start()
        self.window.after(100,self.tick)

    def render_lidar(self,data,received,now):
        scan=self.scan;scan.delete('all')
        width=max(480,scan.winfo_width());height=max(220,scan.winfo_height())
        extent=float(self.view_range.get());cx,cy=width/2,height/2
        scale=(min(width,height)-60)/(2*extent)
        def screen(x,y):return cx-y*scale,cy-x*scale
        for radius in [extent/4,extent/2,extent*3/4,extent]:
            r=radius*scale
            scan.create_oval(cx-r,cy-r,cx+r,cy+r,outline='#2b4157')
            scan.create_text(cx+r-10,cy+11,text='%g м'%radius,fill='#8da6ba',font=('DejaVu Sans',8))
        scan.create_line(cx,26,cx,height-25,fill='#294056',dash=(3,5))
        scan.create_line(cx-extent*scale,cy,cx+extent*scale,cy,fill='#294056',dash=(3,5))
        scan.create_text(cx,13,text='Вперёд ↑',fill='#e2edf5')
        scan.create_text(cx,height-13,text='Назад',fill='#8da6ba')
        scan.create_text(12,cy,text='Слева',anchor='w',fill='#8da6ba')
        scan.create_text(width-12,cy,text='Справа',anchor='e',fill='#8da6ba')
        cloud=data.get('cloud');visible=0
        if cloud:
            cloud_key=(cloud.header.stamp.to_nsec(),len(cloud.points))
            if cloud_key!=self.cloud_key:self.groups=lidar_objects(cloud.points);self.cloud_key=cloud_key
            for p in cloud.points:
                if not all(math.isfinite(v) for v in [p.x,p.y,p.z]) or p.x*p.x+p.y*p.y+p.z*p.z>=39.95**2:continue
                if abs(p.x)<2.9 and abs(p.y)<1.15:continue
                if math.hypot(p.x,p.y)>extent:continue
                ground=p.z<-2.45
                if ground and not self.show_ground.get():continue
                x,y=screen(p.x,p.y);visible+=1
                color='#425166' if ground else '#4fc3ef' if p.z<-.18 else '#7291b2'
                scan.create_rectangle(x,y,x+2,y+2,fill=color,outline='')
        # Body footprint and heading; all distances below are to the body edge.
        x0,y0=screen(2.75,1.05);x1,y1=screen(-2.75,-1.05)
        scan.create_rectangle(x0,y0,x1,y1,fill='#dce7ee',outline='#ffffff',width=1)
        scan.create_polygon(cx,cy-2.2*scale,cx-.6*scale,cy-.7*scale,cx+.6*scale,cy-.7*scale,fill='#263e51')
        for side,origin,direction in [('front',(2.81,0),(1,0)),('rear',(-2.81,0),(-1,0)),
                                       ('left',(0,1.09),(0,1)),('right',(0,-1.09),(0,-1))]:
            key='range_'+side;msg=data.get(key)
            if msg is None or now-received.get(key,0)>2:continue
            hit=math.isfinite(msg.range) and msg.range<msg.max_range
            distance=max(0,min(msg.max_range,msg.range)) if hit else msg.max_range
            a=screen(*origin);b=screen(origin[0]+direction[0]*distance,origin[1]+direction[1]*distance)
            scan.create_line(*a,*b,fill='#f0cb69',width=1,dash=() if hit else (3,4))
            if hit:scan.create_oval(b[0]-3,b[1]-3,b[0]+3,b[1]+3,fill='#f0cb69',outline='')
        for index,group in enumerate(self.groups[:8],1):
            xmin,ymin,xmax,ymax=group['bbox']
            nearest_x=max(xmin,0)-max(-xmax,0);nearest_y=max(ymin,0)-max(-ymax,0)
            if math.hypot(nearest_x,nearest_y)>extent:continue
            x0,y0=screen(xmax,ymax);x1,y1=screen(xmin,ymin)
            x0=max(6,x0-4);y0=max(28,y0-4);x1=min(width-6,x1+4);y1=min(height-28,y1+4)
            color='#ff7467' if group['distance']<1 else '#f7ad54'
            scan.create_rectangle(x0,y0,x1,y1,outline=color,width=2)
            scan.create_text(x0,y0-8,anchor='w',text='%d · %.1f м'%(index,group['distance']),fill=color,font=('DejaVu Sans',9,'bold'))
        for i,(label,color) in enumerate([('Точки','#4fc3ef'),('Объекты','#f7ad54'),('Дальномеры','#f0cb69')]):
            y=15+i*19;scan.create_rectangle(12,y-4,19,y+3,fill=color,outline='')
            scan.create_text(26,y,anchor='w',text=label,fill='#c7d8e6',font=('DejaVu Sans',9))
        self.objects_info.set('Объекты: %d\nДо ближайшего: %.1f м'%(len(self.groups),self.groups[0]['distance']) if self.groups else 'Объекты: 0')
        if now-received.get('cloud',0)>2:
            scan.create_text(width-12,15,anchor='e',text='Нет обновлений',fill='#f0cb69')

    def close(self):
        if self.closing:return
        self.closing=True;self.stop();self.window.destroy()
        if not rospy.is_shutdown():rospy.signal_shutdown('Dashboard closed')


if __name__=='__main__':
    rospy.init_node('sensor_dashboard',disable_signals=True)
    dashboard=Dashboard();dashboard.window.mainloop()
