#!/usr/bin/env python3
"""Wheel odometry and deliberately simple image-based teaching detections."""
import json
import math
import threading
import cv2
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse


def detect(rgb):
    """Color/shape heuristic, operating only on camera pixels, not world object IDs."""
    hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV)
    output=rgb.copy(); detections=[]
    h,w=rgb.shape[:2]
    white=cv2.inRange(hsv,(0,0,155),(180,65,255))
    road=white.copy();road[:int(h*.6),:]=0
    road[:,:int(w*.15)]=0;road[:,int(w*.85):]=0
    lines=cv2.HoughLinesP(road,1,math.pi/180,8,minLineLength=8,maxLineGap=5)
    if lines is not None:
        for line in lines[:24]:
            x1,y1,x2,y2=line[0];cv2.line(output,(x1,y1),(x2,y2),(0,255,160),2)
        detections.append(dict(label='marking candidates',segments=min(24,len(lines)),method='color_and_line_heuristic'))
    return output,detections


class Runtime:
    def __init__(self):
        self.lock=threading.Lock();self.x=self.y=self.yaw=0.;self.last=None
        self.radius=rospy.get_param('/shuttle/model_parameters/wheel_radius',.34)
        self.track=rospy.get_param('/shuttle/model_parameters/rear_track',1.84)
        self.odom=rospy.Publisher('/shuttle/odom',Odometry,queue_size=2)
        self.tf=tf2_ros.TransformBroadcaster()
        rospy.Service('/shuttle/reset_odometry',Trigger,self.reset)
        rospy.Subscriber('/shuttle/joint_states',JointState,self.joints,queue_size=1)
        self.images={};self.reports={};self.subscribers=[]
        for camera in ['front','rear']:
            self.images[camera]=rospy.Publisher('/shuttle/'+camera+'_camera/detections_image',Image,queue_size=1)
            self.reports[camera]=rospy.Publisher('/shuttle/'+camera+'_camera/detections',String,queue_size=1)
            self.subscribers.append(rospy.Subscriber('/shuttle/'+camera+'_camera/image_raw',Image,self.image,camera,queue_size=1,buff_size=2**22))

    def reset(self,_):
        with self.lock:self.x=self.y=self.yaw=0.;self.last=None
        return TriggerResponse(True,'Wheel odometry reset; physical pose unchanged')

    def joints(self,msg):
        wheels=dict(zip(msg.name,msg.velocity))
        if not all(name in wheels for name in ['rear_left_wheel_joint','rear_right_wheel_joint']):return
        left=wheels['rear_left_wheel_joint']*self.radius;right=wheels['rear_right_wheel_joint']*self.radius
        speed=(left+right)/2;omega=(right-left)/self.track
        # Rear axle integration; base_link lies half a wheelbase ahead of it.
        half=rospy.get_param('/shuttle/model_parameters/wheelbase',3.2)/2
        with self.lock:
            stamp=msg.header.stamp;dt=(stamp-self.last).to_sec() if self.last else 0;self.last=stamp
            if dt<0:self.x=self.y=self.yaw=0.;dt=0
            if 0<dt<.5:
                mid=self.yaw+omega*dt/2
                self.x+=(speed*math.cos(mid)-half*omega*math.sin(mid))*dt
                self.y+=(speed*math.sin(mid)+half*omega*math.cos(mid))*dt
                self.yaw=math.atan2(math.sin(self.yaw+omega*dt),math.cos(self.yaw+omega*dt))
            odom=Odometry();odom.header.stamp=stamp;odom.header.frame_id='odom';odom.child_frame_id='base_link'
            odom.pose.pose.position.x=self.x;odom.pose.pose.position.y=self.y
            odom.pose.pose.orientation.z=math.sin(self.yaw/2);odom.pose.pose.orientation.w=math.cos(self.yaw/2)
            odom.twist.twist.linear.x=speed;odom.twist.twist.linear.y=half*omega;odom.twist.twist.angular.z=omega
            # Nonzero engineering estimates; these are not calibrated covariance values.
            for index,value in [(0,.02),(7,.02),(14,1e3),(21,1e3),(28,1e3),(35,.04)]:
                odom.pose.covariance[index]=value;odom.twist.covariance[index]=value
            self.odom.publish(odom)
            transform=TransformStamped();transform.header=odom.header;transform.child_frame_id='base_link'
            transform.transform.translation.x=self.x;transform.transform.translation.y=self.y
            transform.transform.rotation=odom.pose.pose.orientation;self.tf.sendTransform(transform)

    def image(self,msg,camera):
        if msg.encoding not in ['rgb8','bgr8']:return
        data=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3)
        if msg.encoding=='bgr8':data=data[:,:,::-1]
        annotated,objects=detect(data)
        result=Image();result.header=msg.header;result.height=msg.height;result.width=msg.width
        result.encoding='rgb8';result.step=msg.width*3;result.data=annotated.tobytes()
        self.images[camera].publish(result)
        self.reports[camera].publish(json.dumps(dict(stamp=msg.header.stamp.to_sec(),detections=objects)))


if __name__=='__main__':
    rospy.init_node('training_runtime');Runtime();rospy.spin()
