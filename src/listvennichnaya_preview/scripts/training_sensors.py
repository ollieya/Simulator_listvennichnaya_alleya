#!/usr/bin/env python3
"""Add real Gazebo sensors to the existing vehicle without changing its mechanics."""
import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET


def element(parent, tag, text=None, **attrs):
    child = ET.SubElement(parent, tag, attrs)
    if text is not None:
        child.text = str(text)
    return child


def attach(robot):
    def mount(name, xyz, rpy, shape, size):
        link = element(robot, 'link', name=name)
        inertia = element(link, 'inertial')
        element(inertia, 'mass', value='0.05')
        element(inertia, 'inertia', ixx='.001', iyy='.001', izz='.001', ixy='0', ixz='0', iyz='0')
        visual = element(link, 'visual')
        geom = element(visual, 'geometry')
        element(geom, shape, **size)
        material = element(visual, 'material', name=name+'_paint')
        element(material, 'color', rgba='0.03 0.12 0.16 1')
        joint = element(robot, 'joint', name=name+'_fixed', type='fixed')
        element(joint, 'parent', link='base_link')
        element(joint, 'child', link=name)
        element(joint, 'origin', xyz=xyz, rpy=rpy)
        gazebo = element(robot, 'gazebo', reference=name)
        element(gazebo, 'material', 'Gazebo/Black')
        # Retain frame IDs even though Gazebo merges fixed links.
        return gazebo

    lidar = mount('lidar_link', '0 0 2.40', '0 0 0', 'cylinder', dict(radius='.13', length='.15'))
    sensor = element(lidar, 'sensor', name='lidar16', type='ray')
    element(sensor, 'always_on', 'true'); element(sensor, 'update_rate', '5')
    element(sensor, 'visualize', 'false')
    ray = element(sensor, 'ray'); scan = element(ray, 'scan')
    for axis, samples, lower, upper in [('horizontal', 180, -math.pi, math.pi-2*math.pi/180),
                                         ('vertical', 16, -math.pi/12, math.pi/12)]:
        block = element(scan, axis)
        for key, value in [('samples', samples), ('resolution', 1), ('min_angle', lower), ('max_angle', upper)]:
            element(block, key, value)
    distance = element(ray, 'range')
    for key, value in [('min', .2), ('max', 40), ('resolution', .02)]: element(distance, key, value)
    plugin = element(sensor, 'plugin', name='lidar_cloud', filename='libgazebo_ros_block_laser.so')
    for key, value in [('robotNamespace','/shuttle'), ('topicName','lidar/points'), ('frameName','lidar_link'), ('gaussianNoise',0.0)]:
        element(plugin, key, value)

    for name, xyz, yaw in [('front','2.80 0 1.35',0), ('rear','-2.80 0 1.35',math.pi)]:
        frame = name+'_camera_link'
        gazebo = mount(frame, xyz, '0 0 '+str(yaw), 'box', dict(size='.12 .18 .12'))
        # ROS optical frame: x right, y down, z forward.
        element(robot, 'link', name=name+'_camera_optical')
        joint = element(robot, 'joint', name=name+'_optical_fixed', type='fixed')
        element(joint, 'parent', link=frame); element(joint, 'child', link=name+'_camera_optical')
        element(joint, 'origin', xyz='0 0 0', rpy='-1.57079632679 0 -1.57079632679')
        sensor = element(gazebo, 'sensor', name=name+'_camera', type='camera')
        element(sensor, 'always_on','true'); element(sensor,'update_rate',4)
        camera = element(sensor,'camera'); element(camera,'horizontal_fov',1.40)
        image = element(camera,'image')
        for key,value in [('width',480),('height',300),('format','R8G8B8')]:element(image,key,value)
        clip = element(camera,'clip'); element(clip,'near',.08); element(clip,'far',80)
        plugin = element(sensor,'plugin',name=name+'_camera_ros',filename='libgazebo_ros_camera.so')
        for key,value in [('robotNamespace','/shuttle'),('cameraName',name+'_camera'),('imageTopicName','image_raw'),
                          ('cameraInfoTopicName','camera_info'),('frameName',name+'_camera_optical')]:element(plugin,key,value)

    for name,xyz,yaw in [('front','2.81 0 .45',0),('rear','-2.81 0 .45',math.pi),
                          ('left','0 1.09 .45',math.pi/2),('right','0 -1.09 .45',-math.pi/2)]:
        gazebo = mount('range_'+name+'_link',xyz,'0 0 '+str(yaw),'cylinder',dict(radius='.04',length='.04'))
        sensor = element(gazebo,'sensor',name='range_'+name,type='ray')
        element(sensor,'always_on','true'); element(sensor,'update_rate',10)
        ray = element(sensor,'ray'); scan = element(ray,'scan'); horizontal = element(scan,'horizontal')
        for key,value in [('samples',5),('resolution',1),('min_angle',-.08),('max_angle',.08)]:element(horizontal,key,value)
        distance = element(ray,'range')
        for key,value in [('min',.1),('max',8),('resolution',.01)]:element(distance,key,value)
        plugin = element(sensor,'plugin',name='range_'+name+'_ros',filename='libgazebo_ros_range.so')
        for key,value in [('robotNamespace','/shuttle'),('topicName','range/'+name),('frameName','range_'+name+'_link'),
                          ('radiation','ultrasound'),('fov',.16),('gaussianNoise',0.0),('updateRate',10)]:element(plugin,key,value)

    gazebo = element(robot,'gazebo',reference='base_link')
    sensor = element(gazebo,'sensor',name='imu',type='imu')
    element(sensor,'always_on','true'); element(sensor,'update_rate',25)
    plugin = element(sensor,'plugin',name='imu_ros',filename='libgazebo_ros_imu_sensor.so')
    for key,value in [('robotNamespace','/shuttle'),('topicName','imu'),('bodyName','base_link'),
                      ('frameName','base_link'),('gaussianNoise',0.0),('updateRateHZ',25),('initialOrientationAsReference','false')]:element(plugin,key,value)
    return robot


def vehicle_xml():
    root = Path(subprocess.check_output(['rospack','find','vehicle_description'],text=True).strip())
    xml = subprocess.check_output(['xacro',str(root/'urdf/shuttle.urdf.xacro'), 'drive:=true',
                                   'robot_namespace:=shuttle','parameters:='+str(root/'config/shuttle.yaml')],text=True)
    return ET.tostring(attach(ET.fromstring(xml)),encoding='unicode')


if __name__ == '__main__':
    print(vehicle_xml())
