#!/usr/bin/env python3
"""A verification-only drive using Gazebo truth, not autonomous navigation."""
from drive_probe import *
import argparse,importlib.util
parser=argparse.ArgumentParser();parser.add_argument('--repo',type=Path,required=True);args=parser.parse_args()
sys.path.insert(0,str(args.repo/'vdnkh_map_tools/scripts'))
from generate_scene import frame,heading
p=Probe();start=len(p.rows)
stations=np.arange(-120.,-48.,.1);path=np.array([frame(float(x),-2.) for x in stations])
L=p.p['wheelbase'];lookahead=4.;deadline=time.monotonic()+240;next_command=0;max_cross=0;last_index=0
try:
 while True:
    assert time.monotonic()<deadline,'Road scenario time limit: '+p.status
    row=p.rows[-1];rear=np.array([row['rx'],row['ry']]);idx=int(np.argmin(np.sum((path-rear)**2,axis=1)));last_index=max(last_index,idx)
    tangent=heading(float(stations[idx]));error=float((rear-path[idx])@np.array([-math.sin(tangent),math.cos(tangent)]));max_cross=max(max_cross,abs(error))
    assert abs(error)<.55,('Lane tracking error',error,row['x'],row['y'])
    if last_index>=len(path)-3:break
    target=path[min(len(path)-1,idx+int(lookahead/.1))];dx,dy=target-rear;distance=math.hypot(dx,dy)
    alpha=math.atan2(dy,dx)-row['yaw'];delta=math.atan(L*2*math.sin(alpha)/max(distance,.3))
    speed=min(1.,math.sqrt(max(.04,2.*max(0.,stations[-1]-stations[idx]))))
    if time.monotonic()>=next_command:p.publish(speed,delta);next_command=time.monotonic()+.05
    time.sleep(.01)
 initial=p.rows[-1];t=rospy.get_time();wall=time.monotonic();braking=p.send(0,0,4)
 rows=p.rows[start:];stopped=p.stopping(braking,t,wall,initial)
 max_roll=max(abs(r['roll']) for r in rows);max_pitch=max(abs(r['pitch']) for r in rows)
 assert max_roll<.03 and max_pitch<.03
 result={'label':'scripted verification using Gazebo truth; not autonomous navigation','duration_sim_s':rows[-1]['t']-rows[0]['t'],'start_rear_xy_m':[rows[0]['rx'],rows[0]['ry']],'end_rear_xy_m':[rows[-1]['rx'],rows[-1]['ry']],'start_end_heading_rad':[rows[0]['yaw'],rows[-1]['yaw']],'max_lane_center_error_m':max_cross,'max_abs_roll_rad':max_roll,'max_abs_pitch_rad':max_pitch,'maximum_actual_rear_speed_m_s':max(abs(r['v']) for r in rows),'braking':stopped,'map_generator_modified':False}
 p.save('road_curve',result,start)
finally:p.send(0,0,2)
