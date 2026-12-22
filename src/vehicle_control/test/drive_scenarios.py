#!/usr/bin/env python3
from drive_probe import *

p=Probe();suite=sys.argv[1];results={};all_start=len(p.rows)
def finish(name,result,start):
    results[name]=result;p.save(name,result,start)
    (out/(suite+'_results.json')).write_text(json.dumps(results,indent=2))
def stopped(rows):assert abs(p.mean(rows))<.03,('Not stopped',p.mean(rows),p.status)
def reset():p.reset()
try:
 if suite=='mechanics':
    reset();begin=len(p.rows);rows=p.phase(20);stopped(rows)
    result={'duration_sim_s':rows[-1]['t']-rows[0]['t'],'xy_displacement_m':math.hypot(rows[-1]['x']-rows[0]['x'],rows[-1]['y']-rows[0]['y']),'max_actual_speed_m_s':max(abs(r['v']) for r in rows),'height_range_m':max(r['z'] for r in rows)-min(r['z'] for r in rows)}
    assert result['xy_displacement_m']<.03;finish('drive_standing',result,begin)
    reset();begin=len(p.rows);rows=p.send(2,0,7);speed=p.mean(rows);assert 1.85<speed<2.15,speed
    ramp=[r for r in rows if .3<r['limited_v']<1.7];command_acc=float(np.polyfit([r['t'] for r in ramp],[r['limited_v'] for r in ramp],1)[0]);actual_acc=float(np.polyfit([r['t'] for r in ramp],[r['v'] for r in ramp],1)[0])
    j=rows[-1]['joints'];initial=p.rows[-1];t=rospy.get_time();wall=time.monotonic();brake=p.send(0,0,4);stop=p.stopping(brake,t,wall,initial)
    assert abs(rows[-1]['ry']-rows[0]['ry'])<.1
    assert abs(j['front_left_wheel_joint'][2])<1e-9 and abs(j['front_right_wheel_joint'][2])<1e-9
    finish('straight_and_braking',{'requested_speed_m_s':2,'actual_steady_rear_axle_speed_m_s':speed,'command_acceleration_m_s2':command_acc,'actual_acceleration_fit_m_s2':actual_acc,'rear_axle_side_drift_m':rows[-1]['ry']-rows[0]['ry'],'front_passive_angular_speeds_rad_s':[j['front_left_wheel_joint'][1],j['front_right_wheel_joint'][1]],'front_applied_torques_Nm':[j['front_left_wheel_joint'][2],j['front_right_wheel_joint'][2]],'braking':stop},begin)
    for sign,label in ((1,'left'),(-1,'right')):
      reset();begin=len(p.rows);rows=p.send(.5,sign*.35,14);tail=[r for r in rows if r['t']>rows[-1]['t']-5];curvature=float(np.mean([r['yaw_rate']/r['v'] for r in tail if abs(r['v'])>.3]));expected=math.tan(sign*.35)/p.p['wheelbase'];error=abs(curvature/expected-1)
      joints=tail[-1]['joints'];angles=[joints['front_left_steering_joint'][0],joints['front_right_steering_joint'][0]]
      k=expected;L=p.p['wheelbase'];T=p.p['front_track'];target_angles=[math.atan2(L*k,1-k*T/2),math.atan2(L*k,1+k*T/2)]
      p.save('turn_'+label+'_diagnostic',{'curvature':curvature,'expected_curvature':expected,'angles':angles,'target_angles':target_angles,'status':p.status},begin)
      assert error<.20,(label,curvature,expected);assert max(abs(a-b) for a,b in zip(angles,target_angles))<.025,(angles,target_angles,p.status)
      slip=float(np.mean([abs(p.p['wheel_radius']*.5*(r['joints']['rear_left_wheel_joint'][1]+r['joints']['rear_right_wheel_joint'][1])-r['v']) for r in tail]))
      assert slip<.08,slip
      finish('turn_'+label,{'requested_speed_m_s':.5,'virtual_steering_rad':sign*.35,'actual_speed_m_s':p.mean(rows),'expected_curvature_1_m':expected,'observed_curvature_1_m':curvature,'relative_curvature_error':error,'expected_steering_rad':target_angles,'actual_steering_rad':angles,'mean_rear_slip_speed_m_s':slip,'front_passive_speeds_rad_s':[joints['front_left_wheel_joint'][1],joints['front_right_wheel_joint'][1]]},begin)
    reset();begin=len(p.rows);limit=[]
    for sign in (1,-1):
      rows=p.send(0,sign*100,5);j=rows[-1]['joints'];angles=[j['front_left_steering_joint'][0],j['front_right_steering_joint'][0]]
      assert max(abs(a) for a in angles)<=p.p['steering_limit']+.01
      limit.append({'requested_virtual_angle_rad':sign*100,'limited_virtual_angle_rad':rows[-1]['limited_a'],'actual_front_angles_rad':angles})
    finish('steering_limits',limit,begin)
    reset();begin=len(p.rows);rows=p.send(-.5,.25,6);assert -.6<p.mean(rows)<-.4;assert p.mean(rows,'yaw_rate')<0
    finish('reverse',{'requested_speed_m_s':-.5,'actual_speed_m_s':p.mean(rows),'steering_rad':.25,'actual_yaw_rate_rad_s':p.mean(rows,'yaw_rate')},begin)
    reset();begin=len(p.rows);p.send(.6,0,4);rows=p.send(-.3,0,6)
    first_negative=next(r for r in rows if r['limited_v']<-.005);near_zero=[r for r in rows if abs(r['v'])<.03 and r['t']<first_negative['t']]
    assert near_zero and -.4<p.mean(rows)<-.2
    finish('direction_change',{'stopped_before_negative_target':True,'actual_speed_at_first_negative_target_m_s':first_negative['v'],'zero_to_reverse_delay_sim_s':first_negative['t']-near_zero[0]['t'],'final_reverse_speed_m_s':p.mean(rows)},begin)
 elif suite=='safety':
    reset();begin=len(p.rows);p.send(1,0,4);initial=p.rows[-1];wall=p.last_publish_wall;t=initial['t'];rows=p.phase(4);stopped(rows);result=p.stopping(rows,t,wall,initial);assert .47<result['target_brake_onset_wall_s']<.65,result;finish('command_timeout',result,begin)
    for bad,label in ((float('nan'),'nan'),(float('inf'),'inf')):
      reset();begin=len(p.rows);p.send(.6,0,3);p.send(bad,0,.15);rows=p.phase(3);stopped(rows);refused=p.send(.6,0,1);stopped(refused);assert 'rearm=1' in p.status
      p.send(0,0,.5);fresh=p.send(.4,0,2);assert p.mean(fresh)>.2
      finish('invalid_'+label,{'braked':True,'old_nonzero_refused_until_zero':True,'fresh_motion_after_zero_m_s':p.mean(fresh)},begin)
    reset();begin=len(p.rows);p.send(.5,0,3);old_stamp=rospy.Time.now()-rospy.Duration(2);p.publish(.5,0,old_stamp);rows=p.phase(3);stopped(rows);finish('stale_stamp',{'stopped':True,'status':p.status},begin)
    reset();begin=len(p.rows);p.send(1,0,4);initial=p.rows[-1];t=rospy.get_time();wall=time.monotonic();assert rospy.ServiceProxy('/shuttle/emergency_stop',Trigger)().success;rows=p.send(1,0,4);stopped(rows);braking=p.stopping(rows,t,wall,initial)
    assert rospy.ServiceProxy('/shuttle/reset_emergency_stop',Trigger)().success;blocked=p.send(1,0,2);stopped(blocked)
    p.send(0,0,.5);fresh=p.send(.4,0,2);assert p.mean(fresh)>.2
    finish('emergency_stop',{'braking':braking,'reset_did_not_restore_nonzero_stream':True,'fresh_motion_after_zero_m_s':p.mean(fresh)},begin)
    reset();begin=len(p.rows);p.send(.8,0,4);rospy.ServiceProxy('/gazebo/pause_physics',Empty)();paused_t=rospy.get_time();p.phase(1,.8,0,wall=True);assert abs(rospy.get_time()-paused_t)<.01;rospy.ServiceProxy('/gazebo/unpause_physics',Empty)();rows=p.send(.8,0,3);stopped(rows)
    later=[r for r in rows if r['t']>rows[0]['t']+.2];assert max(abs(r['limited_v']) for r in later)<.005
    p.send(0,0,.5);fresh=p.send(.4,0,2);assert p.mean(fresh)>.2;finish('pause_resume',{'paused_wall_seconds':1,'old_nonzero_stream_blocked':True,'max_post_resume_limited_speed_m_s':max(abs(r['limited_v']) for r in later),'fresh_motion_after_zero_m_s':p.mean(fresh)},begin)
    reset();begin=len(p.rows);p.send(.6,.2,3);rospy.ServiceProxy('/gazebo/reset_simulation',Empty)();p.last_t=-1;rows=p.send(.6,.2,3);stopped(rows)
    assert max(abs(r['limited_v']) for r in rows if r['t']>1)<.005
    p.send(0,0,.5);fresh=p.send(.3,0,2);assert p.mean(fresh)>.15
    finish('clock_reset',{'single_joint_state_publisher_reinitialized':True,'stale_movement_blocked':True,'fresh_motion_after_zero_m_s':p.mean(fresh)},begin)
    for controller,label in (('rear_left_velocity','rear_controller'),('joint_state_controller','joint_state_controller')):
      reset();begin=len(p.rows);p.send(.7,0,4);req=SwitchControllerRequest();req.stop_controllers=[controller];req.strictness=2;req.start_asap=True;req.timeout=.5
      assert rospy.ServiceProxy('/shuttle/controller_manager/switch_controller',SwitchController)(req).ok
      rows=p.send(.7,0,4);stopped(rows);assert 'estop=1' in p.status,p.status
      assert rospy.ServiceProxy('/shuttle/reset_emergency_stop',Trigger)().success;p.send(0,0,.5)
      finish('fault_'+label,{'loss_detected_and_latched':True,'controller_restored_at_zero':True,'actual_final_speed_m_s':p.mean(rows)},begin)
 elif suite=='teleop':
    reset();begin=len(p.rows);master,slave=pty.openpty();original=termios.tcgetattr(slave);fcntl.fcntl(master,fcntl.F_SETFL,os.O_NONBLOCK)
    log=[]
    def drain():
      try:log.append(os.read(master,65536).decode(errors='replace'))
      except (BlockingIOError,OSError):pass
    proc=subprocess.Popen(['rosrun','vehicle_control','keyboard_teleop'],stdin=slave,stdout=slave,stderr=slave,start_new_session=True)
    p.phase(.8,hook=drain)
    next_key=[0]
    def held(key):
      drain()
      if time.monotonic()>=next_key[0]:os.write(master,key);next_key[0]=time.monotonic()+.05
    moving=p.phase(3,hook=lambda:held(b'w'));assert p.mean(moving)>.7
    released=p.phase(3,hook=drain);stopped(released)
    os.write(master,b'a');p.phase(.15,hook=drain);os.write(master,b'd');p.phase(.15,hook=drain)
    os.write(master,b'q');proc.wait(timeout=5);drain();restored=termios.tcgetattr(slave)==original;assert restored
    (out/'teleop_normal.log').write_text(''.join(log));os.close(master);os.close(slave)
    finish('teleop_lease_and_exit',{'actual_moving_speed_m_s':p.mean(moving),'stopped_without_key_repeats':True,'A_D_exercised':True,'Q_exit_code':proc.returncode,'terminal_restored':restored},begin)
    reset();begin=len(p.rows);master,slave=pty.openpty();original=termios.tcgetattr(slave);fcntl.fcntl(master,fcntl.F_SETFL,os.O_NONBLOCK);log=[]
    proc=subprocess.Popen(['rosrun','vehicle_control','keyboard_teleop'],stdin=slave,stdout=slave,stderr=slave,start_new_session=True);p.phase(.8,hook=drain);next_key=[0];moving=p.phase(3,hook=lambda:held(b'w'));assert p.mean(moving)>.7
    initial=p.rows[-1];wall=time.monotonic();t=rospy.get_time();os.killpg(proc.pid,signal.SIGKILL);proc.wait(timeout=5);rows=p.phase(4,hook=drain);stopped(rows);metrics=p.stopping(rows,t,wall,initial)
    assert .40<metrics['target_brake_onset_wall_s']<.65,metrics
    termios.tcsetattr(slave,termios.TCSANOW,original);os.close(master);os.close(slave);(out/'teleop_sigkill.log').write_text(''.join(log));finish('teleop_sigkill',metrics,begin)
    reset();begin=len(p.rows);master,slave=pty.openpty();original=termios.tcgetattr(slave);fcntl.fcntl(master,fcntl.F_SETFL,os.O_NONBLOCK);log=[]
    proc=subprocess.Popen(['rosrun','vehicle_control','keyboard_teleop'],stdin=slave,stdout=slave,stderr=slave,start_new_session=True);p.phase(.8,hook=drain);os.kill(proc.pid,signal.SIGINT);proc.wait(timeout=5);assert termios.tcgetattr(slave)==original;os.close(master);os.close(slave);finish('teleop_ctrl_c',{'exit_code':proc.returncode,'terminal_restored':True},begin)
 else:raise ValueError(suite)
 print('SUITE_PASS '+suite,flush=True)
except Exception as exc:
 (out/(suite+'_failure_'+str(int(time.time()))+'.json')).write_text(json.dumps({'error':str(exc),'samples':p.rows[all_start:]},indent=2))
 raise
finally:
 try:rospy.ServiceProxy('/gazebo/unpause_physics',Empty)();p.send(0,0,3)
 except Exception:pass
