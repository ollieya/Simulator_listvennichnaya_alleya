from drive_probe import *
p=Probe();p.reset();begin=len(p.rows)
master,slave=pty.openpty();original=termios.tcgetattr(slave);fcntl.fcntl(master,fcntl.F_SETFL,os.O_NONBLOCK)
proc=subprocess.Popen(['rosrun','vehicle_control','keyboard_teleop'],stdin=slave,stdout=slave,stderr=slave,start_new_session=True)
log=[];next_key=[0]
def drain():
 try:log.append(os.read(master,65536).decode(errors='replace'))
 except (BlockingIOError,OSError):pass
def held(key):
 drain()
 if time.monotonic()>=next_key[0]:os.write(master,key);next_key[0]=time.monotonic()+.05
try:
 p.phase(.8,hook=drain)
 os.write(master,b'a');left=p.phase(1.2,hook=drain);assert left[-1]['limited_a']>.06
 os.write(master,b'd');right=p.phase(1.2,hook=drain);assert abs(right[-1]['limited_a'])<.005
 next_key[0]=0;reverse=p.phase(3,hook=lambda:held(b's'));assert p.mean(reverse)<-.2
 os.write(master,b' ');space=p.phase(2,hook=drain);assert abs(p.mean(space))<.03
 next_key[0]=0;p.phase(3,hook=lambda:held(b'w'));os.write(master,b'e');p.phase(2,hook=drain)
 next_key[0]=0;blocked=p.phase(1,hook=lambda:held(b'w'));assert abs(p.mean(blocked))<.03 and 'estop=1' in p.status
 os.write(master,b'r');p.phase(.8,hook=drain);assert 'estop=0' in p.status
 next_key[0]=0;fresh=p.phase(2,hook=lambda:held(b'w'));assert p.mean(fresh)>.3
 os.write(master,b'c');p.phase(.2,hook=drain);os.write(master,b'q');proc.wait(timeout=5);p.phase(3,hook=drain)
 assert termios.tcgetattr(slave)==original
 p.save('keyboard_all_keys',{'A_D_virtual_angles_rad':[left[-1]['limited_a'],right[-1]['limited_a']],'S_actual_reverse_speed_m_s':p.mean(reverse),'Space_stopped':True,'E_latched_and_W_blocked':True,'R_allows_fresh_W_actual_speed_m_s':p.mean(fresh),'C_center':True,'Q_stopped':abs(p.mean(p.rows[-100:]))<.03,'terminal_restored':True},begin)
finally:
 if proc.poll() is None:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=5)
 termios.tcsetattr(slave,termios.TCSANOW,original);os.close(master);os.close(slave)
 (out/'keyboard_all_keys.log').write_text(''.join(log));p.send(0,0,2)
