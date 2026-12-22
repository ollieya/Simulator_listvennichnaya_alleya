#!/usr/bin/env python3
"""Изолированный сеанс осмотра: только пауза, статический шаттл и слои."""
from pathlib import Path
import argparse, json, os, signal, subprocess, time
import resource

def simulator_process(cmdline):
    """Only stop session services, never audits/terminals inheriting its env."""
    args=[x.decode(errors='replace') for x in cmdline.split(b'\0') if x]
    if not args:return False
    name=Path(args[0]).name
    if name in ['python','python3','sh','bash'] and len(args)>1:
        name=Path(args[1]).name
    return name in ['roslaunch','rosmaster','rosout','gzserver','gzclient',
                    'training_runtime.py','sensor_dashboard.py','shuttle_autopilot.py',
                    'robot_state_publisher','shuttle_drive_node']

def main():
    # WSL's piped core handler ignores zero. A one-byte limit suppresses the
    # handler as well, so an application fault cannot fill the Windows drive.
    resource.setrlimit(resource.RLIMIT_CORE,(1,1))
    parser=argparse.ArgumentParser();parser.add_argument('view',nargs='?',default='route');parser.add_argument('mode',choices=['clean','project'],nargs='?',default='clean');parser.add_argument('quality',choices=['standard','maximum'],nargs='?',default='standard');parser.add_argument('--training',action='store_true');a=parser.parse_args()
    root=Path(__file__).resolve().parents[1]
    assert a.view in json.loads((root/'data/views.json').read_text()),'Неизвестный ракурс'
    out=Path(os.environ.get('SIMULATOR_LOG_DIR', str(Path.home()/'.local/state/listvennichnaya/sessions')))/time.strftime('%Y%m%d_%H%M%S')
    out.mkdir(parents=True,exist_ok=True)
    env=os.environ.copy();env.update(ROS_MASTER_URI='http://127.0.0.1:11321',GAZEBO_MASTER_URI='http://127.0.0.1:11355',IGN_PARTITION='campus_photo_facades_11355',GAZEBO_IP='127.0.0.1',GAZEBO_MODEL_DATABASE_URI='')
    marker=b'GAZEBO_MASTER_URI=http://127.0.0.1:11355'
    ancestors={os.getpid()};pid=os.getppid()
    while pid>1:
        ancestors.add(pid)
        try:pid=int(Path('/proc',str(pid),'stat').read_text().rsplit(')',1)[1].split()[1])
        except (OSError,ValueError):break
    targets=[]
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit() or int(proc.name) in ancestors:continue
        try:
            if marker in (proc/'environ').read_bytes().split(b'\0') and simulator_process((proc/'cmdline').read_bytes()):
                targets.append(int(proc.name));os.kill(int(proc.name),signal.SIGTERM)
        except (OSError,ProcessLookupError):pass
    deadline=time.monotonic()+7
    while time.monotonic()<deadline and any(Path('/proc',str(pid),'cmdline').exists() and Path('/proc',str(pid),'cmdline').read_bytes() for pid in targets):time.sleep(.2)
    for pid in targets:
        try:
            if marker in Path('/proc',str(pid),'environ').read_bytes().split(b'\0'):os.kill(pid,signal.SIGKILL)
        except (OSError,ProcessLookupError):pass
    log=(out/'runtime.log').open('w')
    launch='training.launch' if a.training else 'preview.launch'
    options=[] if a.training else ['paused:=true']
    server=subprocess.Popen(['roslaunch','-p','11321','listvennichnaya_preview',launch,'gui:=false','view:='+a.view,'project:='+str(a.mode=='project').lower(),'quality:='+a.quality]+options,env=env,stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True)
    os.environ.update(env)
    import rospy
    rospy.init_node('preview_start_wait',anonymous=True)
    rospy.wait_for_service('/gazebo/get_world_properties',timeout=120)
    gui=subprocess.Popen(['/usr/bin/gzclient','--verbose'],env=env,stdout=(out/'gui.log').open('w'),stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True)
    (out/'session.json').write_text(json.dumps({'server_pid':server.pid,'gui_pid':gui.pid,'view':a.view,'mode':a.mode,'quality':a.quality,'training':a.training,'paused':not a.training,'environment':{k:env[k] for k in ['ROS_MASTER_URI','GAZEBO_MASTER_URI','IGN_PARTITION']}},ensure_ascii=False,indent=2))
    # Camera setter waits for the real GUI subscription, independent of sim_time.
    time.sleep(5)
    subprocess.run(['rosrun','listvennichnaya_preview','preview_camera.py',a.view,'--wait'],env=env,timeout=60,check=True)
    print('VISUAL_PREVIEW_READY',out,flush=True)

if __name__=='__main__':main()
