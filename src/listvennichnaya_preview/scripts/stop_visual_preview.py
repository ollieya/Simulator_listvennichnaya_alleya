"""Stop only this project's isolated static preview, not other ROS sessions."""
from pathlib import Path
import os,signal,time
from preview_session import simulator_process
markers={b'GAZEBO_MASTER_URI=http://127.0.0.1:11355',b'IGN_PARTITION=campus_photo_facades_11355'}
targets=[]
def owned(pid):
    path=Path('/proc',str(pid))
    try:return markers.issubset(set((path/'environ').read_bytes().split(b'\0'))) and simulator_process((path/'cmdline').read_bytes())
    except OSError:return False
for path in Path('/proc').iterdir():
    if path.name.isdigit() and int(path.name)!=os.getpid() and owned(int(path.name)):
        targets.append(int(path.name))
        try:os.kill(int(path.name),signal.SIGTERM)
        except ProcessLookupError:pass
deadline=time.monotonic()+5
while time.monotonic()<deadline and any(owned(pid) for pid in targets):time.sleep(.2)
for pid in targets:
    if owned(pid):
        try:os.kill(pid,signal.SIGKILL)
        except ProcessLookupError:pass
print('Stopped isolated visual preview processes:',len(targets))
