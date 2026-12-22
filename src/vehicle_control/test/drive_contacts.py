from pathlib import Path
import subprocess,re,json,sys,os
out=Path(os.environ.get('VDNKH_DRIVE_TEST_OUTPUT', str(Path.cwd()/'drive_test_results')))
out.mkdir(parents=True,exist_ok=True)
world=sys.argv[1]
p=subprocess.Popen(['gz','topic','-e','/gazebo/'+world+'/physics/contacts','-d','1'],stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
try:stdout,stderr=p.communicate(timeout=8)
except subprocess.TimeoutExpired:
 p.terminate();stdout,stderr=p.communicate(timeout=5)
(out/(world+'_contacts.txt')).write_text(stdout)
pairs=re.findall(r'collision1: "([^"]+)"\s+collision2: "([^"]+)"',stdout)
wheels={n:sum(n+'_wheel_link' in a+' '+b for a,b in pairs) for n in ('front_left','front_right','rear_left','rear_right')}
depths=[float(x) for x in re.findall(r'depth: ([0-9.eE+\-]+)',stdout)]
summary={'world':world,'wheel_contact_records':wheels,'collision_pairs':sorted(set(pairs)),'max_reported_contact_depth_m':max(depths) if depths else None,'stderr':stderr}
(out/(world+'_contacts.json')).write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
