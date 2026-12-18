#!/usr/bin/env python3
"""Deploy the 30 cm endpoint limit only when the robot control service is idle.

Run on the PC after wired connection: python3 robot_demo/deploy_endpoint_limit.py
No power-on or motion requests are sent. Existing code is backed up, with rollback
if the replacement control service does not start correctly. SSH alias f1 required.
"""
from pathlib import Path
import hashlib,json,subprocess,tarfile,os
os.chdir(Path(__file__).resolve().parent.parent)
out=Path('robot_demo/artifacts/endpoint_limit_30cm_20261217');out.mkdir(parents=True,exist_ok=True)
files=['robot_demo/server/endpoint.py','robot_demo/server/app.py','robot_demo/static/index.html','robot_demo/PERCEPTION_CONTROL.md']
with tarfile.open('/tmp/inex_endpoint_30cm_update.tar.gz','w:gz') as a:
 for f in files:a.add(f,arcname=f)
subprocess.run(['scp','-q','-o','ConnectTimeout=6','/tmp/inex_endpoint_30cm_update.tar.gz','f1:/tmp/inex_endpoint_30cm_update.tar.gz'],check=True)
code=r'''
from pathlib import Path
import hashlib,json,os,signal,subprocess,tarfile,time,shutil,urllib.request
root=Path('/home/user/inex_fastapi_demo');files=FILES;op=urllib.request.build_opener(urllib.request.ProxyHandler({}));h={'Authorization':'Bearer '+(root/'robot_demo/.api-token').read_text().strip()}
def read(port,path):return json.load(op.open(urllib.request.Request(f'http://127.0.0.1:{port}'+path,headers=h),timeout=8))
s=read(8000,'/api/state');a=read(8001,'/api/automation');assert not a['running']
assert s['healthy'] and not s['powered_mask'] and not any(s['control'][k] for k in ('leased','busy','stopping')),'控制器正在使用，禁止重启'
backup=root/'robot_demo/backups'/('endpoint_limit_'+str(time.time_ns()));backup.mkdir(parents=True);old={}
for f in files:
 p=root/f;old[f]=p.exists()
 if p.exists():(backup/f).parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,backup/f)
pidfile=Path('/tmp/inex_robot_demo_server.pid');pid=int(pidfile.read_text());proc=Path(f'/proc/{pid}');assert b'robot_demo.server' in (proc/'cmdline').read_bytes()
# Final state gate immediately before shutdown.
s=read(8000,'/api/state');assert s['powered_mask']==0 and not any(s['control'][k] for k in ('leased','busy','stopping'))
os.kill(pid,signal.SIGTERM)
for _ in range(200):
 if not proc.exists() or (proc/'stat').read_text().split()[2]=='Z':break
 time.sleep(.05)
else:raise RuntimeError('控制服务未退出')
def start():
 with (root/'robot_demo/server.log').open('ab') as log:p=subprocess.Popen(['bash','robot_demo/run_robot.sh'],cwd=root,stdout=log,stderr=log,start_new_session=True)
 pidfile.write_text(str(p.pid)+'\n')
 for _ in range(150):
  if p.poll() is not None:raise RuntimeError('控制服务启动失败')
  try:
   c=read(8000,'/api/config');s=read(8000,'/api/state')
   if s['ready']:return p,c,s
  except (OSError,ValueError):pass
  time.sleep(.2)
 raise RuntimeError('控制服务启动超时')
try:
 with tarfile.open('/tmp/inex_endpoint_30cm_update.tar.gz') as a:a.extractall(root,filter='data')
 p,c,s=start();assert c['endpoint_available'],c.get('endpoint_error');assert c['perception_available'],c.get('perception_error');assert c['endpoint_max_distance_mm']==300;assert c['endpoint_max_path_excursion_mm']==320;assert s['healthy'] and s['powered_mask']==0
except Exception:
 try:
  child=int(pidfile.read_text());os.kill(child,signal.SIGTERM);time.sleep(3)
 except (OSError,ValueError):pass
 for f,existed in old.items():
  if existed:shutil.copy2(backup/f,root/f)
  else:(root/f).unlink(missing_ok=True)
 start();raise
print(json.dumps({'controller_pid':p.pid,'backup':str(backup),'endpoint_available':c['endpoint_available'],'perception_available':c['perception_available'],'calibration_pid':Path('/tmp/inex_calibration_server.pid').read_text().strip(),'deployed_hashes':{f:hashlib.sha256((root/f).read_bytes()).hexdigest() for f in files}},ensure_ascii=False))
'''.replace('FILES',repr(files))
r=subprocess.run(['ssh','-S','none','-o','BatchMode=yes','-o','ConnectTimeout=6','f1',"python3 - <<'PYREMOTE'\n"+code+'\nPYREMOTE'],text=True,capture_output=True)
if r.returncode:print(r.stdout);print(r.stderr);raise SystemExit(r.returncode)
m=json.loads(r.stdout.strip().splitlines()[-1]);(out/'deployment.json').write_text(json.dumps(m,ensure_ascii=False,indent=2)+'\n');print({k:v for k,v in m.items() if k!='deployed_hashes'})
