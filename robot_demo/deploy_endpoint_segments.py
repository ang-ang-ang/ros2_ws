#!/usr/bin/env python3
"""Deploy the console and segmented IK only when the real control service is idle.

Run on the PC after wired connection: python3 robot_demo/deploy_endpoint_segments.py
No power-on or motion requests are sent. Existing code is backed up, with rollback
if the replacement control service does not start correctly. Defaults to SSH alias
f1; --target or INEX_SSH_TARGET can select the wired robot explicitly.
"""
from pathlib import Path
import argparse,hashlib,json,subprocess,tarfile,os,time
os.chdir(Path(__file__).resolve().parent.parent)
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--target',default=os.environ.get('INEX_SSH_TARGET','f1'))
parser.add_argument('--out',type=Path,default=Path('robot_demo/artifacts/console_online_20261222'))
args=parser.parse_args();out=args.out;out.mkdir(parents=True,exist_ok=True)
files=['robot_demo/server/endpoint.py','robot_demo/server/app.py','robot_demo/server/backends.py','robot_demo/server/control.py','robot_demo/server/events.py',
       'robot_demo/server/power_session.py','robot_smoke/joint_control_core.py',
       'robot_demo/server/arm_reset.py','robot_demo/config/arm_ready_pose.json',
       'robot_demo/static/arm-reset.js','robot_demo/static/arm-reset.css',
       'robot_smoke/manual_joint_control.py','robot_smoke/raise_waist.py',
       'robot_demo/server/perception.py','robot_demo/server/depth_view.py',
       'robot_demo/static/index.html','robot_demo/static/app.js','robot_demo/static/spatial.js','robot_demo/static/console-log.js',
       'robot_demo/static/style.css','robot_demo/static/spatial.css','robot_demo/CONSOLE_GUIDE.md','robot_demo/ARM_READY.md','robot_demo/POWER_SESSION.md',
       'robot_demo/PERCEPTION_CONTROL.md','robot_demo/VALIDATION.md','robot_demo/README.md','README.md']
with tarfile.open('/tmp/inex_endpoint_segments_update.tar.gz','w:gz') as a:
 for f in files:a.add(f,arcname=f)
subprocess.run(['scp','-q','-o','BatchMode=yes','-o','ConnectTimeout=6','/tmp/inex_endpoint_segments_update.tar.gz',args.target+':/tmp/inex_endpoint_segments_update.tar.gz'],check=True)
code=r'''
from pathlib import Path
import hashlib,json,os,re,signal,subprocess,tarfile,time,shutil,urllib.request,urllib.error
root=Path('/home/user/inex_fastapi_demo');files=FILES;op=urllib.request.build_opener(urllib.request.ProxyHandler({}));h={'Authorization':'Bearer '+(root/'robot_demo/.api-token').read_text().strip()}
def read(port,path):return json.load(op.open(urllib.request.Request(f'http://127.0.0.1:{port}'+path,headers=h),timeout=8))
def calibration_state():
 try:
  a=read(8001,'/api/automation');assert not a['running'],'自动标定正在运行，禁止更新'
  c=read(8001,'/api/status')
  if c.get('active_job'):assert read(8001,'/api/jobs/'+c['active_job'])['status']!='running','标定求解仍在运行'
  return {'running':False,'available':True}
 except urllib.error.URLError as exc:
  if not isinstance(exc.reason,ConnectionRefusedError):raise
  # A closed port alone does not prove there is no calibration owner.
  for path in Path('/proc').iterdir():
   if not path.name.isdigit():continue
   try:cmd=(path/'cmdline').read_bytes().split(b'\0')
   except (PermissionError,FileNotFoundError,ProcessLookupError):continue
   assert b'robot_demo.calibration' not in cmd,'存在标定进程但 API 不可用，禁止更新'
  return {'running':False,'available':False}
def idle():
 s=read(8000,'/api/state')
 assert s['backend']=='ros' and s['ready'] and s['healthy'] and s.get('state',0)==0,'机器人反馈异常或非空闲'
 assert s['powered_mask']==0 and not any(s['control'][k] for k in ('leased','busy','stopping')),'控制器正在使用，禁止重启'
 return s
def control_pid():
 listeners=subprocess.run(['ss','-ltnp'],check=True,capture_output=True,text=True).stdout
 pids=set()
 for line in listeners.splitlines():
  if any(word.endswith(':8000') for word in line.split()):pids.update(int(v) for v in re.findall(r'pid=(\d+)',line))
 assert len(pids)==1,'无法唯一确认 8000 监听进程'
 pid=pids.pop();proc=Path(f'/proc/{pid}');cmd=(proc/'cmdline').read_bytes().split(b'\0')
 assert b'robot_demo.server' in cmd and b'ros' in cmd and (proc/'cwd').resolve()==root,'8000 监听者不是本仓库的真机控制服务'
 assert '.service' not in (proc/'cgroup').read_text(),'服务由 systemd 管理，必须使用该服务单元更新'
 return pid
s=idle();calibration=calibration_state();pid=control_pid()
extrinsics_before=hashlib.sha256((root/'robot_demo/config/head_extrinsics.yaml').read_bytes()).hexdigest()
backup=root/'robot_demo/backups'/('console_'+str(time.time_ns()));backup.mkdir(parents=True);old={}
for f in files:
 p=root/f;old[f]=p.exists()
 if p.exists():(backup/f).parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,backup/f)
pidfile=Path('/tmp/inex_robot_demo_server.pid');proc=Path(f'/proc/{pid}')
# Final state gate immediately before shutdown.
s=idle();calibration_state();assert control_pid()==pid,'控制进程已变化，禁止更新'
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
 with tarfile.open('/tmp/inex_endpoint_segments_update.tar.gz') as a:a.extractall(root,filter='data')
 p,c,s=start();assert c['endpoint_available'],c.get('endpoint_error');assert c['perception_available'],c.get('perception_error');assert c['endpoint_max_distance_mm']==100;assert c['endpoint_max_path_excursion_mm']==120;assert c['endpoint_max_request_distance_mm']==300;assert c['endpoint_max_segments']==64;assert s['healthy'] and s['powered_mask']==0 and not s['control']['leased']
 assert 'automatic_power' in s['control'],'统一接管状态字段缺失'
 assert 'owned_parts' in s['control'] and s['control']['owned_powered_mask']==0,'多分区控制归属字段缺失'
 assert c['web_power_policy']=='retain' and not c['parallel_ptp_available'],'上电策略能力不匹配'
 assert 'stream_id' in read(8000,'/api/logs'),'运行日志接口缺失'
 assert c['arm_reset_available'],c.get('arm_reset_error')
 assert read(8000,'/api/arm-reset/preset')['power_off_on_completion'],'手臂准备位接口缺失'
 with op.open('http://127.0.0.1:8000/',timeout=5) as response:html=response.read().decode()
 assert 'console-log.js' in html and 'endpoint-panel' in html and 'control-sidebar' in html and 'ar-execute' in html,'新版页面未生效'
 assert hashlib.sha256((root/'robot_demo/config/head_extrinsics.yaml').read_bytes()).hexdigest()==extrinsics_before,'外参意外变化'
except Exception:
 try:
  child=int(pidfile.read_text());os.kill(child,signal.SIGTERM);time.sleep(3)
 except (OSError,ValueError):pass
 for f,existed in old.items():
  if existed:shutil.copy2(backup/f,root/f)
  else:(root/f).unlink(missing_ok=True)
 start();raise
print(json.dumps({'controller_pid':p.pid,'previous_pid':pid,'backup':str(backup),'endpoint_available':c['endpoint_available'],'perception_available':c['perception_available'],'limits':{k:c[k] for k in ('endpoint_max_distance_mm','endpoint_max_path_excursion_mm','endpoint_max_request_distance_mm','endpoint_max_segments')},'calibration':calibration,'powered_mask':s['powered_mask'],'leased':s['control']['leased'],'head_extrinsics_sha256':extrinsics_before,'deployed_hashes':{f:hashlib.sha256((root/f).read_bytes()).hexdigest() for f in files}},ensure_ascii=False))
'''.replace('FILES',repr(files))
r=subprocess.run(['ssh','-S','none','-o','BatchMode=yes','-o','ConnectTimeout=6',args.target,"python3 - <<'PYREMOTE'\n"+code+'\nPYREMOTE'],text=True,capture_output=True)
if r.returncode:print(r.stdout);print(r.stderr);raise SystemExit(r.returncode)
m=json.loads(r.stdout.strip().splitlines()[-1]);payload=json.dumps(m,ensure_ascii=False,indent=2)+'\n'
(out/'deployment.json').write_text(payload);(out/f'deployment_{time.time_ns()}.json').write_text(payload)
print({k:v for k,v in m.items() if k!='deployed_hashes'})
