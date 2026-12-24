#!/usr/bin/env bash
# Deploy only the calibration workbench; preserve the hardware control process.
set -euo pipefail
calibration_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$calibration_root"
calibration_robot=${INEX_SSH_TARGET:-user@192.168.10.10}
calibration_ssh=(-o ControlPath=/tmp/inex-robot-ssh-%C -o ControlMaster=auto -o ControlPersist=1800 -o ConnectTimeout=8 -o ServerAliveInterval=3 -o ServerAliveCountMax=2)
calibration_archive=$(mktemp /tmp/inex-calibration-deploy.XXXXXX.tar.gz)
calibration_result=$(mktemp /tmp/inex-calibration-result.XXXXXX.json)
trap 'rm -f "$calibration_archive" "$calibration_result"' EXIT
tar --exclude='__pycache__' --exclude='*.pyc' --exclude='bin' \
    -czf "$calibration_archive" robot_demo/__init__.py robot_demo/calibration \
    robot_demo/run_calibration_robot.sh robot_demo/run_calibration_mock.sh robot_demo/connect_calibration.sh \
    robot_demo/check_remote_api.sh robot_demo/deploy_calibration.sh robot_demo/requirements.txt README.md robot_demo/README.md
scp -q "${calibration_ssh[@]}" "$calibration_archive" "$calibration_robot:/tmp/inex_calibration_update.tar.gz"
ssh "${calibration_ssh[@]}" "$calibration_robot" python3 - >"$calibration_result" <<'PY'
from pathlib import Path
import hashlib
import json
import os
import re
import shutil
import signal
import subprocess
import tarfile
import time
import urllib.error
import urllib.request

root=Path('/home/user/inex_fastapi_demo')
token=(root/'robot_demo/.api-token').read_text().strip()
headers={'Authorization':'Bearer '+token}
opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
def read(path,port=8001):
    return json.load(opener.open(urllib.request.Request(f'http://127.0.0.1:{port}'+path,headers=headers),timeout=8))
def listener(port):
    result=subprocess.run(['ss','-ltnp'],check=True,capture_output=True,text=True)
    pids=set()
    for line in result.stdout.splitlines():
        if any(word.endswith(':'+str(port)) for word in line.split()):
            pids.update(int(x) for x in re.findall(r'pid=(\d+)',line))
    assert len(pids)<=1,'监听进程无法唯一确认'
    return next(iter(pids),None)
def quiet():
    control=read('/api/state',8000)
    assert control['backend']=='ros' and control['ready'] and control['healthy'],'控制服务或机器人反馈异常'
    # 8000 may be used for teleoperation. Never stop/release/restart its owner.
    # Only the independent 8001 must have no collection or solve in progress.
    try:state=read('/api/status')
    except urllib.error.URLError as exc:
        if not isinstance(exc.reason,ConnectionRefusedError):raise
        assert listener(8001) is None,'标定 API 不可用但端口仍被占用'
        for p in Path('/proc').iterdir():
            if not p.name.isdigit():continue
            try:args=(p/'cmdline').read_bytes().split(b'\0')
            except (OSError,ProcessLookupError):continue
            assert b'robot_demo.calibration' not in args,'存在不可访问的标定进程，禁止覆盖'
        return None
    assert state['backend']=='ros','8001 不是 ROS 标定服务'
    if state.get('active_job'):
        assert read('/api/jobs/'+state['active_job'])['status']!='running','标定求解仍在执行，请完成后再部署'
    assert not state.get('automation',{}).get('running'),'自动采集正在执行，禁止部署/重启'
    pid=listener(8001);assert pid is not None,'无法确认标定监听进程'
    process=Path(f'/proc/{pid}');args=(process/'cmdline').read_bytes().split(b'\0')
    assert b'robot_demo.calibration' in args and b'ros' in args and (process/'cwd').resolve()==root,'8001 不是本仓库的真机标定进程'
    assert '.service' not in (process/'cgroup').read_text(),'标定由 systemd 管理，请通过对应服务单元部署'
    return pid
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def saved_sessions():
    return {str(p.relative_to(root)):digest(p) for p in (root/'robot_demo/calibration_data/ros').glob('*/session.json')}
pid=quiet();control_pid=listener(8000);assert control_pid is not None
saved=saved_sessions()
preserved={f:digest(root/f) for f in ('robot_demo/.api-token','robot_demo/config/head_extrinsics.yaml')}
with tarfile.open('/tmp/inex_calibration_update.tar.gz') as archive:
    members=[m for m in archive.getmembers() if m.isfile()]
    files=[m.name for m in members]
    assert all(not Path(f).is_absolute() and '..' not in Path(f).parts for f in files)
    assert {'robot_demo/calibration/guidance.py','robot_demo/calibration/handeye_quality.py',
            'robot_demo/calibration/rgbd.py','robot_demo/calibration/web/rgbd.js',
            'robot_demo/calibration/adaptive.py','robot_demo/calibration/web/adaptive.js'}<=set(files)
    profile='robot_demo/calibration/profiles/f1_head.yaml'
    if (root/profile).exists():
        assert hashlib.sha256(archive.extractfile(profile).read()).hexdigest()==digest(root/profile),'现有标定 FK 映射与待部署版本不一致，请先核对'
    backup=root/'robot_demo/backups'/('calibration_'+str(time.time_ns()));backup.mkdir(parents=True)
    old={f:(root/f).exists() for f in files}
    for f in files:
        if old[f]:
            (backup/f).parent.mkdir(parents=True,exist_ok=True);shutil.copy2(root/f,backup/f)
    # Check ownership and running jobs again immediately before changing code.
    assert quiet()==pid and listener(8000)==control_pid,'服务进程在检查期间已变化'
pidfile=Path('/tmp/inex_calibration_server.pid')
def terminate(pid):
    if pid is None:return
    process=Path(f'/proc/{pid}');os.kill(pid,signal.SIGTERM)
    for _ in range(200):
        if not process.exists() or (process/'stat').read_text().split()[2]=='Z':return
        time.sleep(.05)
    raise RuntimeError('标定进程未退出，禁止覆盖')
spawned=[]
def start(require_features):
    with (root/'robot_demo/calibration_server.log').open('ab') as log:
        process=subprocess.Popen(['bash','robot_demo/run_calibration_robot.sh'],cwd=root,stdout=log,stderr=log,start_new_session=True)
    spawned.append(process)
    pidfile.write_text(str(process.pid)+'\n')
    for _ in range(200):
        if process.poll() is not None:raise RuntimeError('标定服务启动失败，请检查 robot_demo/calibration_server.log')
        try:
            health=read('/healthz');status=read('/api/status')
            if health['ok'] and health['backend']=='ros' and all(v['available'] for v in status['cameras'].values()):
                if require_features:
                    assert {'teleop_collection_guidance','handeye_quality_review','paired_raw_depth_capture','adaptive_visual_coverage'}<=set(health.get('features',[])),'新版功能标记缺失'
                    assert status['model_sha256'] and not status['automation']['running']
                return process,health,status
        except (OSError,ValueError):pass
        time.sleep(.2)
    raise RuntimeError('标定服务或相机就绪检查超时，请检查日志')
terminate(pid)
process=None
try:
    with tarfile.open('/tmp/inex_calibration_update.tar.gz') as archive:archive.extractall(root,filter='data')
    process,health,status=start(True)
    assert listener(8000)==control_pid,'8000 控制进程意外变化'
    assert saved_sessions()==saved,'已有标定会话意外变化'
    assert all(digest(root/f)==v for f,v in preserved.items()),'既有密钥或头部外参意外变化'
    hashes={f:digest(root/f) for f in files}
except Exception:
    for child in spawned:
        if child.poll() is None:terminate(child.pid)
    for f,existed in old.items():
        if existed:shutil.copy2(backup/f,root/f)
        else:(root/f).unlink(missing_ok=True)
    if pid is not None:start(False)
    else:pidfile.unlink(missing_ok=True)
    raise
print(json.dumps({'calibration_pid':process.pid,'previous_pid':pid,'control_pid_unchanged':control_pid,
                  'backup':str(backup),'health':health,'cameras':status['cameras'],
                  'mount_frames':status['mount_frames'],'kinematics':status['kinematics'],
                  'existing_sessions_preserved':len(saved),'preserved_hashes':{f:v for f,v in preserved.items() if not f.endswith('.api-token')},
                  'deployed_hashes':hashes},ensure_ascii=False))
PY
python3 - "$calibration_result" "${INEX_CALIBRATION_DEPLOY_OUT:-robot_demo/artifacts/calibration_online_20261222}" <<'PYLOCAL'
import json,sys,time
from pathlib import Path
data=json.loads(Path(sys.argv[1]).read_text());directory=Path(sys.argv[2]);directory.mkdir(parents=True,exist_ok=True)
payload=json.dumps(data,ensure_ascii=False,indent=2)+'\n'
(directory/'deployment.json').write_text(payload);(directory/f'deployment_{time.time_ns()}.json').write_text(payload)
print(json.dumps({k:v for k,v in data.items() if k!='deployed_hashes'},ensure_ascii=False,indent=2))
PYLOCAL
echo '电脑端连接：bash robot_demo/connect_calibration.sh'
echo '标定页：http://127.0.0.1:8001/；腕部遥操采集请选择安装外参会话，停稳后手动采样。'
echo '末端调姿：http://127.0.0.1:8000/；建议两个窗口并排，标定页不接管遥操控制。'
