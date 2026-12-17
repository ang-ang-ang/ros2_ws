#!/usr/bin/env bash
# Deploy only the calibration workbench; preserve the hardware control process.
set -euo pipefail
calibration_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$calibration_root"
calibration_robot=${INEX_SSH_TARGET:-user@192.168.10.10}
calibration_ssh=(-o ControlPath=/tmp/inex-robot-ssh-%C -o ControlMaster=auto -o ControlPersist=1800 -o ConnectTimeout=8 -o ServerAliveInterval=3 -o ServerAliveCountMax=2)
calibration_archive=$(mktemp /tmp/inex-calibration-deploy.XXXXXX.tar.gz)
trap 'rm -f "$calibration_archive"' EXIT
tar --exclude='__pycache__' --exclude='*.pyc' --exclude='bin' \
    -czf "$calibration_archive" robot_demo/__init__.py robot_demo/calibration \
    robot_demo/run_calibration_robot.sh robot_demo/run_calibration_mock.sh robot_demo/connect_calibration.sh robot_demo/requirements.txt
scp -q "${calibration_ssh[@]}" "$calibration_archive" "$calibration_robot:/tmp/inex_calibration_update.tar.gz"
ssh "${calibration_ssh[@]}" "$calibration_robot" python3 - <<'PY'
from pathlib import Path
import json
import os
import signal
import subprocess
import tarfile
import time
import urllib.error
import urllib.request

root=Path('/home/user/inex_fastapi_demo')
token=(root/'robot_demo/.api-token').read_text().strip()
headers={'Authorization':'Bearer '+token}
def read(path):
    return json.load(urllib.request.urlopen(urllib.request.Request('http://127.0.0.1:8001'+path,headers=headers),timeout=4))
try:
    state=read('/api/status')
except (urllib.error.URLError,TimeoutError):
    state=None
if state:
    if state.get('active_job'):
        assert read('/api/jobs/'+state['active_job'])['status']!='running','标定求解仍在执行，请完成后再部署'
    if state.get('automation'):
        assert not state['automation']['running'],'自动采集正在执行，禁止部署/重启'
pidfile=Path('/tmp/inex_calibration_server.pid')
if pidfile.exists():
    pid=int(pidfile.read_text())
    process=Path(f'/proc/{pid}')
    if process.exists():
        assert b'robot_demo.calibration' in (process/'cmdline').read_bytes(),'PID 文件不是标定进程，禁止结束'
        os.kill(pid,signal.SIGTERM)
        for _ in range(120):
            if not process.exists():break
            time.sleep(.05)
        assert not process.exists(),'标定进程尚未结束，请检查运行任务'
with tarfile.open('/tmp/inex_calibration_update.tar.gz') as archive:
    archive.extractall(root,filter='data')
with open(root/'robot_demo/calibration_server.log','ab') as log:
    process=subprocess.Popen(['bash','robot_demo/run_calibration_robot.sh'],cwd=root,stdout=log,stderr=log,start_new_session=True)
pidfile.write_text(str(process.pid)+'\n')
for _ in range(100):
    if process.poll() is not None:raise RuntimeError('标定服务启动失败，请检查 robot_demo/calibration_server.log')
    try:
        health=read('/healthz')
        if health['version']=='1.1.0':break
    except (OSError,ValueError):pass
    time.sleep(.1)
else:raise RuntimeError('标定服务启动检查超时，请检查日志')
print('自动标定 v1.1 已启动。仅替换标定服务，原 8000 控制进程保持运行。')
PY
echo '电脑端连接：bash robot_demo/connect_calibration.sh'
echo '网页：http://127.0.0.1:8001/；先建立空会话并生成轨迹预览，再确认启动。'
