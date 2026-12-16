#!/usr/bin/env bash
# PC-side tunnel. The robot-side server must already be running.
set -euo pipefail
demo_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$demo_root"
demo_robot=${INEX_SSH_TARGET:-user@192.168.152.119}
demo_ssh=(-o ControlPath=/tmp/inex-robot-ssh-control -o ControlMaster=auto -o ControlPersist=1800 -o ConnectTimeout=8)
scp -q -o ControlPath=/tmp/inex-robot-ssh-control "$demo_robot:/home/user/inex_fastapi_demo/robot_demo/.api-token" robot_demo/.api-token-robot
chmod 600 robot_demo/.api-token-robot
echo '控制页：http://127.0.0.1:8000/'
echo '本机访问密钥文件：robot_demo/.api-token-robot'
echo '此终端保持 SSH 隧道；Ctrl+C 只关闭隧道，已接管会话将因心跳超时停止。'
exec ssh -n "${demo_ssh[@]}" -o ExitOnForwardFailure=yes -N -L 127.0.0.1:8000:127.0.0.1:8000 "$demo_robot"
