#!/usr/bin/env bash
# PC-side tunnel. The robot-side server must already be running.
set -euo pipefail
demo_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$demo_root"
demo_robot=${INEX_SSH_TARGET:-user@192.168.10.10}
demo_ssh=(-o ControlPath=/tmp/inex-robot-ssh-%C -o ControlMaster=auto -o ControlPersist=yes -o ConnectTimeout=8 -o ServerAliveInterval=15 -o ServerAliveCountMax=3)
scp -q -o ControlPath=/tmp/inex-robot-ssh-%C "$demo_robot:/home/user/inex_fastapi_demo/robot_demo/.api-token" robot_demo/.api-token-robot
chmod 600 robot_demo/.api-token-robot
bash robot_demo/check_remote_api.sh "$demo_robot" 8000
if [[ "$demo_robot" == user@192.168.10.10 ]] && systemctl --user --quiet is-active inex-f1-tunnel.service; then
    echo '有线后台转发服务已运行，机器人端 8000 API 检查通过。'
    echo '控制页：http://127.0.0.1:8000/'
    echo '标定页（需另行启动 8001 服务）：http://127.0.0.1:8001/'
    echo '本机访问密钥文件：robot_demo/.api-token-robot'
    exit 0
fi
echo '控制页：http://127.0.0.1:8000/'
echo '本机访问密钥文件：robot_demo/.api-token-robot'
echo '此终端保持 SSH 隧道；Ctrl+C 只关闭隧道，已接管会话将因心跳超时停止。'
exec ssh -n "${demo_ssh[@]}" -o ExitOnForwardFailure=yes -N -L 127.0.0.1:8000:127.0.0.1:8000 "$demo_robot"
