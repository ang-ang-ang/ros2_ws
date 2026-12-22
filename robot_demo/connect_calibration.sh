#!/usr/bin/env bash
set -euo pipefail
calibration_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$calibration_root"
calibration_robot=${INEX_SSH_TARGET:-user@192.168.10.10}
scp -q -o ControlPath=/tmp/inex-robot-ssh-%C "$calibration_robot:/home/user/inex_fastapi_demo/robot_demo/.api-token" robot_demo/.api-token-robot
chmod 600 robot_demo/.api-token-robot
bash robot_demo/check_remote_api.sh "$calibration_robot" 8001
if [[ "$calibration_robot" == user@192.168.10.10 ]] && systemctl --user --quiet is-active inex-f1-tunnel.service; then
    echo '有线后台转发服务已运行，机器人端 8001 API 检查通过。'
    echo '标定页：http://127.0.0.1:8001/'
    echo '控制页（需另行启动 8000 服务）：http://127.0.0.1:8000/'
    echo '本机访问密钥文件：robot_demo/.api-token-robot'
    exit 0
fi
echo '标定工作台：http://127.0.0.1:8001/'
echo '本机访问密钥文件：robot_demo/.api-token-robot'
echo '保持此终端运行。自动标定只在轨迹预览并确认启动后接管运动。'
exec ssh -n -o ControlPath=/tmp/inex-robot-ssh-%C -o ControlMaster=auto -o ControlPersist=yes -o ServerAliveInterval=15 -o ServerAliveCountMax=3 -o ExitOnForwardFailure=yes \
  -N -L 127.0.0.1:8001:127.0.0.1:8001 "$calibration_robot"
