#!/usr/bin/env bash
set -euo pipefail
calibration_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$calibration_root"
calibration_robot=${INEX_SSH_TARGET:-user@192.168.152.119}
scp -q -o ControlPath=/tmp/inex-robot-ssh-control "$calibration_robot:/home/user/inex_fastapi_demo/robot_demo/.api-token" robot_demo/.api-token-robot
chmod 600 robot_demo/.api-token-robot
echo '标定工作台：http://127.0.0.1:8001/；密钥：robot_demo/.api-token-robot'
echo '保持此终端运行。标定服务不会接管机器人运动。'
exec ssh -n -o ControlPath=/tmp/inex-robot-ssh-control -o ControlMaster=auto -o ControlPersist=1800 -o ExitOnForwardFailure=yes \
  -N -L 127.0.0.1:8001:127.0.0.1:8001 "$calibration_robot"
