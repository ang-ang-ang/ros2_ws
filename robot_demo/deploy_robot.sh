#!/usr/bin/env bash
# Upload code and install an isolated robot-side venv; does not start or move motors.
set -euo pipefail
demo_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$demo_root"
demo_robot=${INEX_SSH_TARGET:-user@192.168.152.119}
demo_ssh=(-o ControlPath=/tmp/inex-robot-ssh-control -o ControlMaster=auto -o ControlPersist=1800 -o ConnectTimeout=8)
demo_archive=$(mktemp /tmp/inex-demo-deploy.XXXXXX.tar.gz)
trap 'rm -f "$demo_archive"' EXIT
tar --exclude='.venv' --exclude='__pycache__' --exclude='.api-token*' --exclude='*.log' --exclude='*.zip' --exclude='calibration_data' --exclude='bin' --exclude='artifacts' --exclude='.pytest_cache' \
    -czf "$demo_archive" robot_demo robot_smoke/manual_joint_control.py robot_smoke/joint_control_core.py robot_smoke/raise_waist.py robot_smoke/waist_kinematics.py
scp -q -o ControlPath=/tmp/inex-robot-ssh-control "$demo_archive" "$demo_robot:/tmp/inex_fastapi_demo.tar.gz"
ssh -n "${demo_ssh[@]}" "$demo_robot" 'mkdir -p /home/user/inex_fastapi_demo && tar -xzf /tmp/inex_fastapi_demo.tar.gz -C /home/user/inex_fastapi_demo && cd /home/user/inex_fastapi_demo && /usr/bin/python3 -m venv --system-site-packages robot_demo/.venv && robot_demo/.venv/bin/pip install -r robot_demo/requirements.txt'
echo '代码已部署。机器人端启动：cd /home/user/inex_fastapi_demo && bash robot_demo/run_robot.sh'
