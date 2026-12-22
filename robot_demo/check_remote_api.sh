#!/usr/bin/env bash
# Read-only preflight: an SSH tunnel can be active while its upstream API is down.
set -euo pipefail
api_target=${1:?Usage: check_remote_api.sh user@robot 8000|8001}
api_port=${2:?Missing API port}
case "$api_port" in
    8000) api_start=run_robot.sh ;;
    8001) api_start=run_calibration_robot.sh ;;
    *) echo 'Expected API port 8000 or 8001' >&2; exit 2 ;;
esac
if ! ssh -o ControlPath=/tmp/inex-robot-ssh-%C -o ControlMaster=auto -o ControlPersist=yes \
    -o ConnectTimeout=8 "$api_target" "python3 - $api_port" <<'PYREMOTE'
import json
import sys
import urllib.request

port = int(sys.argv[1])
try:
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open(f'http://127.0.0.1:{port}/healthz', timeout=5) as response:
        data = json.load(response)
    if not data.get('ok') or data.get('backend') != 'ros':
        raise RuntimeError('该端口未返回预期的 ROS 真机服务健康信息')
    print(f'机器人端 {port} API 已响应。')
    if data.get('robot_ready') is False:
        print('提示：网页服务已启动，机器人反馈尚未就绪，请在页面检查驱动和反馈。')
except Exception as exc:
    print(f'机器人端 {port} API 无法访问：{exc}', file=sys.stderr)
    sys.exit(1)
PYREMOTE
then
    echo 'SSH 隧道在线不代表网页 API 已启动；请先在机器人端启动对应服务。' >&2
    printf 'SSH 登录：ssh %s\n' "$api_target" >&2
    printf '机器人端执行：cd /home/user/inex_fastapi_demo && bash robot_demo/%s\n' "$api_start" >&2
    echo '前台启动需保持该终端运行，并等待 Uvicorn running 提示；成功后重跑连接脚本。' >&2
    exit 1
fi
