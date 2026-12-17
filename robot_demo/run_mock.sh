#!/usr/bin/env bash
set -euo pipefail
demo_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$demo_root"
if [[ -x .venv-robot-demo/bin/python ]]; then
    exec .venv-robot-demo/bin/python -m robot_demo.server --backend mock "$@"
fi
if [[ ! -x robot_demo/.venv/bin/python ]]; then
    python3 -m venv robot_demo/.venv
    robot_demo/.venv/bin/pip install -r robot_demo/calibration/requirements-local.txt
fi
exec robot_demo/.venv/bin/python -m robot_demo.server --backend mock "$@"
