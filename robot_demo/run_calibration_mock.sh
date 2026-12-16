#!/usr/bin/env bash
set -euo pipefail
calibration_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$calibration_root"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
if [[ -x .venv-robot-demo/bin/python ]]; then
    calibration_python=.venv-robot-demo/bin/python
else
    calibration_python=robot_demo/.venv/bin/python
    if [[ ! -x "$calibration_python" ]]; then python3 -m venv robot_demo/.venv; fi
fi
if ! "$calibration_python" -c 'import cv2,fastapi,yaml,scipy' >/dev/null 2>&1; then
    "$calibration_python" -m pip install -r robot_demo/calibration/requirements-local.txt
fi
exec "$calibration_python" -m robot_demo.calibration --backend mock "$@"
