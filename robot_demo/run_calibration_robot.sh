#!/usr/bin/env bash
# Run on robot. Automatic collection uses the existing control server lease after explicit UI start.
set -euo pipefail
calibration_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$calibration_root"
set +u
source /opt/ros/jazzy/setup.bash
source /home/user/workspace/inex_ros/install/setup.bash
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
calibration_python=robot_demo/.venv/bin/python
if [[ ! -x "$calibration_python" ]]; then
    /usr/bin/python3 -m venv --system-site-packages robot_demo/.venv
    "$calibration_python" -m pip install -r robot_demo/requirements.txt
fi
"$calibration_python" -c 'import cv2,yaml,scipy,rclpy; assert hasattr(cv2,"calibrateHandEye")' || {
    echo '请检查机器人系统 OpenCV / PyYAML / SciPy / ROS；不要在该环境用 pip 覆盖系统 OpenCV。' >&2
    exit 1
}
exec "$calibration_python" -m robot_demo.calibration --backend ros \
    --joint-map "${INEX_CALIBRATION_JOINT_MAP:-robot_demo/calibration/profiles/f1_head.yaml}" "$@"
